"""Complete link-layer station: QoS queues, segmentation/reassembly,
stop-and-wait ARQ, rate adaptation, and simplex channel access.

Simplex operation (both stations on one frequency, half-duplex radios):

- carrier sense: never transmit while the channel is busy; a timeout that
  expires while the channel is busy does NOT count as a loss (the peer may
  simply be answering at a slower rung than expected);
- listen window: after sending a frame that expects a reply, wait
  turnaround + estimated reply air time + margin before concluding loss;
- collision recovery: a timeout draws a random backoff before retransmit,
  breaking the symmetry of two stations that keyed up together;
- a station replies when the peer's frame carried data (to ack it) or when
  it has data of its own; two idle stations fall silent -- no ack-of-ack
  ping-pong;
- retransmission limit: a fragment is sent at most `max_tries` times
  without an ack, then its message is DROPPED (stats.dropped) and the
  peer counts as gone -- later messages get LOST_TRIES each -- until any
  frame of its is decoded again. From the second consecutive timeout the
  retry also waits 1x, 2x, then HOLD_MAX_X x its own last frame's air
  time. A give-up mid-message skips a sequence number; a receiver that
  sees a new seq other than last + 1 discards its partial reassemblies,
  so the next message is not appended to the dead one. C twin:
  cport/src/station.h ST_MAX_TRIES (which also covers bursts and CAPS,
  neither of which exists here).

Station addressing (twin of cport/src/station.c "station addressing";
docs/link.md "Addressing"): with a station id (1..254; 0 = off, every frame
unchanged) several stations share one channel and hold ONE conversation at
a time. The destination rides in the header CRC seed (Header.addr_hash), so
a frame for another station fails at its header; the source is a 1-byte
payload prefix (an ack's dummy byte becomes it, chat fragments go 27 -> 26
bytes). The per-peer fields (_LINK_FIELDS) are the ACTIVE peer's link; a
table of PEERS entries keeps the others, and the station switches only when
it is quiet (_quiet). A frame from another station while not quiet is
dropped before it touches any state; its sender retries. With addressing
on, max_tries 0 means MAX_TRIES, a timeout spent behind other stations'
traffic is not charged to the ladder, and only the AFC anchor asks for
frequency corrections. Not mirrored, because this station has none of
them: bursts, the capability handshake and broadcast.

The 3-bit LC flags: bit0 = last fragment of a message, bit1 = no-data
(ack-only) frame, bit2 = priority stream (control/interactive fragments,
which may PREEMPT an in-progress bulk message at fragment boundaries; the
receiver reassembles the two streams independently).

API (driven by a scheduler or a soundcard loop):
    submit(payload, qos, dst=None)    queue application data (dst: the
                                      destination id, default `peer`)
    poll_tx(t, channel_busy) -> sig   ask for a transmission (or None)
    on_tx_end(t)                      notify: my transmission finished
    rx_frame(samples, t)              feed a received audio burst
"""

import collections
import typing
from dataclasses import dataclass, field

import numpy as np

from .link import (LADDER, LinkControl, LinkController, max_payload_bytes,
                   FREQ_MAX_HZ)
from .modes import make_modem
from .packets import Data, Header
from .transceiver import Transceiver, CODECS, MAPPERS, HEADER_CODEC, HEADER_MAPPER, DemodError

FLAG_LAST_FRAGMENT = 1
FLAG_NO_DATA = 2
FLAG_PRIO_STREAM = 4  # fragment belongs to the control/interactive stream

FS = 12000
QOS_CLASSES = ("control", "interactive", "bulk")
QOS_MAX_AIR_S = {"control": 4.0, "interactive": 6.0, "bulk": 8.0}

# retransmission limit and hold-off -- the C twin's ST_MAX_TRIES,
# ST_LOST_TRIES and ST_HOLD_MAX_X (station.h has the measurements)
MAX_TRIES = 8
LOST_TRIES = 2
HOLD_MAX_X = 3.0
# a frame carrying no user data (an ack) goes at most at this rung -- the
# C twin's ST_ACK_RUNG_MAX (station.h has the measurements: the radios'
# high-pass fails the punctured rates by CONTENT, and an ack is resent
# identical with nothing on its sender's side to adapt it)
ACK_RUNG_MAX = 7

# station addressing -- the C twin's ST_PEERS, ST_ADDR_MAX,
# ST_PARTIAL_STALE_S, ST_PEER_FORGET_S and ST_BUSY_FORGIVE_S
PEERS = 8
ADDR_MAX = 254
PARTIAL_STALE_S = 300.0   # a silent peer's partial may be expired after this
PEER_FORGET_S = 1800.0    # ... and the peer forgotten / evicted after this
BUSY_FORGIVE_S = 2.0      # busy beyond the reply's air time + this: forgiven
# the per-peer state: what the station holds for its ACTIVE peer, saved to
# and restored from the table at a switch. A field added to the per-peer
# state belongs here and in _link_fresh.
_LINK_FIELDS = ("ctl", "seq", "last_rx_seq", "_last_tx_rung", "peer_lost",
                "_streak", "_last_cfo_hz")


def _valid_id(station_id: int) -> bool:
    return 1 <= station_id <= ADDR_MAX


def estimate_air_time(rung_idx: int, payload_len: int) -> float:
    """Deterministic frame air time for (rung, payload bytes) -- used for
    reply timeouts; no PHY invocation needed."""
    rung = LADDER[rung_idx]
    m = make_modem(rung.mode)
    preamble = 3 * m._newman_preamble_tile * m.fft_bins + m.symbol_len
    n_hdr = -(-HEADER_CODEC.calc_cc_elements(Header.PACKET_SIZE) //
              (m.data_carriers_len * HEADER_MAPPER.MU))
    bits = 20 + 8 * payload_len + 16
    coded = CODECS[rung.spd].calc_cc_elements(bits)
    n_data = -(-coded // (m.data_carriers_len * MAPPERS[rung.mod].MU))
    return (preamble + (n_hdr + n_data) * m.symbol_len) / FS

def _payload_cap(rung_idx: int, max_air_s: float) -> int:
    """Air-time budget -> payload cap, judged on the WHOLE frame.

    At the low rungs the fixed preamble+header (16.8 s at EXTREME) already
    exceeds every QoS budget, so splitting a message cannot bring a frame
    under budget -- it only pays that fixed cost once per fragment
    (measured: a 22-byte message at rung 0 went out as six 5-byte frames,
    ~4x the air time of one 38 s frame). Where the fixed cost already
    blows the budget, send the largest packet the format allows.
    """
    if estimate_air_time(rung_idx, 1) >= max_air_s:
        return 27
    return max_payload_bytes(LADDER[rung_idx], max_air_s)



@dataclass
class StationStats:
    tx_frames: int = 0
    rx_frames: int = 0
    retransmissions: int = 0
    timeouts: int = 0
    dropped: int = 0        # messages abandoned at the retransmission limit
    rx_discards: int = 0    # inbound partials discarded on a seq jump
    rx_busy_drops: int = 0  # another station's frame while not quiet
    rx_refused: int = 0     # bad source / no table room / unreachable dst
    peer_switches: int = 0
    timeouts_forgiven: int = 0  # spent behind third-party traffic
    rung_trace: list = field(default_factory=list)  # (t, rung)


@dataclass
class PeerLink:
    """One known station: bookkeeping plus its saved per-peer fields."""
    id: int = 0
    heard_t: float = -1.0
    sent_t: float = -1.0
    touch_t: float = 0.0
    last_snr: typing.Optional[float] = None
    n_rx: int = 0
    n_tx: int = 0
    rx_poison: bool = False  # expired partial: drop its +1 frames
    link: dict = field(default_factory=dict)


class LinkStation:
    AFC_DEADBAND_HZ = 12.0
    AFC_GAIN = 0.5  # damped: both sides act on stale measurements

    def __init__(self, name: str, rng: np.random.Generator,
                 turnaround: float = 0.3, timeout_margin: float = 2.0,
                 backoff_range: typing.Tuple[float, float] = (1.0, 6.0),
                 freq_trim_cb: typing.Callable[[float], None] = None,
                 afc_max_trim_hz: float = 150.0, afc_anchor: bool = False,
                 phy=None, net_key: int = 0, station_id: int = 0,
                 peer: int = 0):
        # phy: optional PHY adapter (e.g. ofdm_phy.fixed.FixedPHY) providing
        # build_frame(pkt, mode, mod, spd) and demod_frame_auto(samples,
        # prev_data_llrs) -- None uses the float Transceiver chain.
        # freq_trim_cb(hz): shift this station's carrier (CAT/reference trim);
        # None disables AFC netting.
        # afc_max_trim_hz: HARD cumulative trim budget -- the netting loop
        # only observes the differential offset, so without a bound the
        # pair's common frequency random-walks over a long session (out of
        # the channel slot / bystanders' passbands / the rig's trim range).
        # Requests beyond the budget are partially honored or refused; the
        # peer's own headroom carries the rest, and any residual is left to
        # the modem's +-300 Hz tolerance.
        # afc_anchor: this station never trims (peers net onto it) -- pins
        # the absolute frequency, e.g. for the CQ caller.
        # station_id / peer: this station's address and its default
        # destination (0 = addressing off; see the module docstring).
        self.name = name
        self.rng = rng
        self.phy = phy
        self.net_key = net_key   # header CRC seed (packets.Header)
        self.turnaround = turnaround
        self.timeout_margin = timeout_margin
        self.backoff_range = backoff_range

        self.ctl = LinkController()
        self.queues = {q: collections.deque() for q in QOS_CLASSES}
        # two transmit streams: priority (control/interactive) may preempt
        # bulk at fragment boundaries
        self.cur_prio: typing.Optional[dict] = None
        self.cur_bulk: typing.Optional[dict] = None
        self.pending: typing.Optional[dict] = None  # unacked fragment
        self.seq = 0
        self.last_rx_seq = None  # None = nothing received yet (seq 0..7 are
                                 # all legitimate values -- no magic sentinel)

        self.await_until: typing.Optional[float] = None
        self.not_before = 0.0

        self.rx_assembly = {0: bytearray(), 1: bytearray()}  # per stream
        self.delivered: list = []  # completed inbound messages (bytes)
        self._harq_llrs = None  # failed-decode LLRs for chase combining
        self.stats = StationStats()
        self._modems: dict = {}
        self._reply_due = False
        self._expects_reply = False
        self._reply_rung_guess = 0
        self.freq_trim_cb = freq_trim_cb
        self.afc_max_trim_hz = afc_max_trim_hz
        self.afc_anchor = afc_anchor
        self._afc_total_hz = 0.0
        self._last_cfo_hz = None  # peer offset measured on the last rx frame
        # retransmission limit (MAX_TRIES); 0 = unlimited
        self.max_tries = MAX_TRIES
        self.peer_lost = False   # a message hit the limit, peer unheard since
        self._streak = 0         # consecutive timeouts since the last ack
        self._last_air_s = 0.0   # air time of our last transmission
        self._last_tx_rung = None

        # station addressing (inert with my_id 0)
        self.my_id = 0
        self.default_dst = 0
        self.peer_id = 0         # the active peer (0 = none yet)
        self.ai = -1             # its table index
        self.peers = [PeerLink() for _ in range(PEERS)]
        self.delivered_src: list = []  # source id per delivered message
        self._busy_wait_s = 0.0  # channel busy while a reply was awaited
        self._last_poll_t = 0.0
        self._polled = False
        self._reply_air_s = 0.0  # air-time term of the current listen window
        if station_id:
            self.set_id(station_id)
        if peer:
            self.set_dst(peer)

    # --- application side ---------------------------------------------------

    def submit(self, payload: bytes, qos: str = "bulk",
               dst: typing.Optional[int] = None) -> bool:
        """Queue a message; False if refused (addressed, with no valid
        destination). Unaddressed, dst is ignored."""
        assert qos in QOS_CLASSES
        if self.my_id:
            dst = self.default_dst if dst is None else dst
            if not _valid_id(dst) or dst == self.my_id:
                return False
        else:
            dst = 0
        self.queues[qos].append((bytes(payload), dst))
        return True

    def has_traffic(self) -> bool:
        return (self.pending is not None or self.cur_prio is not None
                or self.cur_bulk is not None or any(self.queues.values()))

    def drop_traffic(self):
        """Drop queued and in-flight messages and every owed reply; the
        link identity (sequence numbers, ladder, peer table) is kept."""
        for q in self.queues.values():
            q.clear()
        self.cur_prio = self.cur_bulk = self.pending = None
        self.await_until = None
        self._reply_due = False
        self._expects_reply = False

    # --- station addressing -------------------------------------------------

    def set_id(self, station_id: int):
        """This station's address (0 = off). A change drops all traffic and
        forgets every peer: what they held belonged to the old identity."""
        if station_id != 0 and not _valid_id(station_id):
            raise ValueError(f"station id {station_id} out of 1..{ADDR_MAX}")
        if station_id == self.my_id:
            return
        self.drop_traffic()
        self.rx_assembly = {0: bytearray(), 1: bytearray()}
        self.peers = [PeerLink() for _ in range(PEERS)]
        self._link_load(self._link_fresh())
        self.ai, self.peer_id = -1, 0
        self.my_id = station_id
        if self.default_dst == station_id:
            self.default_dst = 0

    def set_dst(self, station_id: int):
        """Default destination of submit() (0 = none)."""
        if station_id != 0 and not _valid_id(station_id):
            raise ValueError(f"station id {station_id} out of 1..{ADDR_MAX}")
        self.default_dst = station_id

    def select(self, station_id: int, t: float) -> bool:
        """Make `station_id` the active peer if the station is quiet."""
        if not self.my_id:
            return True           # one peer: it is always "selected"
        if not _valid_id(station_id) or station_id == self.my_id:
            return False
        return self._try_switch(station_id, t)

    def peer_link(self, station_id: int) -> typing.Optional[dict]:
        """The saved per-peer fields of a known station (live for the
        active one), or None."""
        idx = self._peer_find(station_id) if station_id else -1
        if idx < 0:
            return None
        if idx == self.ai:
            return {f: getattr(self, f) for f in _LINK_FIELDS}
        return dict(self.peers[idx].link)

    def peers_info(self, t: float) -> list:
        """The table, as the C modem's EVT_PEERS reports it. Reads the
        STORED request: rx_request() charges the silence decay, and only
        the active peer's link is to be advanced."""
        out = []
        for i, m in enumerate(self.peers):
            if not m.id:
                continue
            ctl = self.ctl if i == self.ai else m.link["ctl"]
            out.append({"id": m.id, "active": i == self.ai,
                        "req_rung": ctl._my_req,
                        "tx_rung": ctl.tx_rung_for_class(t, "bulk"),
                        "snr_db": m.last_snr,
                        "heard_age_s": (t - m.heard_t) if m.heard_t >= 0 else None,
                        "n_rx": m.n_rx, "n_tx": m.n_tx})
        return out

    def _addr_bytes(self) -> int:
        return 1 if self.my_id else 0

    def _q_ready(self, q: str) -> bool:
        """The head of queue q may go to the active peer."""
        if not self.queues[q]:
            return False
        return not self.my_id or self.queues[q][0][1] == self.peer_id

    def _has_traffic_active(self) -> bool:
        """Traffic for the ACTIVE peer (the transmit decision's view)."""
        return (self.pending is not None or self.cur_prio is not None
                or self.cur_bulk is not None
                or any(self._q_ready(q) for q in QOS_CLASSES))

    def _quiet(self) -> bool:
        """Nothing in flight, owed or half-reassembled with the active
        peer: the only state a switch may happen in. Every term is
        load-bearing (experiments/station_addressing.py "quiet")."""
        return (self.pending is None and self.cur_prio is None
                and self.cur_bulk is None and not self._reply_due
                and self.await_until is None
                and not self.rx_assembly[0] and not self.rx_assembly[1])

    @staticmethod
    def _link_fresh() -> dict:
        """A never-met peer: the per-peer fields as __init__ gives them."""
        return {"ctl": LinkController(), "seq": 0, "last_rx_seq": None,
                "_last_tx_rung": None, "peer_lost": False, "_streak": 0,
                "_last_cfo_hz": None}

    def _link_save(self, m: PeerLink):
        m.link = {f: getattr(self, f) for f in _LINK_FIELDS}

    def _link_load(self, link: dict):
        for f in _LINK_FIELDS:
            setattr(self, f, link[f])

    def _peer_find(self, station_id: int) -> int:
        for i, m in enumerate(self.peers):
            if m.id == station_id:
                return i
        return -1

    def _peer_alloc(self, station_id: int, t: float) -> int:
        """A free entry, else the least recently used among those idle past
        PEER_FORGET_S (never the active one); -1 when every entry may still
        remember us -- evicting one could reset a sequence number it would
        take for a duplicate."""
        best = next((i for i, m in enumerate(self.peers) if not m.id), -1)
        if best < 0:
            for i, m in enumerate(self.peers):
                if i == self.ai or t - m.touch_t <= PEER_FORGET_S:
                    continue
                if best < 0 or m.touch_t < self.peers[best].touch_t:
                    best = i
        if best >= 0:
            self.peers[best] = PeerLink(id=station_id, touch_t=t,
                                        link=self._link_fresh())
        return best

    def _peer_switch(self, idx: int):
        if idx == self.ai:
            return
        if self.ai >= 0:
            self._link_save(self.peers[self.ai])
        self._link_load(self.peers[idx].link)
        self.ai = idx
        self.peer_id = self.peers[idx].id
        self.stats.peer_switches += 1

    def _expire(self, t: float):
        """Expire what an active peer silent for PARTIAL_STALE_S left half
        received -- only ever because ANOTHER station wants the channel."""
        if not self.my_id or self.ai < 0:
            return
        m = self.peers[self.ai]
        if m.heard_t >= 0 and t - m.heard_t <= PARTIAL_STALE_S:
            return
        if self.rx_assembly[0] or self.rx_assembly[1]:
            # its next fragment carries last + 1 and would be appended to
            # nothing: drop its frames until the sequence jumps
            m.rx_poison = True
            self.rx_assembly = {0: bytearray(), 1: bytearray()}
            self.stats.rx_discards += 1
        self._reply_due = False

    def _try_switch(self, station_id: int, t: float) -> bool:
        """Switch to `station_id` if quiet (expiring a stale partial
        first); True if it is now the active peer."""
        if station_id == self.peer_id and self.ai >= 0:
            return True
        if not self._quiet():
            self._expire(t)
        if not self._quiet():
            return False
        idx = self._peer_find(station_id)
        if idx < 0:
            idx = self._peer_alloc(station_id, t)
        if idx < 0:
            return False
        self._peer_switch(idx)
        return True

    def _next_dst(self) -> int:
        """Who the transmitter should serve next: the head of the highest
        QoS queue; 0 = nobody."""
        for q in QOS_CLASSES:
            if self.queues[q]:
                return self.queues[q][0][1]
        return 0

    # --- transmit side ------------------------------------------------------

    def _trx(self, rung_idx: int) -> Transceiver:
        mode = LADDER[rung_idx].mode
        if mode not in self._modems:
            self._modems[mode] = Transceiver(make_modem(mode), net_key=self.net_key)
        return self._modems[mode]

    def _take_fragment(self, rung_idx: int) -> typing.Optional[dict]:
        """Pop the next fragment to send. The priority stream (control /
        interactive) preempts an in-progress bulk message at fragment
        boundaries -- no head-of-line blocking behind a long bulk transfer."""
        if self.pending is not None:
            return self.pending
        if self.cur_prio is None:
            for q in ("control", "interactive"):
                if self._q_ready(q):
                    data, dst = self.queues[q].popleft()
                    self.cur_prio = {"data": data, "qos": q, "off": 0, "dst": dst}
                    break
        if self.cur_prio is None and self.cur_bulk is None and self._q_ready("bulk"):
            data, dst = self.queues["bulk"].popleft()
            self.cur_bulk = {"data": data, "qos": "bulk", "off": 0, "dst": dst}

        src = self.cur_prio if self.cur_prio is not None else self.cur_bulk
        if src is None:
            return None
        stream = 1 if src is self.cur_prio else 0
        # addressed, the source byte comes out of the payload
        cap = max(1, _payload_cap(rung_idx, QOS_MAX_AIR_S[src["qos"]])
                  - self._addr_bytes())
        off = src["off"]
        chunk = src["data"][off:off + cap]
        last = off + len(chunk) >= len(src["data"])
        self.seq = (self.seq + 1) & 3
        self.pending = {"chunk": chunk, "last": last, "qos": src["qos"],
                        "seq": self.seq, "stream": stream, "first_try": True,
                        "tries": 0}
        return self.pending

    # --- retransmission limit -----------------------------------------------

    def _tries_limit(self) -> int:
        # addressed, "unlimited" is not offered: one dead peer would hold
        # the station -- and so every other peer -- forever
        mt = MAX_TRIES if self.max_tries <= 0 and self.my_id else self.max_tries
        if mt <= 0:
            return 0
        if self.peer_lost and mt > LOST_TRIES:
            return LOST_TRIES
        return mt

    def _hold_off(self) -> float:
        if self._streak < 2:
            return 0.0
        x = 1.0 if self._streak == 2 else 2.0 if self._streak == 3 else HOLD_MAX_X
        return x * self._last_air_s

    def _enforce_limit(self) -> bool:
        """Drop the message whose fragment has used its tries; True if one
        was dropped."""
        lim = self._tries_limit()
        if lim <= 0 or self.pending is None or self.pending["tries"] < lim:
            return False
        if self.pending.get("stream"):
            self.cur_prio = None
        else:
            self.cur_bulk = None
        self.pending = None
        # the jump: the peer discards what it holds of our messages (both
        # streams), so whatever else is in flight starts over
        self.seq = (self.seq + 1) & 3
        for src in (self.cur_prio, self.cur_bulk):
            if src is not None:
                src["off"] = 0
        self.stats.dropped += 1
        self.peer_lost = True
        return True

    def poll_tx(self, t: float, channel_busy: bool):
        """Returns audio samples to transmit now, or None."""
        # busy time while a reply is awaited (BUSY_FORGIVE_S)
        if (self.my_id and self._polled and channel_busy
                and self.await_until is not None and t > self._last_poll_t):
            self._busy_wait_s += t - self._last_poll_t
        self._last_poll_t = t
        self._polled = True
        return self._poll_tx(t, channel_busy)

    def _poll_tx(self, t: float, channel_busy: bool):
        if channel_busy:
            return None  # carrier sense; also keeps a pending timeout alive
        if t < self.not_before:
            return None
        if self.await_until is not None:
            if t < self.await_until:
                return None
            # reply timeout on an idle channel -> loss
            self.await_until = None
            self.stats.timeouts += 1
            if (self.my_id and self._busy_wait_s
                    > self._reply_air_s + BUSY_FORGIVE_S):
                # other stations held the channel while we waited: the
                # peer could not have answered, so this says nothing about
                # the link -- charging it walks the ladder to EXTREME on
                # third-party traffic
                self.stats.timeouts_forgiven += 1
            else:
                self._streak += 1
                self.ctl.on_timeout()
                if self._last_tx_rung is not None:
                    self.ctl.note_outcome(self._last_tx_rung, False)
            # collision backoff plus the air-time hold-off (HOLD_MAX_X)
            self.not_before = (t + float(self.rng.uniform(*self.backoff_range))
                               + self._hold_off())
            if self.pending is not None:
                self.pending["first_try"] = False
            self._enforce_limit()  # the last try went unanswered: drop now
            return None  # transmit on the next poll after backoff

        owes_ack = self.last_rx_seq is not None and self._reply_due
        # addressed: nothing for the active peer -> serve the next one
        if self.my_id and not owes_ack and not self._has_traffic_active():
            dst = self._next_dst()
            if dst and dst != self.peer_id:
                if not self._try_switch(dst, t):
                    if self._quiet() and self._peer_find(dst) < 0:
                        # quiet, yet no table room for it: unreachable
                        for q in QOS_CLASSES:
                            if self.queues[q] and self.queues[q][0][1] == dst:
                                self.queues[q].popleft()
                                self.stats.dropped += 1
                                break
                        self.stats.rx_refused += 1
                    return None
                owes_ack = self.last_rx_seq is not None and self._reply_due
        if not owes_ack and not self._has_traffic_active():
            return None
        # counted per transmission: a peer that talks but never acks clears
        # the reply timer without a timeout, and must be bounded too
        if self._enforce_limit():
            return None

        qos = self.pending["qos"] if self.pending else \
            next((q for q in QOS_CLASSES if self._q_ready(q)), "control")
        rung_idx = self.ctl.tx_rung_for_class(
            t, qos if self._has_traffic_active() else "control")

        frag = self._take_fragment(rung_idx)
        ab = self._addr_bytes()
        if frag is None and not owes_ack:
            return None           # nothing owed: never a no-data frame
        if frag is not None:
            if not frag.get("first_try", True):
                self.stats.retransmissions += 1
            payload = frag["chunk"] if frag["chunk"] or ab else b"\x00"
            flags = (FLAG_LAST_FRAGMENT if frag["last"] else 0) | \
                    (FLAG_PRIO_STREAM if frag.get("stream") else 0)
            seq = frag["seq"]
            expects_reply = True
        else:
            # the dummy byte of a no-data frame: addressed, the source byte
            # takes its place, so an ack costs nothing more
            payload = b"" if ab else b"\x00"
            flags = FLAG_NO_DATA
            seq = self.seq
            expects_reply = False
            rung_idx = min(rung_idx, ACK_RUNG_MAX)

        # AFC/netting: ask the peer to move its carrier onto ours when the
        # measured offset exceeds the deadband
        # addressed, only the ANCHOR asks: two non-anchors netting against
        # each other walk off together
        freq_req = 0.0
        if self.freq_trim_cb is not None and self._last_cfo_hz is not None \
                and (not self.my_id or self.afc_anchor) \
                and abs(self._last_cfo_hz) > self.AFC_DEADBAND_HZ:
            freq_req = float(np.clip(-self._last_cfo_hz, -FREQ_MAX_HZ, FREQ_MAX_HZ))

        lc = LinkControl(seq=seq, ack=self.last_rx_seq if self.last_rx_seq is not None else 0,
                         req_rung=self.ctl.rx_request(t),
                         snr_db=self.ctl.filtered_snr(t),
                         freq_corr_hz=freq_req, flags=flags)
        if ab:
            payload = bytes([self.my_id]) + payload
        pkt = Data(reserved=lc.pack(), payload=payload)
        rung = LADDER[rung_idx]
        dst = self.peer_id if self.my_id else 0   # the header CRC seed
        if self.phy is not None:
            sig = self.phy.build_frame(pkt, mode=rung.mode, mod=rung.mod,
                                       spd=rung.spd, addr=dst)
        else:
            sig = self._trx(rung_idx).build_frame(pkt, mod=rung.mod,
                                                  spd=rung.spd, addr=dst)

        if frag is not None:
            frag["tries"] += 1
        self._last_air_s = len(sig) / FS
        self.stats.tx_frames += 1
        self.stats.rung_trace.append((t, rung_idx))
        self._last_tx_rung = rung_idx
        self._reply_due = False
        self._expects_reply = expects_reply
        # the 1-byte reply is an ack, which the peer caps
        self._reply_rung_guess = min(self.ctl.rx_request(t), ACK_RUNG_MAX)
        return sig

    def on_tx_end(self, t: float):
        self._busy_wait_s = 0.0
        if self.my_id and self.ai >= 0:
            m = self.peers[self.ai]
            m.sent_t = m.touch_t = t
            m.n_tx += 1
        if self._expects_reply:
            reply_air = estimate_air_time(self._reply_rung_guess, 1)
            self._reply_air_s = reply_air
            self.await_until = t + self.turnaround + reply_air + self.timeout_margin
        else:
            self.await_until = None
        self.not_before = t + self.turnaround / 2

    # --- receive side -------------------------------------------------------

    def rx_frame(self, samples: np.ndarray, t: float):
        """Feed one received burst; returns list of completed messages."""
        try:
            if self.phy is not None:
                pkt, stats, mode = self.phy.demod_frame_auto(
                    samples, prev_data_llrs=self._harq_llrs, addr=self.my_id)
            else:
                pkt, stats, mode = Transceiver(
                    net_key=self.net_key, addr=self.my_id).demod_frame_auto(
                    samples, prev_data_llrs=self._harq_llrs, llr_recal="auto")
        except DemodError as exc:
            # keep the failed attempt's LLRs for chase combining with the
            # expected retransmission (CRC gates a wrong guess)
            if exc.data_llrs is not None:
                self._harq_llrs = exc.data_llrs
            return []
        if stats.harq_combined:
            self.stats.harq_combines = getattr(self.stats, "harq_combines", 0) + 1
        self._harq_llrs = None

        payload = pkt.payload
        if self.my_id:
            # the source byte, checked before ANY state is touched
            src = payload[0] if len(payload) else 0
            if not _valid_id(src) or src == self.my_id:
                self.stats.rx_refused += 1
                return []
            if src != self.peer_id or self.ai < 0:
                if not self._try_switch(src, t):
                    if self._quiet():
                        self.stats.rx_refused += 1   # no table room
                    else:
                        self.stats.rx_busy_drops += 1
                    return []
            m = self.peers[self.ai]
            if m.heard_t >= 0 and t - m.heard_t > PEER_FORGET_S:
                # it may have forgotten us and started its sequence over:
                # a stale last_rx_seq would take its first frame for a
                # duplicate
                self.last_rx_seq = None
                m.rx_poison = False
            m.heard_t = m.touch_t = t
            m.last_snr = stats.snr_db
            m.n_rx += 1
            payload = payload[1:]

        lc = LinkControl.unpack(pkt.reserved)
        self.peer_lost = False  # whatever it says, the peer is there
        self.stats.rx_frames += 1
        self.ctl.on_rx_frame(stats.snr_db, lc, t)
        self.await_until = None  # got a frame; the exchange continues
        self._last_cfo_hz = stats.cfo_hz

        # apply the peer's netting request to our reference: damped, and
        # clamped to the cumulative trim budget (anchors never trim)
        if self.freq_trim_cb is not None and lc.freq_corr_hz != 0.0 \
                and not self.afc_anchor:
            delta = self.AFC_GAIN * lc.freq_corr_hz
            new_total = float(np.clip(self._afc_total_hz + delta,
                                      -self.afc_max_trim_hz, self.afc_max_trim_hz))
            delta = new_total - self._afc_total_hz
            if delta != 0.0:
                self.freq_trim_cb(delta)
                self._afc_total_hz = new_total
                self.stats.afc_trims = getattr(self.stats, "afc_trims", 0) + 1

        done = []
        # ARQ: does their ack cover my pending fragment?
        if self.pending is not None and lc.ack == self.pending["seq"]:
            src = self.cur_prio if self.pending.get("stream") else self.cur_bulk
            src["off"] += len(self.pending["chunk"])
            if self.pending["last"]:
                if self.pending.get("stream"):
                    self.cur_prio = None
                else:
                    self.cur_bulk = None
            self.pending = None
            self._streak = 0
            self.ctl.on_ack()
            if self._last_tx_rung is not None:
                self.ctl.note_outcome(self._last_tx_rung, True)

        if not (lc.flags & FLAG_NO_DATA):
            if (self.my_id and self.ai >= 0 and self.peers[self.ai].rx_poison
                    and lc.seq != self.last_rx_seq):
                # an expired partial (_expire): +1 continues the message
                # whose head is gone -- unanswered, so the sender gives up
                # and jumps; any other step is that jump
                if (self.last_rx_seq is not None
                        and lc.seq == (self.last_rx_seq + 1) & 3):
                    return done
                self.peers[self.ai].rx_poison = False
            if lc.seq != self.last_rx_seq:  # not a duplicate
                # a new frame carries last + 1 unless the peer gave up on a
                # message: what we hold of its messages is then dead
                if (self.last_rx_seq is not None
                        and lc.seq != (self.last_rx_seq + 1) & 3
                        and any(self.rx_assembly.values())):
                    self.rx_assembly = {0: bytearray(), 1: bytearray()}
                    self.stats.rx_discards += 1
                stream = 1 if lc.flags & FLAG_PRIO_STREAM else 0
                self.rx_assembly[stream].extend(payload)
                if lc.flags & FLAG_LAST_FRAGMENT:
                    done.append(bytes(self.rx_assembly[stream]))
                    self.delivered.append(bytes(self.rx_assembly[stream]))
                    self.delivered_src.append(self.peer_id if self.my_id else 0)
                    self.rx_assembly[stream] = bytearray()
            self.last_rx_seq = lc.seq
            self._reply_due = True  # data frames must be answered (ack)
        return done
