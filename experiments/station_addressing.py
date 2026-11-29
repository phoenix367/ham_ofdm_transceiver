"""Station addressing in the Python station (ofdm_phy/station.py) -- the
twin of the C regressions in cport/tests/test_link.c ("addressing: ...").

Several stations share ONE simplex channel and hold one conversation at a
time. The destination rides in the header CRC seed and the source in a
1-byte payload prefix; a station switches peers only when it is quiet, and
a frame from a third station while it is not is dropped untouched.

Most cases run over a pass-through PHY that still keeps the HEADER honest:
it encodes the real 25-bit header under the destination's seed and decodes
it under the receiver's own id, so a frame for another station fails
exactly where the CRC makes it fail on the air. Frames last their true air
time, so carrier sense, listen windows and the ladder behave as they do
with samples. The last case is a three-station session over the full float
PHY (simulate_channel), every frame demodulated by both other stations.

Run:  python experiments/station_addressing.py [--quick]   (~20 s;
      --quick skips the real-PHY session)
"""

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from ofdm_phy import simulate_channel
from ofdm_phy.fixed import FixedPHY
from ofdm_phy.link import LADDER, LinkControl
from ofdm_phy.modes import LinkMode, make_modem
from ofdm_phy.packets import Data, Header, PacketCRCMissmatch, PacketType
from ofdm_phy.station import (ADDR_MAX, FLAG_NO_DATA, FS, MAX_TRIES,
                              PARTIAL_STALE_S, PEER_FORGET_S, PEERS,
                              LinkStation, estimate_air_time)
from ofdm_phy.transceiver import DemodError, Transceiver

_RUNG = {(r.mode, r.mod, r.spd): i for i, r in enumerate(LADDER)}


class _Frame(np.ndarray):
    """A frame's samples (silence, its true air time) plus its contents."""


class _Stats:
    snr_db, cfo_hz, harq_combined = 10.0, 0.0, False


class AirPHY:
    """build_frame encodes the real header with the destination's seed;
    demod_frame_auto decodes it under the receiver's id and raises the
    PHY's DemodError where the CRC fails. `built` logs every frame."""

    def __init__(self):
        self.built = []      # (sender id, dst, rung, pkt)
        self.owner = {}      # id(station) -> station id, set by Net

    def build_frame(self, pkt, mode, mod, spd, addr=0):
        rung = _RUNG[(mode, mod, spd)]
        n = int(round(estimate_air_time(rung, len(pkt.payload)) * FS))
        sig = np.zeros(n).view(_Frame)
        sig.hdr = Header(ver=1, typ=PacketType.DATA, mod=mod, spd=spd,
                         len=len(pkt.encode())).encode(addr=addr)
        sig.pkt = pkt
        sig.dst = addr
        sig.rung = rung
        self.built.append((pkt.payload[0] if addr else None, addr, rung, pkt))
        return sig

    def demod_frame_auto(self, samples, prev_data_llrs=None, addr=0):
        try:
            Header.decode(samples.hdr, addr=addr)
        except PacketCRCMissmatch:
            raise DemodError("head")
        return samples.pkt, _Stats(), None


class Net:
    """One simplex channel: every station hears every transmission but its
    own, overlapping transmissions garble each other, carrier sense is the
    channel's state. Stations in `off` neither transmit nor hear."""

    def __init__(self, stations, seed=0, tick=0.25):
        self.st = list(stations)
        self.rng = np.random.default_rng(seed)
        self.tick = tick
        self.active = []
        self.t = 0.0
        self.off = set()
        self.frames = []     # (t_end, sender, sig)

    def step(self):
        t = self.t
        for tx in [x for x in self.active if t >= x["end"]]:
            self.active.remove(tx)
            tx["owner"].on_tx_end(tx["end"])
            self.frames.append((tx["end"], tx["owner"], tx["sig"]))
            if tx["collided"]:
                continue
            for rx in self.st:
                if rx is not tx["owner"] and rx not in self.off:
                    rx.rx_frame(tx["sig"], tx["end"])
        order = list(self.st)
        self.rng.shuffle(order)
        for s in order:
            if s in self.off or any(x["owner"] is s for x in self.active):
                continue
            sig = s.poll_tx(t, bool(self.active))
            if sig is not None:
                new = {"owner": s, "sig": sig, "start": t,
                       "end": t + len(sig) / FS, "collided": False}
                for o in self.active:
                    o["collided"] = new["collided"] = True
                self.active.append(new)
        self.t += self.tick

    def run(self, until, cond=lambda: False):
        while self.t < until:
            self.step()
            if cond():
                return True
        return False

    def settle(self, until):
        """Run until nobody has traffic or owes anything."""
        return self.run(until, lambda: not self.active and all(
            not s.has_traffic() and not s._reply_due for s in self.st))


def mk(sid, phy, peer=0, seed=None, **kw):
    return LinkStation(f"s{sid}", np.random.default_rng(seed or sid),
                       phy=phy, station_id=sid, peer=peer, **kw)


def climb(st, peer, t=0.0, rung=11):
    """Give `st` a link to `peer` already at a NORMAL rung (short frames).
    After select(): the switch loads the table entry's own controller."""
    assert st.select(peer, t)
    st.ctl.peer_req, st.ctl.peer_report_db, st.ctl.peer_req_time = rung, 20.0, t


def sent_by(phy, sid):
    return [b for b in phy.built if b[0] == sid]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true",
                    help="skip the three-station real-PHY session")
    args = ap.parse_args()
    fails = 0

    def check(name, ok):
        nonlocal fails
        print(("PASS: " if ok else "FAIL: ") + name)
        fails += not ok

    # --- 1. a pair: chat and a multi-fragment message, each way ----------
    phy = AirPHY()
    a, b = mk(1, phy, peer=2), mk(2, phy, peer=1)
    net = Net([a, b], seed=1)
    bulk = bytes(range(1, 61))
    a.submit(b"hello B", "interactive")
    a.submit(bulk, "bulk")
    b.submit(b"hi A", "interactive")
    net.settle(2000)
    a_frames = sent_by(phy, 1)
    data = [f for f in a_frames
            if not LinkControl.unpack(f[3].reserved).flags & FLAG_NO_DATA]
    acks = [f for f in sent_by(phy, 2)
            if LinkControl.unpack(f[3].reserved).flags & FLAG_NO_DATA]
    check(f"pair: B got {len(b.delivered)} messages from {b.delivered_src}, "
          f"A got {a.delivered} from {a.delivered_src}",
          b.delivered == [b"hello B", bulk] and b.delivered_src == [1, 1]
          and a.delivered == [b"hi A"] and a.delivered_src == [2])
    check(f"pair: every frame carries its source and is addressed to the "
          f"other ({len(phy.built)} frames); data <= 27 B with the source "
          f"byte, acks are the source byte alone",
          all(f[0] is not None and f[1] == 3 - f[0] for f in phy.built)
          and all(len(f[3].payload) <= 27 for f in data)
          and acks and all(len(f[3].payload) == 1 for f in acks))

    # --- 2. a third station mid-conversation -----------------------------
    phy = AirPHY()
    a, b, c = mk(1, phy, peer=2), mk(2, phy, peer=1), mk(3, phy, peer=2)
    climb(a, 2)
    climb(b, 1)
    net = Net([a, b, c], seed=2)
    big = bytes(np.random.default_rng(3).integers(0, 256, 240, dtype=np.uint8))
    a.submit(big, "bulk")
    net.run(500, lambda: len(b.rx_assembly[0]) > 0)
    c.submit(b"C calling B", "interactive")
    net.settle(4000)
    a_charged = a.stats.timeouts - a.stats.timeouts_forgiven
    check(f"third station: B delivered {[len(m) for m in b.delivered]} B "
          f"from {b.delivered_src}, busy drops {b.stats.rx_busy_drops}, "
          f"discards {b.stats.rx_discards}",
          b.delivered == [big, b"C calling B"] and b.delivered_src == [1, 3]
          and b.stats.rx_busy_drops > 0 and b.stats.rx_discards == 0
          and a.stats.dropped == 0 and c.stats.dropped == 0)
    check(f"third station: A's ladder not charged for C's traffic "
          f"({a.stats.timeouts} timeouts, {a.stats.timeouts_forgiven} "
          f"forgiven, A's rungs {sorted({f[2] for f in sent_by(phy, 1)})})",
          a_charged == 0 and min(f[2] for f in sent_by(phy, 1)) >= 10)

    # --- 3. the table remembers each peer's link -------------------------
    phy = AirPHY()
    a, b, c = mk(1, phy, peer=2), mk(2, phy, peer=1), mk(3, phy, peer=1)
    net = Net([a, b, c], seed=3)
    for i in range(6):                       # A <-> B until the ladder climbs
        a.submit(b"to B %d" % i, "bulk")
        net.settle(net.t + 1000)
    r_b = max(f[2] for f in sent_by(phy, 1))
    a.submit(b"to C", "bulk", dst=3)
    n0 = len(phy.built)
    net.settle(net.t + 1000)
    first_c = next(f for f in phy.built[n0:] if f[0] == 1)
    want = a.peer_link(2)["ctl"].tx_rung_for_class(net.t, "bulk")
    a.submit(b"back to B", "bulk")
    n0 = len(phy.built)
    net.settle(net.t + 1000)
    first_b = next(f for f in phy.built[n0:] if f[0] == 1)
    info = {p["id"]: p for p in a.peers_info(net.t)}
    check(f"memory: B's link climbed to rung {r_b}, C started at "
          f"{first_c[2]}, back to B at {first_b[2]} (its saved link says "
          f"{want}); table {sorted(info)}",
          r_b >= 8 and first_c[1] == 3 and first_c[2] == 0
          and first_b[1] == 2 and first_b[2] == want and want >= r_b - 2
          and sorted(info) == [2, 3] and info[2]["active"]
          and b.delivered[-1] == b"back to B" and c.delivered == [b"to C"]
          and c.delivered_src == [1])

    # --- 4. a stale partial: expire, poison, jump ------------------------
    phy = AirPHY()
    a, b, c = mk(1, phy, peer=2), mk(2, phy, peer=1), mk(3, phy, peer=2)
    climb(a, 2)
    net = Net([a, b, c], seed=4)
    dead = bytes(range(100, 160))            # three fragments
    a.submit(dead, "bulk")
    # A goes off the air once B holds the first fragment: B's ack is lost,
    # so A comes back with that fragment (a duplicate) and then the +1
    net.run(500, lambda: len(b.rx_assembly[0]) > 0)
    t_heard = net.t
    net.off.add(a)
    c.max_tries = 20                         # outlast the stale time
    c.submit(b"C waits", "interactive")
    net.run(t_heard + PARTIAL_STALE_S - 10)
    early = (b.stats.rx_busy_drops, list(b.delivered))
    net.run(t_heard + 3000, lambda: b"C waits" in b.delivered)
    ia = b._peer_find(1)
    check(f"stale partial: before {PARTIAL_STALE_S:.0f} s C was dropped "
          f"{early[0]}x and nothing delivered; then B expired A's partial "
          f"(discards {b.stats.rx_discards}), poisoned A, took C's message",
          early[0] > 0 and early[1] == [] and b.delivered == [b"C waits"]
          and b.delivered_src == [3] and b.stats.rx_discards == 1
          and b.peers[ia].rx_poison)
    net.off.discard(a)                       # A returns, mid-message
    a.submit(b"fresh", "bulk")
    net.settle(net.t + 6000)
    check(f"stale partial: A's +1 fragments were dropped unanswered until "
          f"it gave up (dropped {a.stats.dropped}); the next message "
          f"arrives whole: {b.delivered}",
          a.stats.dropped == 1 and b.delivered == [b"C waits", b"fresh"]
          and b.delivered_src == [3, 1] and not b.peers[ia].rx_poison)

    # --- 5. every quiet term alone blocks a switch -----------------------
    phy = AirPHY()
    s = mk(1, phy)
    assert s.select(2, 10.0)
    s.peers[s.ai].heard_t = 10.0             # heard just now: no expiry
    terms = {
        "pending": lambda v: setattr(s, "pending", {"x": 1} if v else None),
        "cur_prio": lambda v: setattr(s, "cur_prio", {"x": 1} if v else None),
        "cur_bulk": lambda v: setattr(s, "cur_bulk", {"x": 1} if v else None),
        "reply_due": lambda v: setattr(s, "_reply_due", v),
        "await_until": lambda v: setattr(s, "await_until", 30.0 if v else None),
        "assembly 0": lambda v: s.rx_assembly.__setitem__(0, bytearray(b"x" if v else b"")),
        "assembly 1": lambda v: s.rx_assembly.__setitem__(1, bytearray(b"x" if v else b"")),
    }
    blocked = []
    for name, setter in terms.items():
        setter(True)
        blocked.append((name, not s.select(3, 10.0) and s.peer_id == 2))
        setter(False)
    free = s.select(3, 10.0) and s.peer_id == 3
    check("quiet: each term alone blocks a switch ("
          + ", ".join(n for n, ok in blocked if ok) + "); none set, it switches",
          all(ok for _, ok in blocked) and free)

    # --- 6. a message for C neither preempts B's transfer nor makes no-data
    phy = AirPHY()
    a, b, c = mk(1, phy, peer=2), mk(2, phy, peer=1), mk(3, phy, peer=1)
    climb(a, 2)
    net = Net([a, b, c], seed=6)
    a.submit(bytes(range(1, 101)), "bulk")
    net.run(500, lambda: len(b.rx_assembly[0]) > 0)
    a.submit(b"for C, urgent", "interactive", dst=3)
    net.settle(3000)
    seq = [f[1] for f in sent_by(phy, 1)]
    nodata = [f for f in sent_by(phy, 1)
              if LinkControl.unpack(f[3].reserved).flags & FLAG_NO_DATA]
    check(f"queue: A's frames went to {''.join(map(str, seq))} -- B's "
          f"transfer finished before the interactive for C, no no-data "
          f"frames ({len(nodata)})",
          seq == sorted(seq) and seq[-1] == 3 and not nodata
          and b.delivered == [bytes(range(1, 101))]
          and c.delivered == [b"for C, urgent"])

    # --- 7. the table: full refuses, idle peers are evicted LRU ----------
    phy = AirPHY()
    s = mk(1, phy)
    for i in range(PEERS):
        assert s.select(2 + i, float(i))
    s.submit(b"x", "interactive", dst=50)
    s.poll_tx(100.0, False)
    refused = (s.stats.rx_refused, s.stats.dropped, s.has_traffic())
    s.submit(b"y", "interactive", dst=50)
    sig = s.poll_tx(PEER_FORGET_S + 100.0, False)
    ids = sorted(m.id for m in s.peers)
    check(f"table: full of recent peers, a 9th is refused (refused "
          f"{refused[0]}, dropped {refused[1]}); after {PEER_FORGET_S:.0f} s "
          f"the least recently used (id 2) makes room: {ids}",
          refused == (1, 1, False) and sig is not None and sig.dst == 50
          and 2 not in ids and 50 in ids and s.peer_id == 50)
    s.set_id(7)
    check("table: a new id forgets every peer and drops traffic",
          s.my_id == 7 and not any(m.id for m in s.peers)
          and s.peer_id == 0 and not s.has_traffic())

    # --- 8. small rules --------------------------------------------------
    phy = AirPHY()
    b = mk(2, phy)
    r4 = LADDER[4]
    bad = []
    for src in (0, 2, 255):
        pkt = Data(reserved=LinkControl(seq=1, ack=0, req_rung=0, snr_db=0.0,
                                        freq_corr_hz=0.0, flags=1).pack(),
                   payload=bytes([src]) + b"zz")
        sig = phy.build_frame(pkt, r4.mode, r4.mod, r4.spd, addr=2)
        b.rx_frame(sig, 1.0)
        bad.append(b.stats.rx_frames)
    check(f"source 0 / own id / 255 refused before any state "
          f"(refused {b.stats.rx_refused}, rx_frames {bad})",
          b.stats.rx_refused == 3 and bad == [0, 0, 0] and not b.delivered)

    phy = AirPHY()
    b = mk(2, phy)
    a1 = mk(1, phy, peer=2)
    net = Net([a1, b], seed=8)
    a1.submit(b"m1", "interactive")
    net.settle(1000)
    a2 = mk(1, phy, peer=2, seed=11)         # A restarted: seq from scratch
    net.st = [a2, b]
    net.t += PEER_FORGET_S + 10
    a2.submit(b"m2", "interactive")
    net.settle(net.t + 1000)
    check(f"forget: a peer unheard {PEER_FORGET_S:.0f} s restarts its "
          f"sequence and is not taken for a duplicate: {b.delivered}",
          b.delivered == [b"m1", b"m2"])

    phy = AirPHY()
    s = mk(1, phy, peer=2)
    s.max_tries = 0
    s.submit(b"nobody", "interactive")
    net = Net([s], seed=9)
    net.settle(20000)
    check(f"max_tries 0 means {MAX_TRIES} when addressed "
          f"({len(phy.built)} copies, dropped {s.stats.dropped})",
          len(phy.built) == MAX_TRIES and s.stats.dropped == 1)

    asks = {}
    for label, sid, anchor in (("addressed", 1, False),
                               ("addressed anchor", 1, True),
                               ("unaddressed", 0, False)):
        phy = AirPHY()
        s = LinkStation("x", np.random.default_rng(1), phy=phy,
                        station_id=sid, peer=2 if sid else 0,
                        freq_trim_cb=lambda hz: None, afc_anchor=anchor)
        if sid:
            s.select(2, 0.0)
        s._last_cfo_hz = 60.0
        s.submit(b"f", "interactive")
        s.poll_tx(0.0, False)
        asks[label] = LinkControl.unpack(phy.built[-1][3].reserved).freq_corr_hz
    check("AFC: only the anchor asks for corrections when addressed ("
          + ", ".join(f"{k} {v:+.0f} Hz" for k, v in asks.items()) + ")",
          asks["addressed"] == 0 and asks["addressed anchor"] != 0
          and asks["unaddressed"] != 0)

    got = {}
    for busy in (False, True):
        phy = AirPHY()
        s = mk(1, phy, peer=2)
        s.submit(b"q", "interactive")
        t = 0.0
        sig = s.poll_tx(t, False)
        t += len(sig) / FS
        s.on_tx_end(t)
        end = s.await_until + 30.0
        while t < end:                       # someone else holds the channel
            s.poll_tx(t, busy)
            t += 0.25
        s.poll_tx(t, False)                  # the timeout fires
        got[busy] = (s.stats.timeouts, s.stats.timeouts_forgiven,
                     s.ctl.consecutive_losses)
    check(f"busy wait: a timeout behind third-party traffic is forgiven "
          f"(busy {got[True]}, idle {got[False]}: timeouts, forgiven, losses)",
          got[True] == (1, 1, 0) and got[False] == (1, 0, 1))

    # --- 9. the header seed on the real PHYs -----------------------------
    hdr = Header(ver=1, typ=PacketType.DATA, mod=LADDER[4].mod,
                 spd=LADDER[4].spd, len=60)
    passes = []
    for dst in (0, 3, 254):
        bits = hdr.encode(addr=dst)
        ok = []
        for rx in range(256):
            try:
                Header.decode(bits, addr=rx)
                ok.append(rx)
            except PacketCRCMissmatch:
                pass
        passes.append(ok)
    bcn = Header(ver=1, typ=PacketType.BEACON, mod=LADDER[4].mod,
                 spd=LADDER[4].spd, len=90)
    bcn_ok = all(np.array_equal(bcn.encode(addr=d), bcn.encode())
                 for d in range(256))
    check(f"header: a DATA header addressed 0/3/254 passes only at "
          f"{passes}; id 0 is the unaddressed header; BEACON ignores it",
          passes == [[0], [3], [254]]
          and np.array_equal(hdr.encode(addr=0), hdr.encode()) and bcn_ok)
    pkt = Data(reserved=0, payload=b"\x01addressed")
    sig = Transceiver(make_modem(LinkMode.NORMAL)).build_frame(pkt, addr=3)
    fsig = FixedPHY().build_frame(pkt, LinkMode.NORMAL, LADDER[4].mod,
                                  LADDER[4].spd, addr=3)
    res = {}
    for label, demod in (
            ("float", lambda a: Transceiver(make_modem(LinkMode.NORMAL),
                                            addr=a).demod_frame(sig)[0]),
            ("fixed", lambda a: FixedPHY().demod_frame_auto(fsig, addr=a)[0])):
        res[label] = []
        for rx in (3, 2, 0):
            try:
                res[label].append(demod(rx).payload == pkt.payload)
            except DemodError:
                res[label].append(False)
    check(f"PHY: a frame for station 3 decodes at 3 and fails at 2 and 0 "
          f"(float {res['float']}, fixed {res['fixed']})",
          res["float"] == [True, False, False]
          and res["fixed"] == [True, False, False])

    # --- 10. three stations over the real float PHY ----------------------
    if not args.quick:
        fails += session_real_phy(check)

    print("ALL PASS" if not fails else f"{fails} FAILED")
    return 1 if fails else 0


def session_real_phy(check):
    """A -> B bulk while C chats to B and to A, and B answers C: every
    frame through simulate_channel, demodulated by BOTH other stations."""
    rng = np.random.default_rng(2026)
    A = LinkStation("A", np.random.default_rng(1), station_id=1, peer=2)
    B = LinkStation("B", np.random.default_rng(2), station_id=2, peer=1)
    C = LinkStation("C", np.random.default_rng(3), station_id=3, peer=2)
    bulk = bytes(np.random.default_rng(7).integers(0, 256, 150, dtype=np.uint8))
    A.submit(bulk, "bulk")
    C.submit(b"C TO B: QSL?", "interactive")
    C.submit(b"C TO A: 73", "interactive", dst=1)
    B.submit(b"B TO C: QSL TNX", "control", dst=3)
    want = {B: sorted([(1, bulk), (3, b"C TO B: QSL?")]),
            A: [(3, b"C TO A: 73")], C: [(2, b"B TO C: QSL TNX")]}
    stations = [A, B, C]
    heads = {s: 0 for s in stations}         # header failures per receiver
    active, t, collisions = [], 0.0, 0

    def rx(st, sig, t_end):
        n0 = st.stats.rx_frames
        st.rx_frame(sig, t_end)
        if st.stats.rx_frames == n0:
            heads[st] += 1

    while t < 3000:
        for tx in [x for x in active if t >= x["end"]]:
            active.remove(tx)
            tx["owner"].on_tx_end(tx["end"])
            if tx["collided"]:
                continue
            for st in stations:
                if st is tx["owner"]:
                    continue
                y = simulate_channel(tx["sig"].astype(np.float64),
                                     int(rng.integers(300, 1200)),
                                     float(rng.uniform(-40, 40)), FS,
                                     snr_db=2.0, rng=rng)
                rx(st, y, tx["end"])
        order = list(stations)
        rng.shuffle(order)
        for st in order:
            if any(x["owner"] is st for x in active):
                continue
            sig = st.poll_tx(t, bool(active))
            if sig is not None:
                new = {"owner": st, "sig": sig, "start": t,
                       "end": t + len(sig) / FS, "collided": False}
                for o in active:
                    o["collided"] = new["collided"] = True
                collisions += new["collided"]
                active.append(new)
        if not active and all(not s.has_traffic() and not s._reply_due
                              for s in stations):
            break
        t += 0.1
    got = {s: sorted(zip(s.delivered_src, s.delivered)) for s in stations}
    print(f"   session: {t:.0f} s, collisions {collisions}; "
          + "; ".join(f"{s.name} tx {s.stats.tx_frames} rx {s.stats.rx_frames}"
                      f" busy-drops {s.stats.rx_busy_drops} switches "
                      f"{s.stats.peer_switches} undecoded {heads[s]}"
                      for s in stations))
    ok = all(got[s] == want[s] for s in stations) \
        and not any(s.stats.dropped for s in stations)
    check("real PHY, three stations on one channel: every message arrived "
          "bit-exact with its sender, nothing dropped", ok)
    return 0


if __name__ == "__main__":
    sys.exit(main())
