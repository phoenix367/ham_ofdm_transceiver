"""Discrete-event model of many stations on several channels.

Granularity: burst windows, their blocks, and bitmap acks -- the regime
the measured 114 B/s comes from (mesh/linkmodel.py holds the timings).
What it models, each from the real station's rules:

  - RADIOS hold one channel at a time; a retune makes a radio deaf and
    silent for `retune_s`. A station has one radio, or two (a gateway
    under the cells strategy with radios=2).
  - CARRIER SENSE on the radio's own channel: busy while any transmitter
    is heard at >= cs_db (the energy detector's ~9 dB); quieter ones are
    hidden from it but still interfere.
  - RECEPTION per block: SINR = S / (N + every overlapping transmitter on
    the same channel), lost below the rung's sensitivity. A lost preamble
    or header loses the whole window; selective repeat resends only lost
    blocks; a lost ack makes the sender resend the window.
  - HALF DUPLEX per radio, and ONE CONVERSATION AT A TIME per radio (a
    frame from a third station while locked is dropped).
  - TIMEOUTS: the reply budget (its slack doubling per consecutive
    timeout up to x8, the C station's rto_backoff), a busy channel keeping
    the timer alive,
    backoff U(1, 6) s plus the hold-off (1x/2x/3x own air time from the
    second consecutive timeout), 8 tries then the item is dropped. As in
    station.c, the FIRST timeout of a burst window is forgiven by the
    ladder (bitmaps are routinely late), and so is one spent waiting
    behind other stations' traffic for longer than the reply's air time +
    2 s (ST_BUSY_FORGIVE_S); a reply keys the moment its channel goes
    idle, and an ack that arrives after the timeout is still taken. After
    a window times out the next attempt is a ONE-BLOCK PROBE (the C
    station's burst probe), not the window again: its bitmap says what is
    missing. The LADDER: two consecutive losses drop the link two rungs,
    four drop it to rung 0; below the burst floor (rung 4) an attempt is
    one legacy frame of 27 bytes at that rung (it restores the ladder, the
    model credits it no progress); any success jumps straight back to the
    link's rung (the fast start: one SNR report is enough). Observed on
    the C stack in the hidden-terminal run (results/hidden_terminal.md):
    2.2-2.5 s probes after timeouts, a sender at rung 0 sending one
    43.5-s frame and then rung 11.

Policies (mesh/assign.py): "home" -- a transfer runs on a channel the
receiver sits on (its cell's; the sender retunes there and back unless
it already has a radio there); "dynamic" -- request/grant on the control
channel, both ends retune to the granted data channel and come back.
Grants heard by third parties reserve their channel; a station away on a
data channel misses them. A sender whose exchange on the data channel
times out goes back to the control channel and asks again; a receiver
waits on the data channel while it is busy (its sender may be queued
behind another pair there) and goes home after DATA_WAIT_S of quiet.

Traffic: "saturated" (every station always has an item for a random
burst neighbour) or explicit flows. The model is deterministic for a
seed.
"""
from __future__ import annotations

import heapq
import math
import random
from dataclasses import dataclass, field

from . import linkmodel as L
from .assign import Plan
from .topology import Topology, CS_DB

LOCK_IDLE_S = 30.0       # a conversation lapses after this long quiet
DATA_WAIT_S = 12.0       # dynamic: a receiver gives up on a silent grant
REQ_BYTES = 4            # dynamic: request / grant frame payloads
GRANT_BYTES = 6


def lin(db):
    return 10.0 ** (db / 10.0)


class Tx:
    __slots__ = ("src", "radio", "ch", "start", "end", "kind", "dst", "rung",
                 "item", "frags", "starts", "block_s", "head_s", "meta")


class Radio:
    def __init__(self, st, idx, ch):
        self.st, self.idx, self.ch, self.park = st, idx, ch, ch
        self.stays = [[0.0, math.inf, ch]]    # [from, to, channel]
        self.tx_iv = []                       # own transmissions
        self.tx_until = 0.0
        self.not_before = 0.0
        self.ready = 0.0                      # retune done
        self.lock = None
        self.lock_until = 0.0
        self.reply_tok = 0
        self.reply_pending = False
        self.last_rx = -math.inf

    def retune(self, t, ch, dt, net):
        if ch == self.ch:
            return max(t, self.ready)
        self.stays[-1][1] = t
        self.stays.append([t + dt, math.inf, ch])
        if len(self.stays) > 24:
            del self.stays[:8]
        self.ch = ch
        self.ready = t + dt
        net.m["retune_s"] += dt
        return self.ready

    def on(self, ch, a, b):
        for f, to, c in reversed(self.stays):
            if f <= a:
                return c == ch and to >= b
        return False

    def transmitting(self, a, b):
        return any(s < b and e > a for s, e in self.tx_iv)

    def locked(self, t):
        return self.lock if (self.lock is not None
                             and t <= self.lock_until) else None


@dataclass
class LinkState:
    rung: int
    max_rung: int
    consec: int = 0


@dataclass
class Item:
    id: int
    src: int
    dst: int
    nbytes: int
    frag: int
    nfr: int
    t0: float
    radio: Radio = None
    ch: int = 0
    state: str = "prep"         # prep | req | ready
    away: bool = False
    acked: set = field(default_factory=set)
    rx: set = field(default_factory=set)
    delivered: bool = False
    tries: int = 0
    consec_to: int = 0
    attempt: int = 0
    probe: bool = False
    win_miss: int = 0           # timeouts of the current burst window
    busy_wait: float = 0.0      # time the pending timer was held by others
    last_air: float = 0.0
    d_est: float = 0.0


class Station:
    def __init__(self, sid, park):
        self.id = sid
        self.radios = [Radio(self, i, c) for i, c in enumerate(park)]
        self.item = None
        self.tok = 0
        self.flows = []             # explicit traffic: pending (dst, nbytes)
        self.resv = {}              # dynamic: channel -> reserved until


class Network:
    def __init__(self, topo: Topology, plan: Plan, seed: int = 0,
                 cs_db: float = CS_DB, retune_s: float = 0.1,
                 item_bytes: int = 3200, timing: L.Timing = L.TIMING):
        self.topo, self.plan, self.cs_db = topo, plan, cs_db
        self.retune_s, self.item_bytes, self.T = retune_s, item_bytes, timing
        self.rng = random.Random(seed)
        self.st = [Station(s, plan.park[s]) for s in range(topo.n)]
        self.links = {}
        self.q = []
        self.seq = 0
        self.now = 0.0
        self.chtx = {}
        self.next_id = 0
        self.saturated = True
        self.warmup = 0.0
        self.sources = set()
        self.m = dict(delivered=0, items_done=0, items_dropped=0,
                      per_src={}, air={}, wasted_air=0.0, retune_s=0.0,
                      done_times=[], delays=[])

    # --- engine --------------------------------------------------------

    def at(self, t, fn, *args):
        self.seq += 1
        heapq.heappush(self.q, (t, self.seq, fn, args))

    def run(self, until):
        while self.q and self.q[0][0] <= until:
            t, _, fn, args = heapq.heappop(self.q)
            self.now = t
            fn(*args)
        self.now = until
        return self

    def link(self, a, b):
        k = (a, b)
        if k not in self.links:
            r = self.topo.rung(a, b)
            self.links[k] = LinkState(rung=r, max_rung=r)
        return self.links[k]

    # --- traffic ---------------------------------------------------------

    def start_saturated(self, warmup=300.0):
        self.saturated, self.warmup = True, warmup
        for s in self.st:
            if self.topo.neighbours(s.id):
                self.at(self.rng.uniform(0.0, 1.0), self.next_item, s)

    def start_pairs(self, pairs, warmup=300.0):
        """Saturated one-way flows a -> b for each (a, b) in `pairs`."""
        self.saturated, self.warmup = False, warmup
        self.pairs = {a: b for a, b in pairs}
        for a in self.pairs:
            self.at(self.rng.uniform(0.0, 1.0), self.next_item, self.st[a])

    def add_flow(self, src, dst, nbytes, count=1, start=0.0):
        self.saturated = False
        s = self.st[src]
        s.flows.extend([(dst, nbytes)] * count)
        self.at(start, self.next_item, s)

    def next_item(self, s):
        if s.item is not None:
            return
        if self.saturated:
            dst = self.rng.choice(self.topo.neighbours(s.id))
            nbytes = self.item_bytes
        elif s.id in getattr(self, "pairs", {}):
            dst, nbytes = self.pairs[s.id], self.item_bytes
        elif s.flows:
            dst, nbytes = s.flows.pop(0)
        else:
            return
        self.sources.add(s.id)
        lk = self.link(s.id, dst)
        frag = L.frag_size(lk.rung)
        it = Item(self.next_id, s.id, dst, nbytes, frag,
                  L.frags_for(nbytes, lk.rung), self.now)
        self.next_id += 1
        it.d_est = self.est_duration(it, lk.rung)
        self.choose_channel(s, it)
        s.item = it
        self.kick(s, self.now)

    def est_duration(self, it, rung):
        n = L.window_len(rung, it.nfr, it.frag)
        per = L.stream(rung, n, it.frag)["seconds"] + L.ack_air(rung, n) + \
            self.T.gap_before_ack_s + self.T.gap_after_ack_s
        return per * math.ceil(it.nfr / n) + 2 * self.retune_s

    def choose_channel(self, s, it):
        dst = self.st[it.dst]
        if self.plan.policy == "dynamic":
            it.radio, it.ch, it.state = s.radios[0], self.plan.control, "req"
            return
        for c in [r.park for r in dst.radios]:
            for r in s.radios:
                if r.park == c:
                    it.radio, it.ch, it.state = r, c, "prep"
                    return
        it.radio, it.ch, it.state = s.radios[0], dst.radios[0].park, "prep"

    # --- transmit side ---------------------------------------------------

    def kick(self, s, t):
        s.tok += 1
        self.at(t, self.try_send, s, s.tok)

    def sensed_until(self, radio, t):
        until = None
        for u in self.chtx.get(radio.ch, ()):
            if u.start <= t < u.end and u.src != radio.st.id \
                    and self.topo.snr[u.src, radio.st.id] >= self.cs_db:
                until = u.end if until is None else max(until, u.end)
        return until

    def try_send(self, s, tok):
        if tok != s.tok or s.item is None:
            return
        it, r, t = s.item, s.item.radio, self.now
        lk = r.locked(t)
        if lk is not None and lk != it.dst:
            return self.kick(s, t + 0.5)
        if r.tx_until > t or t < r.not_before:
            return self.kick(s, max(r.tx_until, r.not_before))
        if it.state == "prep":
            if r.ch != it.ch:
                it.away = it.ch != r.park
                return self.kick(s, r.retune(t, it.ch, self.retune_s, self))
            it.state = "ready"
        if t < r.ready:
            return self.kick(s, r.ready)
        busy = self.sensed_until(r, t)
        if busy is not None:      # keyed at the idle edge, like a reply
            return self.kick(s, busy + self.rng.uniform(0.0, self.T.jitter_s))
        lkst = self.link(s.id, it.dst)
        r.lock, r.lock_until = it.dst, t + LOCK_IDLE_S
        it.attempt += 1
        it.busy_wait = 0.0
        slack = self.T.reply_slack_s * (2 ** min(it.consec_to, 3))
        if it.state == "req":
            rung = L.ack_rung(lkst.rung)
            tx = self.transmit(r, "req", it.dst, rung, L.frame_air(rung, REQ_BYTES),
                               item=it)
            budget = tx.end + self.T.gap_before_ack_s + \
                L.frame_air(rung, GRANT_BYTES) + slack
        elif lkst.rung < L.BURST_MIN_RUNG:
            # below the burst floor: one legacy frame (27 B) at this rung
            air = L.frame_air(max(lkst.rung, 0), 27)
            tx = self.transmit(r, "legacy", it.dst, max(lkst.rung, 0), air,
                               item=it)
            budget = tx.end + self.T.gap_before_ack_s + \
                L.frame_air(L.ack_rung(max(lkst.rung, 0)), 1) + slack
        else:
            todo = [f for f in range(it.nfr) if f not in it.acked]
            n = 1 if it.probe else L.window_len(lkst.rung, len(todo), it.frag)
            lay = L.stream(lkst.rung, n, it.frag)
            tx = self.transmit(r, "win", it.dst, lkst.rung, lay["seconds"],
                               item=it)
            tx.frags, tx.starts = todo[:n], lay["starts"]
            tx.block_s, tx.head_s = lay["block_s"], lay["head_s"]
            budget = tx.end + self.T.gap_before_ack_s + \
                L.ack_air(lkst.rung, n) + slack + \
                (self.T.stream_commit_s if n > 1 else 0.0)
        it.last_air = tx.end - tx.start
        self.at(budget, self.timeout, s, it.id, it.attempt)

    def transmit(self, r, kind, dst, rung, air, item=None, meta=None):
        t = self.now
        tx = Tx()
        tx.src, tx.radio, tx.ch, tx.start, tx.end = r.st.id, r, r.ch, t, t + air
        tx.kind, tx.dst, tx.rung, tx.item, tx.meta = kind, dst, rung, item, meta
        tx.frags, tx.starts, tx.block_s, tx.head_s = (), (), 0.0, air
        lst = self.chtx.setdefault(r.ch, [])
        lst.append(tx)
        if len(lst) > 64:
            self.chtx[r.ch] = [u for u in lst if u.end > t - 120.0]
        r.tx_until = tx.end
        r.tx_iv.append((t, tx.end))
        if len(r.tx_iv) > 16:
            del r.tx_iv[:8]
        self.m["air"][kind] = self.m["air"].get(kind, 0.0) + air
        self.at(tx.end, self.end_tx, tx)
        return tx

    def timeout(self, s, item_id, attempt):
        it = s.item
        if it is None or it.id != item_id or it.attempt != attempt:
            return
        t, r = self.now, it.radio
        busy = self.sensed_until(r, t)
        if busy is not None:      # a busy channel keeps the timer alive
            it.busy_wait += busy - t
            return self.at(busy, self.timeout, s, item_id, attempt)
        it.tries += 1
        it.consec_to += 1
        lk = self.link(s.id, it.dst)
        if it.state != "req":
            it.win_miss += 1
            forgiven = it.win_miss == 1 or it.busy_wait > \
                L.ack_air(lk.rung, 1) + 2.0
            if not forgiven:
                lk.consec += 1
                if lk.consec >= 4:
                    lk.rung = 0
                elif lk.consec == 2:
                    lk.rung = max(0, lk.rung - 2)
            it.probe = True
        if it.tries >= self.T.max_tries:
            return self.finish(s, ok=False)
        if self.plan.policy == "dynamic" and it.state == "ready":
            # contact lost on the data channel: rendezvous again
            it.state, it.ch = "req", self.plan.control
            if r.ch != self.plan.control:
                r.retune(t, self.plan.control, self.retune_s, self)
        back = self.rng.uniform(self.T.backoff_lo_s, self.T.backoff_hi_s)
        if it.consec_to >= 2:
            back += min(it.consec_to - 1, self.T.hold_max_x) * it.last_air
        it.attempt += 1
        self.kick(s, t + back)

    def finish(self, s, ok):
        it, t = s.item, self.now
        r = it.radio
        if r.lock == it.dst:
            r.lock = None
        if ok:
            self.m["items_done"] += 1
        else:
            self.m["items_dropped"] += 1
        back = t
        if self.plan.policy == "dynamic" and r.ch != self.plan.control:
            back = r.retune(t, self.plan.control, self.retune_s, self)
        elif it.away and r.ch != r.park:
            back = r.retune(t, r.park, self.retune_s, self)
        s.item = None
        self.at(back + self.T.gap_after_ack_s, self.next_item, s)

    # --- receive side ----------------------------------------------------

    def rx_radio(self, tx, sid):
        for r in self.st[sid].radios:
            if r.on(tx.ch, tx.start, tx.end) and not r.transmitting(
                    tx.start, tx.end) and r.ready <= tx.start:
                return r
        return None

    def sinr_ok(self, tx, sid, a, b, rung):
        s = lin(self.topo.snr[tx.src, sid])
        i = 0.0
        for u in self.chtx.get(tx.ch, ()):
            if u is not tx and u.src != sid and u.start < b and u.end > a:
                i += lin(self.topo.snr[u.src, sid])
        return 10.0 * math.log10(s / (1.0 + i)) >= L.sens_db(rung)

    def end_tx(self, tx):
        tx.radio.not_before = tx.end + self.T.turnaround_s / 2
        {"win": self.got_window, "ack": self.got_ack, "req": self.got_req,
         "grant": self.got_grant, "legacy": self.got_legacy}[tx.kind](tx)

    def reply(self, r, kind, dst, rung, air, item, meta, earliest, tok=None):
        """A reply from radio r: keyed at `earliest` once its channel is
        idle and it is not transmitting. A newer reply supersedes."""
        if tok is None:
            r.reply_tok += 1
            r.reply_pending = True
            tok = r.reply_tok
            return self.at(earliest, self.reply, r, kind, dst, rung, air,
                           item, meta, earliest, tok)
        if tok != r.reply_tok:
            return
        t = self.now
        if r.tx_until > t or t < r.ready:
            return self.at(max(r.tx_until, r.ready), self.reply, r, kind, dst,
                           rung, air, item, meta, earliest, tok)
        busy = self.sensed_until(r, t)
        if busy is not None:      # keyed the moment the channel goes idle
            return self.at(busy + self.rng.uniform(0.0, self.T.jitter_s),
                           self.reply, r, kind, dst, rung, air, item, meta,
                           earliest, tok)
        r.reply_pending = False
        self.transmit(r, kind, dst, rung, air, item=item, meta=meta)

    def got_window(self, tx):
        it, t = tx.item, self.now
        r = self.rx_radio(tx, it.dst)
        ok_head = r is not None and r.locked(t) in (None, it.src) and \
            self.sinr_ok(tx, it.dst, tx.start, tx.start + tx.head_s, tx.rung)
        if not ok_head:
            self.m["wasted_air"] += tx.end - tx.start
            return
        got = 0
        for f, off in zip(tx.frags, tx.starts):
            a = tx.start + off
            if self.sinr_ok(tx, it.dst, a, a + tx.block_s, tx.rung):
                it.rx.add(f)
                got += 1
        self.m["wasted_air"] += (len(tx.frags) - got) * tx.block_s
        r.lock, r.lock_until, r.last_rx = it.src, t + LOCK_IDLE_S, t
        complete = len(it.rx) == it.nfr
        if complete and not it.delivered:
            it.delivered = True
            if t >= self.warmup:
                self.m["delivered"] += it.nbytes
                self.m["per_src"][it.src] = \
                    self.m["per_src"].get(it.src, 0) + it.nbytes
                self.m["delays"].append(t - it.t0)
            self.m["done_times"].append(t)
        rung = L.ack_rung(self.link(it.dst, it.src).rung)
        self.reply(r, "ack", it.src, rung, L.ack_air(rung, len(tx.frags)),
                   it, {"bitmap": frozenset(it.rx), "final": complete},
                   t + self.T.gap_before_ack_s)

    def got_legacy(self, tx):
        """A legacy frame below the burst floor: answered by a plain ack
        that carries no fragments (it restores the ladder)."""
        it, t = tx.item, self.now
        r = self.rx_radio(tx, it.dst)
        if r is None or r.locked(t) not in (None, it.src) or not self.sinr_ok(
                tx, it.dst, tx.start, tx.end, tx.rung):
            self.m["wasted_air"] += tx.end - tx.start
            return
        r.lock, r.lock_until, r.last_rx = it.src, t + LOCK_IDLE_S, t
        rung = L.ack_rung(max(self.link(it.dst, it.src).rung, 0))
        self.reply(r, "ack", it.src, rung, L.frame_air(rung, 1), it,
                   {"bitmap": frozenset(it.rx), "final": False},
                   t + self.T.gap_before_ack_s)

    def got_ack(self, tx):
        it, t = tx.item, self.now
        s = self.st[it.src]
        if tx.meta["final"]:                 # the receiver's side is done
            rr = tx.radio
            if rr.lock == it.src:
                rr.lock = None
            if self.plan.policy == "dynamic" and rr.ch != self.plan.control:
                rr.retune(tx.end, self.plan.control, self.retune_s, self)
        if s.item is not it:
            return
        r = self.rx_radio(tx, it.src)
        if r is None or r is not it.radio or not self.sinr_ok(
                tx, it.src, tx.start, tx.end, tx.rung):
            self.m["wasted_air"] += tx.end - tx.start
            return
        it.acked |= tx.meta["bitmap"]
        it.attempt += 1                       # the pending timeout is stale
        it.consec_to = 0
        it.win_miss = 0
        it.probe = False
        lk = self.link(it.src, it.dst)
        lk.consec = 0
        lk.rung = lk.max_rung                 # the fast start
        if len(it.acked) >= it.nfr:
            self.finish(s, ok=True)
        else:
            self.kick(s, t + self.T.gap_after_ack_s)

    # --- dynamic: request / grant on the control channel -----------------

    def got_req(self, tx):
        it, t = tx.item, self.now
        r = self.rx_radio(tx, it.dst)
        if r is None or r.ch != self.plan.control or r.locked(t) not in (
                None, it.src) or not self.sinr_ok(tx, it.dst, tx.start,
                                                  tx.end, tx.rung):
            self.m["wasted_air"] += tx.end - tx.start
            return
        d = self.st[it.dst]
        free = [c for c in self.plan.data if d.resv.get(c, 0.0) <= t]
        ch = self.rng.choice(free) if free else min(
            self.plan.data, key=lambda c: d.resv.get(c, 0.0))
        r.lock, r.lock_until = it.src, t + LOCK_IDLE_S
        rung = L.ack_rung(self.link(it.dst, it.src).rung)
        self.reply(r, "grant", it.src, rung, L.frame_air(rung, GRANT_BYTES),
                   it, {"ch": ch, "dur": it.d_est},
                   t + self.T.gap_before_ack_s)

    def got_grant(self, tx):
        it, t = tx.item, self.now
        ch, dur = tx.meta["ch"], tx.meta["dur"]
        rr = tx.radio                       # the receiver, now committed
        self.st[it.dst].resv[ch] = max(self.st[it.dst].resv.get(ch, 0.0),
                                       t + dur)
        for x in self.st:                   # third parties that heard it
            if x.id in (it.src, it.dst):
                continue
            xr = self.rx_radio(tx, x.id)
            if xr is not None and self.sinr_ok(tx, x.id, tx.start, tx.end,
                                               tx.rung):
                x.resv[ch] = max(x.resv.get(ch, 0.0), t + dur)
        ready = rr.retune(t, ch, self.retune_s, self)
        rr.last_rx = ready
        self.at(ready + DATA_WAIT_S, self.data_wait, rr, it.src, ready)
        s = self.st[it.src]
        if s.item is not it:
            return
        r = self.rx_radio(tx, it.src)
        if r is None or r is not it.radio or not self.sinr_ok(
                tx, it.src, tx.start, tx.end, tx.rung):
            self.m["wasted_air"] += tx.end - tx.start
            return                          # the sender times out and asks again
        it.attempt += 1
        it.consec_to = 0
        it.ch, it.state = ch, "ready"
        self.kick(s, r.retune(t, ch, self.retune_s, self) + 0.01)

    def data_wait(self, r, src, since):
        """A receiver on a data channel whose sender went quiet goes home.
        A transmission from the sender still on the air is activity: a
        window outlasts the watchdog (measured in the model's own first
        run: the receiver left mid-window and every window was lost)."""
        if r.ch == self.plan.control or r.locked(self.now) not in (None, src):
            return
        if r.reply_pending:       # an ack still owed: not idle
            return self.at(self.now + 1.0, self.data_wait, r, src, self.now)
        busy = self.sensed_until(r, self.now)
        if busy is not None:      # another pair holds the channel: wait
            return self.at(busy + DATA_WAIT_S, self.data_wait, r, src, busy)
        live = [u.end for u in self.chtx.get(r.ch, ())
                if u.src == src and u.start <= self.now < u.end]
        if live:
            return self.at(max(live) + DATA_WAIT_S, self.data_wait, r, src,
                           max(live))
        if r.last_rx > since:
            return self.at(r.last_rx + DATA_WAIT_S, self.data_wait, r, src,
                           r.last_rx)
        if r.lock == src:
            r.lock = None
        r.retune(self.now, self.plan.control, self.retune_s, self)

    # --- results -------------------------------------------------------

    def results(self):
        span = self.now - self.warmup
        per = [self.m["per_src"].get(sid, 0) / span
               for sid in sorted(self.sources)]
        jain = (sum(per) ** 2 / (len(per) * sum(x * x for x in per))
                if per and sum(per) > 0 else 0.0)
        air = sum(self.m["air"].values())
        ctl = self.m["air"].get("req", 0.0) + self.m["air"].get("grant", 0.0)
        d = self.m["delays"]
        return {
            "throughput_Bps": self.m["delivered"] / span if span > 0 else 0.0,
            "jain": jain,
            "items_done": self.m["items_done"],
            "items_dropped": self.m["items_dropped"],
            "mean_delay_s": sum(d) / len(d) if d else None,
            "wasted_air_share": self.m["wasted_air"] / air if air else 0.0,
            "control_air_share": ctl / air if air else 0.0,
            "retune_share": self.m["retune_s"] / (self.now * self.topo.n),
            "conflicts": self.plan.conflicts,
        }


def random_pairs(topo, seed=0, fraction=1.0):
    """A random set of disjoint burst-neighbour pairs (a greedy random
    matching): each station is a sender or a receiver at most once, so
    the aggregate measures how many transfers the channels can carry at
    once, not the one-conversation rule's busy drops."""
    rng = random.Random(seed)
    order = list(range(topo.n))
    rng.shuffle(order)
    used, pairs = set(), []
    for a in order:
        if a in used:
            continue
        cand = [b for b in topo.neighbours(a) if b not in used]
        if cand:
            b = rng.choice(cand)
            pairs.append((a, b))
            used |= {a, b}
    rng.shuffle(pairs)
    return pairs[:max(1, int(round(len(pairs) * fraction)))]


def simulate(topo, plan, seconds=3600.0, warmup=300.0, seed=0,
             traffic="pairs", **kw):
    net = Network(topo, plan, seed=seed, **kw)
    if traffic == "pairs":
        net.start_pairs(random_pairs(topo, seed), warmup)
    else:
        net.start_saturated(warmup)
    net.run(seconds)
    return net.results()
