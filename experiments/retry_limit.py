"""Retransmission limit, hold-off, sequence jump and the ack rung cap of
the Python station (ofdm_phy/station.py) -- the twin of the C regressions
in cport/tests/test_link.c ("retry limit", "hold-off", "seq jump",
"ack cap").

A pass-through PHY carries packets instead of samples, so a dead peer, a
lost acknowledgment or a one-way link is a line of code rather than a
noise level, and the run takes a second.

Run:  python experiments/retry_limit.py
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from ofdm_phy.station import (ACK_RUNG_MAX, FS, LOST_TRIES, MAX_TRIES,
                              LinkStation)


class _Stats:
    snr_db, cfo_hz, harq_combined = 10.0, 0.0, False


class LoopPHY:
    """build_frame() returns n silent samples and remembers the packet;
    demod_frame_auto() hands back whatever `src` built last."""

    def __init__(self, n=1200):
        self.n, self.last, self.src = n, None, None

    def build_frame(self, pkt, mode, mod, spd, addr=0):
        self.last = pkt
        return np.zeros(self.n)

    def demod_frame_auto(self, samples, prev_data_llrs=None, addr=0):
        return self.src.last, _Stats(), None


def station(seed, phy):
    s = LinkStation(f"s{seed}", np.random.default_rng(seed), phy=phy)
    # a link already at a NORMAL rung: frames are short, the test is fast
    s.ctl.peer_req, s.ctl.peer_report_db, s.ctl.peer_req_time = 11, 20.0, 0.0
    return s


def step(st, t, to=None):
    """Poll once; a frame is finished and, with `to`, delivered."""
    sig = st.poll_tx(t, False)
    if sig is None:
        return t + 0.25, False
    t += len(sig) / FS
    st.on_tx_end(t)
    if to is not None:
        to.rx_frame(sig, t)
    return t, True


def send_one(st, t, to=None):
    sent = False
    while not sent:
        t, sent = step(st, t, to)
    return t


def drain_dead(st, t, limit=1000):
    """Run st against nobody until it has no traffic; frames sent."""
    n = 0
    for _ in range(200000):
        if not st.has_traffic() or n >= limit:
            break
        t, sent = step(st, t)
        n += sent
    return t, n


def main():
    fails = 0

    def check(name, ok):
        nonlocal fails
        print(("PASS: " if ok else "FAIL: ") + name)
        fails += not ok

    s = station(1, LoopPHY())
    s.submit(b"hello", "interactive")
    t, n = drain_dead(s, 100.0)
    check(f"a silent peer gets exactly {MAX_TRIES} copies, then the message "
          f"is dropped ({n} sent)",
          n == MAX_TRIES and s.stats.dropped == 1 and s.peer_lost)
    for _ in range(3):
        s.submit(b"again", "interactive")
    t, n = drain_dead(s, t)
    check(f"queued messages to a lost peer get {LOST_TRIES} each ({n} sent)",
          n == 3 * LOST_TRIES and s.stats.dropped == 4)
    s.max_tries = 0
    s.submit(b"forever", "interactive")
    t, n = drain_dead(s, t, limit=3 * MAX_TRIES)
    check("max_tries 0 keeps retrying", n == 3 * MAX_TRIES and s.has_traffic())

    # hold-off: 10-second frames, the gap after each timeout
    s = station(2, LoopPHY(n=10 * FS))
    s.submit(b"hold", "interactive")
    t, gaps = 100.0, []
    for _ in range(6):
        t = send_one(s, t)
        t = s.await_until + 0.01
        s.poll_tx(t, False)               # the timeout fires
        gaps.append(s.not_before - t)     # 1..6 s backoff + hold-off
    want = [0, 1, 2, 3, 3, 3]
    check("hold-off 0, 1x, 2x, 3x the frame's air time: "
          + " ".join(f"{g:.1f}" for g in gaps) + " s",
          all(h * 10 + 1 - 1e-6 <= g <= h * 10 + 6 + 1e-6
              for h, g in zip(want, gaps)))

    # a message dropped mid-way is not glued onto the next one
    for heard in (False, True):
        pa, pb = LoopPHY(), LoopPHY()
        pa.src, pb.src = pb, pa           # each demods what the other built
        a, b = station(3, pa), station(4, pb)
        a.submit(bytes(range(1, 61)), "bulk")          # 27 + 27 + 6 bytes
        t = send_one(a, 100.0, b)                      # fragment 1 lands
        t = send_one(b, t, a)                          # ... and is acked
        t = send_one(a, t, b if heard else None)       # fragment 2: ack lost
        t, _ = drain_dead(a, t)                        # link dead: give up
        held = len(b.rx_assembly[0])
        a.submit(b"fresh", "bulk")
        t = send_one(a, t, b)
        check(f"seq jump ({'+2' if heard else '+3'}): receiver held {held} B "
              f"of the dropped message, then got {b.delivered}",
              a.stats.dropped == 1 and held == (54 if heard else 27)
              and b.delivered == [b"fresh"] and b.stats.rx_discards == 1)

    # an ack goes at most at ACK_RUNG_MAX; data and a low ladder do not move
    got = {}
    for req in (12, 10, 5, 0):
        pa, pb = LoopPHY(), LoopPHY()
        pa.src, pb.src = pb, pa
        a, b = station(5, pa), station(6, pb)
        a.ctl.peer_req, a.ctl.peer_req_time = 12, 100.0
        a.submit(b"data", "bulk")
        t = send_one(a, 100.0, b)
        b.ctl.peer_req, b.ctl.peer_report_db, b.ctl.peer_req_time = req, 20.0, t
        t = send_one(b, t, a)
        got[req] = (a.stats.rung_trace[-1][1], b.stats.rung_trace[-1][1])
    check("ack cap: data at rung 12, acks at request 12/10/5/0 go at "
          + "/".join(str(got[r][1]) for r in (12, 10, 5, 0)),
          all(got[r][0] == 12 for r in got)
          and [got[r][1] for r in (12, 10, 5, 0)]
          == [ACK_RUNG_MAX, ACK_RUNG_MAX, 4, 0])

    print("ALL PASS" if not fails else f"{fails} FAILED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
