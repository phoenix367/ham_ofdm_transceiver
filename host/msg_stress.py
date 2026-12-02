"""Two-board message stress test: both stations queue messages into
transmissions already on the air, and every message must arrive.

Each board gets --count messages. Between one station's messages it waits
a random interval (0..--gap-max s), then submits the next one INSIDE a
transmission:

  peer   inside the PEER's frame -- the message waits for the channel and
         rides on our reply to that frame;
  own    inside OUR OWN ACK -- a reply sent with nothing of ours pending
         (the status frame's `pending` flag), so nothing holds the new
         message back: it is keyed back to back, turnaround/2 after the
         ack ends. This is the exchange the EXTREME receiver lost on the
         radio stand (2026-12-02): the carrier finder took the second
         preamble's comb for a carrier left over from the first frame and
         notched it. (A message queued during a frame that CARRIES one of
         ours waits for the peer's ack instead -- an ordinary turn.)

--target picks one kind or a random mix (default). The host sees a frame
as the board's tx counter rising (status frames, every 0.5 s), and bounds
its length by the rung it went out at (ofdm_phy.station.estimate_air_time
for a 1-byte frame, plus the PTT lead, minus the status latency), so the
submit lands inside it. A due message on a channel with NOTHING in flight
(no message pending or queued on either board, no frame keyed within one
long frame's time) can wait for no frame: it is submitted at once, one
station at a time -- this is how an exchange starts. One that sees no
frame of its kind within --idle-after seconds while traffic IS in flight
is submitted anyway and counted as a fallback.

PASS = every message delivered to the other board byte-identical, in
order, exactly once, and none dropped by the retransmission limit.
Timeouts and retransmissions are reported beside it; --strict also fails
on them. Use --strict for a receiver regression: ARQ hides a lost frame
by retransmitting it, so the 2026-12-02 receiver passes the plain test
(its recordings of seed 2 lose 3 of 15 frames, each recovered by a
retransmission) and fails the strict one.

The boards stay on the radio defaults; --ceiling caps both boards' rung
for the run (default 0, EXTREME, the reported scenario; -1 leaves the
ladder free) and restores the full ladder afterwards. --tap PREFIX also
records what each board hears (PREFIX_A.wav/.json, as audio_tap.py) for a
replay through the host receiver if something is lost.

usage: msg_stress.py [-s A=SERIAL -s B=SERIAL] [--count N] [--seed S]
                     [--target peer|own|both] [--ceiling R] [--tap PREFIX]
"""
import argparse
import json
import os
import queue
import random
import string
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import ofdm_modem as om  # noqa: E402

LADDER_TOP = 12            # station.c: my_max_rung = ladder_n() - 1
STATUS_LAG_S = 0.6         # status every 0.5 s, plus USB and a decode stall


def air_table(lead_s, nbytes=1):
    """Per rung, the time on the air (PTT lead included) of a frame
    carrying nbytes of payload; 1 byte is what an ack occupies."""
    from ofdm_phy.station import estimate_air_time
    return [estimate_air_time(r, nbytes) + lead_s
            for r in range(LADDER_TOP + 1)]


class Station:
    def __init__(self, name, modem, msgs):
        self.name, self.m, self.msgs = name, modem, msgs
        self.peer = None
        self.next = 0              # index of the next message to submit
        self.due = None            # host s when it may be submitted
        self.kind = None           # window kind it waits for
        self.at = None             # scheduled submit time inside a window
        self.ctx = ""              # where that submit lands
        self.win = None            # (kind, owner, opened, closes) latest frame
        self.sub_t = []            # host s of each submit
        self.sub_ctx = []
        self.got = []              # (host s, bytes) delivered here
        self.status = None
        self.base = None
        self.tx_seen = None
        self.keyups = []           # (host s, rung, pending)
        self.track = None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-s", "--serial", action="append", default=[],
                    metavar="NAME=SERIAL",
                    help="the two boards (default: the stand's A and B)")
    ap.add_argument("--count", type=int, default=6,
                    help="messages per station (default 6)")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--target", choices=("peer", "own", "both"),
                    default="both")
    ap.add_argument("--gap-max", type=float, default=30.0,
                    help="random wait between a station's messages, "
                         "0..S seconds (default 30)")
    ap.add_argument("--idle-after", type=float, default=40.0,
                    help="submit on the idle channel after waiting this "
                         "long for a frame (default 40 s)")
    ap.add_argument("--len", type=str, default="3-24",
                    help="message length range in bytes (default 3-24: "
                         "one EXTREME frame each)")
    ap.add_argument("--qos", type=int, default=1,
                    help="0 control, 1 interactive (default), 2 bulk")
    ap.add_argument("--ceiling", type=int, default=0,
                    help="both boards' rung ceiling for the run (default 0 "
                         "= EXTREME; -1 = leave the ladder free)")
    ap.add_argument("--lead", type=float, default=0.4,
                    help="the boards' PTT lead in s (default 0.4, the "
                         "radio boot value)")
    ap.add_argument("--max", type=float, default=1500.0,
                    help="give up after this many seconds (default 1500)")
    ap.add_argument("--tap", metavar="PREFIX",
                    help="record both boards' receive audio")
    ap.add_argument("--json", metavar="PATH", help="write the run's record")
    ap.add_argument("--strict", action="store_true",
                    help="also fail on any timeout or retransmission "
                         "(every message on its first transmission)")
    args = ap.parse_args()

    seed = args.seed if args.seed is not None else int(time.time()) % 100000
    rng = random.Random(seed)
    lo, hi = (int(x) for x in args.len.split("-"))
    serials = args.serial or ["A=320047000851333438363436",
                              "B=240041000551333438363436"]
    if len(serials) != 2:
        ap.error("need exactly two boards")
    air = air_table(args.lead)
    # A frame that carries a message shows as `pending` on its sender
    # until the ack arrives; what the host cannot see is a pure ack still
    # on the air or being decoded. Nothing follows one, so after an ack's
    # length plus a decode stall the channel has nothing in flight.
    air_long = [a + 3.0 for a in air]

    stations = []
    for spec in serials:
        name, _, serial = spec.partition("=")
        m = om.OfdmModem(serial=serial)
        info = m.info()
        if not info:
            raise SystemExit(f"{name}: no answer to INFO")
        msgs = []
        for i in range(args.count):
            n = rng.randint(lo, hi)
            head = f"{name}{i:02d}:".encode()
            body = "".join(rng.choice(string.ascii_letters + string.digits)
                           for _ in range(max(0, n - len(head))))
            msgs.append((head + body.encode())[:max(n, len(head))])
        stations.append(Station(name, m, msgs))
    A, B = stations
    A.peer, B.peer = B, A

    if args.tap:
        from audio_tap import Track, CAP_AUDIO_TAP
        for st in stations:
            info = st.m.info()
            if not info["caps"] & CAP_AUDIO_TAP:
                raise SystemExit(f"{st.name}: firmware has no audio tap")
            st.track = Track(st.name, st.m, info)
            st.m.config("audio_tap", 1)
    if args.ceiling >= 0:
        for st in stations:
            st.m.config("rung_ceiling", args.ceiling)

    t0 = time.time()
    evq = queue.Queue()
    stop = threading.Event()
    log = []

    def say(msg):
        line = f"{time.time() - t0:8.2f}  {msg}"
        print(line, flush=True)
        log.append(line)

    def reader(st):
        while not stop.is_set():
            for kind, p in st.m.events(timeout=1.0, poke=False):
                evq.put((st, kind, p, time.time()))

    ths = [threading.Thread(target=reader, args=(st,), daemon=True)
           for st in stations]
    for th in ths:
        th.start()

    say(f"seed {seed}, {args.count} messages per station, target "
        f"{args.target}, ceiling {args.ceiling}, gaps 0..{args.gap_max:.0f} s")
    for st in stations:
        st.due = t0 + 3.0 + (0.0 if st is A else rng.uniform(0, args.gap_max))
        st.kind = rng.choice(("peer", "own")) if args.target == "both" \
            else args.target

    def keyup(st, now, rung, pending):
        """st's tx counter rose: a frame of st's is on the air. Its end
        is bounded below by the shortest frame at its rung, less what the
        host may have missed of it before the status showed the key-up."""
        st.keyups.append((now - t0, rung, pending))
        closes = now + max(0.0, air[max(0, min(rung, LADDER_TOP))]
                           - STATUS_LAG_S)
        for who, kind in ((st, "own"), (st.peer, "peer")):
            if kind == "own" and pending:
                continue     # it carries a message of ours: not an ack
            who.win = (kind, st.name, now, closes)
            if who.next < len(who.msgs) and who.at is None \
                    and who.kind == kind and who.due < closes:
                who.at = rng.uniform(max(now, who.due), closes)
                who.ctx = (f"inside {st.name}'s "
                           f"{'ack' if kind == 'own' else 'frame'} (rung {rung}) "
                           f"+{who.at - now + STATUS_LAG_S / 2:.1f} s")

    def submit(st, now):
        i = st.next
        st.m.submit(st.msgs[i], qos=args.qos)
        st.sub_t.append(now)
        st.sub_ctx.append(st.ctx)
        say(f"{st.name} submits #{i} {st.msgs[i]!r} -- {st.ctx}")
        st.next += 1
        st.at = None
        if st.next < len(st.msgs):
            st.due = now + rng.uniform(0, args.gap_max)
            st.kind = rng.choice(("peer", "own")) \
                if args.target == "both" else args.target
            w = st.win
            if w and w[0] == st.kind and st.due < w[3]:
                st.at = rng.uniform(st.due, w[3])    # same frame again
                st.ctx = f"inside {w[1]}'s frame, again"

    def done_sending():
        return all(st.next >= len(st.msgs) for st in stations)

    def done_receiving():
        return all(len(st.got) >= len(st.peer.msgs) for st in stations)

    last_idle = [0.0]   # status frames lag a submit by up to 0.5 s

    def in_flight(now):
        """Can a frame still come without a new submit?"""
        for st in stations:
            p = st.status
            if p and (p["pending"] or any(p["queues"])):
                return True
            if st.keyups:
                t, r, _ = st.keyups[-1]
                if now - t0 - t < air_long[max(0, min(r, LADDER_TOP))]:
                    return True
        return False

    end_at = t0 + args.max
    drained_at = None
    next_ping = 0.0
    try:
        while time.time() < end_at:
            try:
                item = evq.get(timeout=0.05)
            except queue.Empty:
                item = None
            while item is not None:
                st, kind, p, ht = item
                if kind == "audio" and st.track is not None:
                    st.track.add(p, ht)
                elif kind == "status" and p:
                    if st.base is None:
                        st.base = dict(p)
                        st.tx_seen = p["tx"]
                    elif p["tx"] > st.tx_seen:
                        st.tx_seen = p["tx"]
                        keyup(st, ht, p["rung"], p["pending"])
                    old = st.status
                    st.status = p
                    if old and (p["timeouts"], p["retransmissions"],
                                p["dropped"]) != (old["timeouts"],
                                                  old["retransmissions"],
                                                  old["dropped"]):
                        say(f"{st.name} timeouts {p['timeouts']} "
                            f"retransmissions {p['retransmissions']} "
                            f"dropped {p['dropped']} (rung {p['rung']})")
                elif kind == "message":
                    data = bytes(p["data"])
                    st.got.append((ht, data))
                    k = len(st.got) - 1
                    src = st.peer
                    lat = (ht - src.sub_t[k]) if k < len(src.sub_t) else None
                    say(f"{st.name} delivered {data!r}"
                        + (f" ({lat:.1f} s after submit)" if lat else ""))
                elif kind == "log":
                    say(f"{st.name} log: {p}")
                try:
                    item = evq.get_nowait()
                except queue.Empty:
                    item = None
            now = time.time()
            if now >= next_ping:
                for st in stations:
                    st.m.t.write(om.encode(om.CMD_PING, b"\0\0\0\0"))
                next_ping = now + 1.0
            for st in stations:
                if st.next >= len(st.msgs):
                    continue
                if st.at is not None and now >= st.at:
                    submit(st, now)
                elif st.at is None and now >= st.due \
                        and now - last_idle[0] > 3.0 and not in_flight(now):
                    st.ctx = "idle channel (nothing in flight)"
                    last_idle[0] = now
                    submit(st, now)
                elif st.at is None and now >= st.due + args.idle_after:
                    st.ctx = (f"fallback: no {st.kind} frame in "
                              f"{args.idle_after:.0f} s")
                    submit(st, now)
            if done_sending() and done_receiving():
                quiet = all(st.status and not st.status["pending"]
                            and not any(st.status["queues"])
                            for st in stations)
                if quiet:
                    break
                if drained_at is None:
                    drained_at = now
                elif now - drained_at > 90:
                    say("delivered, but a board still reports traffic")
                    break
    finally:
        stop.set()
        for th in ths:
            th.join(timeout=3.0)
        for st in stations:
            try:
                if args.ceiling >= 0:
                    st.m.config("rung_ceiling", LADDER_TOP)
                if st.track is not None:
                    st.m.config("audio_tap", 0)
            except Exception:
                pass
        while not evq.empty():
            st, kind, p, ht = evq.get_nowait()
            if kind == "audio" and st.track is not None:
                st.track.add(p, ht)
        for st in stations:
            st.m.close()

    # ---- verdict ----
    ok = True
    rec = {"seed": seed, "count": args.count, "target": args.target,
           "ceiling": args.ceiling, "elapsed_s": round(time.time() - t0, 1),
           "stations": {}}
    print()
    for st in stations:
        src, want = st.peer, st.peer.msgs
        got = [d for _, d in st.got]
        missing = [i for i, m in enumerate(want) if m not in got]
        dup = len(got) - len(set(got))
        alien = [d for d in got if d not in want]
        order = [d for d in got if d in want] == \
            [m for m in want if m in got]
        lat = [st.got[got.index(m)][0] - src.sub_t[i]
               for i, m in enumerate(want)
               if m in got and i < len(src.sub_t)]
        b, e = st.base or {}, st.status or {}
        dlt = {k: e.get(k, 0) - b.get(k, 0)
               for k in ("tx", "rx", "timeouts", "retransmissions",
                         "dropped")}
        good = not missing and not dup and not alien and order \
            and dlt["dropped"] == 0 and src.next == len(want)
        ok &= good
        lat_s = (f"latency median {sorted(lat)[len(lat) // 2]:.1f} s, "
                 f"max {max(lat):.1f} s") if lat else "no latency"
        print(f"{src.name}->{st.name}: {len(want) - len(missing)}/{len(want)} "
              f"delivered, {'in order' if order else 'OUT OF ORDER'}, "
              f"{dup} duplicate(s), {len(alien)} unexpected; {lat_s}")
        if missing:
            print(f"   missing: {[want[i] for i in missing]}")
        kinds = {}
        for c in src.sub_ctx:
            k = "idle" if c.startswith("idle") else \
                "fallback" if c.startswith("fallback") else \
                "peer" if src.peer.name + "'s" in c else "own"
            kinds[k] = kinds.get(k, 0) + 1
        print(f"   {src.name}'s submits: {kinds.get('peer', 0)} inside "
              f"{st.name}'s frames, {kinds.get('own', 0)} inside its own "
              f"acks, {kinds.get('idle', 0)} on an idle channel, "
              f"{kinds.get('fallback', 0)} fallback")
        print(f"   {st.name}: tx {dlt['tx']} frames, timeouts "
              f"{dlt['timeouts']}, retransmissions {dlt['retransmissions']},"
              f" dropped {dlt['dropped']}")
        rec["stations"][src.name + "->" + st.name] = {
            "sent": [m.decode() for m in want],
            "submit_s": [round(t - t0, 2) for t in src.sub_t],
            "where": src.sub_ctx, "missing": len(missing),
            "duplicates": dup, "in_order": order,
            "latency_s": [round(x, 1) for x in lat]}
        # an own key-up within one ack (+ the status latency, + slack)
        # of an ACK key-up = keyed back to back after that ack
        b2b = sum(1 for (t1, r1, p1), (t2, _, _) in zip(st.keyups,
                                                         st.keyups[1:])
                  if not p1 and t2 - t1 < air[max(0, min(r1, LADDER_TOP))]
                  + STATUS_LAG_S + 1.5)
        print(f"   {st.name}: {b2b} frame(s) keyed back to back after its "
              f"own ack")
        rec["stations"][st.name] = dlt | {
            "back_to_back": b2b,
            "keyups": [(round(t, 2), r, bool(p)) for t, r, p in st.keyups]}
    retx = sum(rec["stations"][s.name]["retransmissions"] for s in stations)
    tos = sum(rec["stations"][s.name]["timeouts"] for s in stations)
    delivered = ok
    if args.strict and (retx or tos):
        ok = False
    rec["pass"] = ok
    rec["strict"] = args.strict
    if args.json:
        with open(args.json, "w") as f:
            json.dump(rec | {"log": log}, f, indent=1)
    if args.tap:
        import wave
        for st in stations:
            x, gaps, n = st.track.timeline()
            with wave.open(f"{args.tap}_{st.name}.wav", "wb") as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(12000 // n)
                w.writeframes(x.astype("<i2").tobytes())
            with open(f"{args.tap}_{st.name}.json", "w") as f:
                json.dump({"board": st.name,
                           "first_frame_host_s": st.track.first_host_t,
                           "lost_samples": st.track.lost,
                           "gaps_s": [[round(a, 4), round(b, 4)]
                                      for a, b in gaps]}, f, indent=1)
        print(f"recordings: {args.tap}_A.wav, {args.tap}_B.wav")
    print(f"\n{'STRESS PASS' if ok else 'STRESS FAIL'}: every message "
          f"{'delivered' if delivered else 'NOT delivered'} (timeouts {tos},"
          f" retransmissions {retx}"
          f"{', all first try' if not (retx or tos) else ''}"
          f"{', --strict' if args.strict else ''}), seed {seed}, "
          f"{rec['elapsed_s']:.0f} s")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
