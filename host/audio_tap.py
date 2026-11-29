"""Record what the boards hear, over USB (the receive audio tap).

Each board streams the DC-blocked samples its converter captured -- what
its capture FIFO holds and its receivers decode -- as EVT_AUDIO frames
(`config audio_tap N`, cport/src/audtap.h). This program lays them on
the board's own 12 kHz tick timeline and writes one WAV per board, with
SILENCE where the board was not listening: its own transmissions, FIFO
overruns, samples the tap lost. A JSON sidecar lists those gaps and the
board events seen during the recording (status changes, deliveries, log
lines, callsign beacons heard), stamped with host time and the board
tick nearest to them.

  # both boards of the stand for 60 s
  python host/audio_tap.py -s A=320047000851333438363436 \\
      -s B=240041000551333438363436 -t 60 -o results/radio_captures/run1
  # ... with traffic: three 54-byte messages from B, one every 6 s
  python host/audio_tap.py -s A=... -s B=... -t 30 --send B --count 3

One USB session per board: this program holds both while it records, so
traffic it should capture has to be sent through it (--send), not from a
second console. Needs firmware that declares UP_CAP_AUDIO_TAP in INFO.
"""
import argparse
import json
import os
import queue
import sys
import threading
import time
import wave

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ofdm_modem as om   # noqa: E402

CAP_AUDIO_TAP = 1 << 3
FS = 12000


class Track:
    """One board's recording: frames in arrival order, unwrapped ticks."""

    def __init__(self, name, modem, info):
        self.name, self.m, self.info = name, modem, info
        self.frames = []          # (tick, decim, samples int16 array)
        self.lost = 0
        self.prev = None          # last raw u32 tick
        self.wrap = 0
        self.events = []
        self.first_host_t = None
        self.last_status = None

    def add(self, a, host_t):
        tick = a["tick"]
        if self.prev is not None and tick < self.prev and \
                self.prev - tick > 1 << 31:
            self.wrap += 1 << 32
        self.prev = tick
        if self.first_host_t is None:
            self.first_host_t = host_t
        self.lost += a["lost"]
        self.frames.append((tick + self.wrap, a["decim"],
                            np.frombuffer(a["samples"], dtype="<i2")))

    def last_tick(self):
        return self.frames[-1][0] if self.frames else None

    def note(self, host_t, kind, what):
        self.events.append({"host_s": round(host_t, 3),
                            "tick": self.last_tick(), kind: what})

    def timeline(self):
        """samples on the tick timeline (zeros in the gaps), the gaps"""
        if not self.frames:
            return np.zeros(0, np.int16), [], 1
        n = self.frames[0][1]
        t0 = self.frames[0][0]
        end = self.frames[-1][0] + len(self.frames[-1][2]) * n
        out = np.zeros((end - t0) // n, np.int16)
        gaps, expect = [], t0
        for tick, d, s in self.frames:
            if d != n:
                raise RuntimeError(f"{self.name}: decimation changed "
                                   "mid-recording")
            if tick > expect:
                gaps.append([(expect - t0) / FS, (tick - expect) / FS])
            i = (tick - t0) // n
            out[i:i + len(s)] = s
            expect = tick + len(s) * n
        return out, gaps, n


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-s", "--serial", action="append", default=[],
                    metavar="NAME=SERIAL",
                    help="a board to record (repeatable); NAME labels its "
                         "files. Default: the one modem on the bus")
    ap.add_argument("-t", "--seconds", type=float, default=30.0)
    ap.add_argument("-o", "--out", default="tap",
                    help="output prefix: PREFIX_NAME.wav / .json")
    ap.add_argument("-n", "--decim", type=int, default=1,
                    help="decimation 1..48 (a boxcar mean; analysis wants "
                         "1, the default)")
    ap.add_argument("--send", metavar="NAME",
                    help="submit messages from this board while recording")
    ap.add_argument("--count", type=int, default=1)
    ap.add_argument("--len", type=int, default=54)
    ap.add_argument("--payload", metavar="FILE",
                    help="submit FILE's raw bytes as each message instead of "
                         "a text pattern (e.g. a console's file envelope, to "
                         "replay an exact transfer)")
    ap.add_argument("--gap", type=float, default=6.0,
                    help="seconds between submitted messages")
    ap.add_argument("--at", action="append", default=[],
                    metavar="NAME:SECONDS:KEY=VALUE",
                    help="send `config KEY VALUE` to board NAME that many "
                         "seconds into the recording (repeatable), e.g. "
                         "A:2:chirp=8000 to key a test sweep")
    args = ap.parse_args()
    if not 1 <= args.decim <= 48:
        ap.error("--decim must be 1..48")

    boards = []
    for s in args.serial or [""]:
        name, _, serial = s.rpartition("=") if "=" in s else ("", "", s)
        boards.append((name or serial[-6:] or "board", serial or None))
    if args.send and args.send not in [b[0] for b in boards]:
        ap.error(f"--send {args.send}: no board by that name")
    timed = []
    for spec in args.at:
        try:
            name, sec, kv = spec.split(":", 2)
            key, val = kv.split("=", 1)
            timed.append((float(sec), name, key, int(val)))
        except ValueError:
            ap.error(f"--at {spec}: want NAME:SECONDS:KEY=VALUE")
        if name not in [b[0] for b in boards]:
            ap.error(f"--at {spec}: no board named {name}")
        if key not in om.CFG:
            ap.error(f"--at {spec}: unknown config key {key}")
    timed.sort()

    tracks = []
    try:
        for name, serial in boards:
            m = om.OfdmModem(serial=serial)
            info = m.info()
            if not info:
                raise RuntimeError(f"{name}: no answer to INFO")
            if not info["caps"] & CAP_AUDIO_TAP:
                raise RuntimeError(
                    f"{name}: firmware {info['fw']} has no audio tap "
                    "(INFO caps lack UP_CAP_AUDIO_TAP); flash a newer "
                    "image (make -C cport radiofw)")
            tracks.append(Track(name, m, info))
        for tr in tracks:
            tr.m.config("audio_tap", args.decim)
        t_start = time.time()
        t_end = t_start + args.seconds
        sent, next_send, next_ping = 0, t_start + 1.0, 0.0
        print(f"recording {len(tracks)} board(s) for {args.seconds:.0f} s "
              f"at {FS // args.decim} Hz ...", flush=True)
        # One reader THREAD per board, each with a long timeout. A bulk
        # read that times out mid-transfer discards what it had received
        # (pyusb raises, the bytes are gone): with one loop polling both
        # boards at 5 ms, 45 of 391 frames vanished in 6 s; at 50 ms one
        # in ~1300 still did, a 4096-byte read outlasting its timeout.
        # A thread can block for a second without starving the other
        # board, and a 25 kB/s stream completes a read in ~0.16 s.
        evq = queue.Queue()
        stop = threading.Event()

        def reader(tr):
            while not stop.is_set():
                for kind, p in tr.m.events(timeout=1.0, poke=False):
                    evq.put((tr, kind, p, time.time() - t_start))

        threads = [threading.Thread(target=reader, args=(tr,), daemon=True)
                   for tr in tracks]
        for th in threads:
            th.start()
        while time.time() < t_end:
            now = time.time()
            try:
                item = evq.get(timeout=0.05)
            except queue.Empty:
                item = None
            while item is not None:
                tr, kind, p, ht = item
                if kind == "audio":
                    tr.add(p, ht)
                elif kind == "status" and p:
                    key = (p["tx"], p["rx"], p["timeouts"], p["rung"])
                    if key != tr.last_status:
                        tr.note(ht, "status",
                                {k: p[k] for k in ("tx", "rx", "timeouts",
                                                   "rung", "snr_db")})
                        tr.last_status = key
                elif kind == "message":
                    tr.note(ht, "delivered", len(p["data"]))
                elif kind == "log":
                    tr.note(ht, "log", p)
                elif kind == "beacon":     # a callsign beacon was heard
                    tr.note(ht, "beacon", p)
                try:
                    item = evq.get_nowait()
                except queue.Empty:
                    item = None
            if now >= next_ping:              # keep "host attached" lit
                for tr in tracks:
                    tr.m.t.write(om.encode(om.CMD_PING, b"\0\0\0\0"))
                next_ping = now + 1.0
            while timed and now - t_start >= timed[0][0]:
                _, name, key, val = timed.pop(0)
                tr = next(t for t in tracks if t.name == name)
                tr.m.config(key, val)
                tr.note(now - t_start, "config", f"{key}={val}")
            if args.send and sent < args.count and now >= next_send:
                tr = next(t for t in tracks if t.name == args.send)
                if args.payload:
                    with open(args.payload, "rb") as fh:
                        msg = fh.read()
                else:
                    text = (f"{args.send} #{sent + 1} " +
                            "the quick brown fox jumps over the lazy dog " * 80)
                    msg = text[:args.len].encode()
                tr.m.submit(msg, qos=2)
                tr.note(now - t_start, "submitted", len(msg))
                sent += 1
                next_send = now + args.gap
    finally:
        for tr in tracks:
            try:
                tr.m.config("audio_tap", 0)
            except Exception:
                pass
        if "stop" in locals():
            stop.set()
            for th in threads:
                th.join(timeout=3.0)
            while not evq.empty():                 # what was in flight
                tr, kind, p, ht = evq.get_nowait()
                if kind == "audio":
                    tr.add(p, ht)
        for tr in tracks:
            tr.m.close()

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    for tr in tracks:
        x, gaps, n = tr.timeline()
        path = f"{args.out}_{tr.name}.wav"
        with wave.open(path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(FS // n)
            w.writeframes(x.astype("<i2").tobytes())
        side = {
            "board": tr.name, "serial": tr.info["serial"],
            "fw": tr.info["fw"], "sample_rate": FS // n, "decim": n,
            "samples": int(len(x)), "seconds": round(len(x) * n / FS, 3),
            "first_tick": tr.frames[0][0] if tr.frames else None,
            "first_frame_host_s": tr.first_host_t,
            "frames": len(tr.frames), "lost_samples": tr.lost,
            "note": "DC-blocked int16 as captured by the board's ADC "
                    "(capture FIFO). Silence = the board was not "
                    "listening (own transmission, FIFO overrun) or the "
                    "tap lost samples (lost_samples).",
            "gaps_s": [[round(a, 4), round(b, 4)] for a, b in gaps],
            "events": tr.events,
        }
        with open(f"{args.out}_{tr.name}.json", "w") as f:
            json.dump(side, f, indent=1)
        held = sum(len(s) for _, _, s in tr.frames)
        print(f"{path}: {len(x) * n / FS:.1f} s, {len(tr.frames)} frames, "
              f"{held * n / FS:.1f} s heard, {len(gaps)} gaps, "
              f"{tr.lost} samples lost by the tap")
    return 0


if __name__ == "__main__":
    sys.exit(main())
