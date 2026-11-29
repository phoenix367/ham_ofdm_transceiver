#!/usr/bin/env python3
"""Hidden-terminal scenario on the virtual channel (docs/mesh-design.md
section 11, phase 1): three stations, s1 and s3 both sending to s2.

  full  -- everyone hears everyone: s3's carrier sense hears s1's frames
           and defers, as the link layer expects.
  chain -- s1 - s2 - s3: s1 and s3 cannot hear each other, so their
           frames overlap at s2 and are lost. Carrier sense cannot help;
           hop-by-hop ARQ has to recover.

Each trial runs the full C stack (three ofdm_console processes over
driver.py), primes both links with a small bulk item so the ladder has
climbed, then queues the same traffic at s1 and, --stagger protocol
seconds later, at s3, and reports what it cost:

  - delivery, and the protocol time to deliver everything;
  - each sender's timeouts, retransmissions and drops;
  - FAILED RECEPTIONS at s2 (receiver events that did not decode: a
    preamble found, then the header or data lost) -- the direct
    signature of two transmissions overlapping at s2.

The stagger matters. Started together, the two senders collide in BOTH
topologies (carrier sense cannot see a carrier that starts in the same
instant), and that masks the difference; staggered, s3 can defer to s1
only if it hears it.

Traffic: --bulk N (default 3000 bytes) queues --count bulk items of N
bytes per sender -- streamed burst windows of ~20-25 s at rung 12, long
enough for the other sender, deaf to it, to key in the middle.
--bulk 0 sends short interactive messages instead (~0.8 s frames, which
rarely overlap: measured, the two topologies then look the same).

    ../venv/bin/python hidden_terminal.py                 # both, 2 trials
    ../venv/bin/python hidden_terminal.py --topology chain --trials 1

Needs `make` in demoapp (build/ofdm_console). Keep --time-scale at or
below ~4: three stations decoding at once outrun an 8-core host sooner
than two do, and a station whose clock falls behind times out for
reasons that have nothing to do with the channel (test-demoapp skill,
"the time-scale trap").
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CON = os.path.join(HERE, "build", "ofdm_console")
PY = sys.executable

STATS = re.compile(r"--- (S\d) stats: tx (\d+), rx (\d+), retransmissions "
                   r"(\d+), timeouts (\d+), dropped (\d+), rx events (\d+) "
                   r"\((\d+) decoded\)")
FIELDS = ("tx", "rx", "retx", "timeouts", "dropped", "events", "decoded")
MSG = re.compile(r"<< message from (\d+) \((\d+) bytes\)")


class Console:
    def __init__(self, ddir, idx, logdir):
        self.name = f"S{idx}"
        self.log_path = os.path.join(logdir, f"s{idx}.log")
        self.log = open(self.log_path, "w")
        self.p = subprocess.Popen(
            [CON, os.path.join(ddir, f"s{idx}.sock"), self.name,
             "--id", str(idx)],
            stdin=subprocess.PIPE, stdout=self.log, stderr=subprocess.STDOUT,
            cwd=logdir, text=True)

    def cmd(self, line):
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()

    def text(self):
        with open(self.log_path, errors="replace") as f:
            return f.read()

    def stats(self):
        self.cmd("stats")
        time.sleep(1.0)
        m = STATS.findall(self.text())
        return dict(zip(FIELDS, (int(v) for v in m[-1][1:]))) if m else None

    def quit(self):
        try:
            self.cmd("quit")
            self.p.wait(timeout=5)
        except Exception:                                   # noqa: BLE001
            self.p.kill()
        self.log.close()


def wait_for(pred, timeout_s, poll=0.25):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        if pred():
            return True
        time.sleep(poll)
    return False


def run_trial(topology, args, logdir):
    ddir = tempfile.mkdtemp(prefix=f"ht_{topology}_")
    scale = args.time_scale
    drv = subprocess.Popen(
        [PY, os.path.join(HERE, "driver.py"), "--dir", ddir, "--stations",
         "3", "--time-scale", str(scale), "--topology", topology],
        stdout=open(os.path.join(logdir, "driver.log"), "w"),
        stderr=subprocess.STDOUT)
    cons = []
    try:
        if not wait_for(lambda: os.path.exists(os.path.join(ddir, "s3.sock")),
                        10):
            raise RuntimeError("driver did not come up")
        cons = [Console(ddir, i, logdir) for i in (1, 2, 3)]
        s1, s2, s3 = cons
        time.sleep(1.0)
        for c in (s1, s3):
            c.cmd("to 2")

        def n_from(src):
            return sum(1 for m in MSG.findall(s2.text()) if m[0] == str(src))
        # 1. prime both links (the EXTREME bootstrap -> the working rung)
        for c, src in ((s1, 1), (s3, 3)):
            c.cmd("bulk 8")
            if not wait_for(lambda: n_from(src) >= 1, 400 / scale):
                raise RuntimeError(f"priming s{src} -> s2 timed out")
        time.sleep(20.0 / scale)          # the last acks settle
        base = {c.name: c.stats() for c in cons}
        primed = {1: n_from(1), 3: n_from(3)}
        # 2. contention: the same traffic at s1 and, staggered, at s3
        t0 = time.monotonic()
        for c, tag in ((s1, "A"), (s3, "C")):
            for k in range(args.count):
                c.cmd(f"bulk {args.bulk}" if args.bulk else f"send {tag}-{k}")
            if c is s1:
                time.sleep(args.stagger / scale)
        want = 2 * args.count

        def got():
            return (n_from(1) - primed[1]) + (n_from(3) - primed[3])
        done = wait_for(lambda: got() >= want, args.budget_s / scale)
        t_done = (time.monotonic() - t0) * scale
        time.sleep(15.0 / scale)          # counters include the last acks
        res = {"delivered": got(), "wanted": want, "complete": done,
               "time_s": t_done if done else None}
        for c in cons:
            cur = c.stats()
            if cur and base[c.name]:
                res[c.name] = {k: cur[k] - base[c.name][k] for k in FIELDS}
        return res
    finally:
        for c in cons:
            c.quit()
        drv.kill()
        drv.wait()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--topology", choices=("full", "chain", "both"),
                    default="both")
    ap.add_argument("--bulk", type=int, default=3000,
                    help="bytes per bulk item; 0 = short interactive "
                         "messages instead")
    ap.add_argument("--count", type=int, default=2,
                    help="items each of s1 and s3 send to s2")
    ap.add_argument("--stagger", type=float, default=3.0,
                    help="protocol seconds between s1's and s3's start")
    ap.add_argument("--trials", type=int, default=2)
    ap.add_argument("--time-scale", type=float, default=4.0)
    ap.add_argument("--budget-s", type=float, default=900.0,
                    help="protocol seconds allowed for the contention phase")
    ap.add_argument("--logs", default=None,
                    help="keep the console logs here (default: temp dirs)")
    args = ap.parse_args()
    if not os.path.exists(CON):
        sys.exit(f"{CON} missing: run make in demoapp")
    arms = ("full", "chain") if args.topology == "both" else (args.topology,)
    tot = {}
    for arm in arms:
        acc = tot.setdefault(arm, {"delivered": 0, "wanted": 0, "times": [],
                                   "S1": {}, "S2": {}, "S3": {}})
        for t in range(args.trials):
            logdir = os.path.join(args.logs, f"{arm}_{t + 1}") if args.logs \
                else tempfile.mkdtemp(prefix=f"ht_logs_{arm}_")
            os.makedirs(logdir, exist_ok=True)
            r = run_trial(arm, args, logdir)
            acc["delivered"] += r["delivered"]
            acc["wanted"] += r["wanted"]
            acc["times"].append(r["time_s"])
            for n in ("S1", "S2", "S3"):
                for k, v in r.get(n, {}).items():
                    acc[n][k] = acc[n].get(k, 0) + v
            tm = f"{r['time_s']:.0f} s" if r["time_s"] else "INCOMPLETE"
            s2 = r.get("S2", {})
            print(f"{arm:5s} trial {t + 1}: delivered {r['delivered']}/"
                  f"{r['wanted']} in {tm}; timeouts s1 "
                  f"{r.get('S1', {}).get('timeouts', '?')} s3 "
                  f"{r.get('S3', {}).get('timeouts', '?')}; failed "
                  f"receptions at s2 {s2.get('events', 0) - s2.get('decoded', 0)}"
                  f"   (logs {logdir})", flush=True)
    print("\ntotals over", args.trials, "trial(s) per topology "
          "(contention phase only; protocol time):")
    print("  topology  delivered  time per trial         sender timeouts  "
          "sender retx  failed rx at s2")
    for arm, a in tot.items():
        times = " ".join(f"{t:.0f}" if t else "-" for t in a["times"])
        to = a["S1"].get("timeouts", 0) + a["S3"].get("timeouts", 0)
        rt = a["S1"].get("retx", 0) + a["S3"].get("retx", 0)
        fr = a["S2"].get("events", 0) - a["S2"].get("decoded", 0)
        print(f"  {arm:8s}  {a['delivered']:3d}/{a['wanted']:<3d}    "
              f"{times + ' s':22s} {to:15d}  {rt:11d}  {fr:15d}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
