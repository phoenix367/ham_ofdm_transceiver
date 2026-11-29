#!/usr/bin/env python3
"""Two channels vs one, on the full C stack (docs/mesh-design.md section 9).

Four ofdm_console stations over driver.py, all in range of each other:
two pairs, s1 -> s2 and s3 -> s4, each queuing the same bulk items.

  one   -- both pairs share channel 0: carrier sense makes them take turns
  two   -- s3 and s4 sit on channel 1 (chanctl channel.s3=1 channel.s4=1):
           two independent links

Each arm primes both links (a small bulk item each, so the ladder has
climbed), then queues --items items of --bulk bytes at s1 and s3 at once
and reports the aggregate delivered throughput, beside the network
model's prediction for the identical setup (mesh/netsim.py). This is the
model's full-stack check for STATIC assignment; the C console cannot
retune itself, so the dynamic strategy stays model-only until a mesh
daemon drives retunes.

    ../venv/bin/python multichannel.py               # both arms, ~6 min
    ../venv/bin/python multichannel.py --arms two --items 3

Keep --time-scale at or below ~4 (four stations decoding at once).
"""
import argparse
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
from hidden_terminal import CON, MSG, PY, Console, wait_for   # noqa: E402


def chanctl(ddir, *kv):
    out = subprocess.run([PY, os.path.join(HERE, "chanctl.py"),
                          f"--dir={ddir}", *kv], capture_output=True,
                         text=True)
    if out.returncode != 0:
        raise RuntimeError(f"chanctl {kv}: {out.stdout}{out.stderr}")


def run_arm(arm, args, logdir):
    ddir = tempfile.mkdtemp(prefix=f"mc_{arm}_")
    scale = args.time_scale
    drv = subprocess.Popen(
        [PY, os.path.join(HERE, "driver.py"), "--dir", ddir, "--stations",
         "4", "--time-scale", str(scale)],
        stdout=open(os.path.join(logdir, "driver.log"), "w"),
        stderr=subprocess.STDOUT)
    cons = []
    try:
        if not wait_for(lambda: os.path.exists(os.path.join(ddir, "s4.sock")),
                        10):
            raise RuntimeError("driver did not come up")
        if arm == "two":
            chanctl(ddir, "channel.s3=1", "channel.s4=1")
        cons = [Console(ddir, i, logdir) for i in (1, 2, 3, 4)]
        s1, s2, s3, s4 = cons
        time.sleep(1.0)
        s1.cmd("to 2")
        s3.cmd("to 4")

        def n_at(rx):
            return len(MSG.findall(rx.text()))
        for tx, rx in ((s1, s2), (s3, s4)):        # prime, one at a time
            tx.cmd("bulk 8")
            if not wait_for(lambda: n_at(rx) >= 1, 400 / scale):
                raise RuntimeError(f"priming {tx.name} timed out")
        time.sleep(20.0 / scale)
        base = {s2.name: n_at(s2), s4.name: n_at(s4)}
        t0 = time.monotonic()
        for k in range(args.items):
            s1.cmd(f"bulk {args.bulk}")
            s3.cmd(f"bulk {args.bulk}")
        want = 2 * args.items

        def got():
            return (n_at(s2) - base[s2.name]) + (n_at(s4) - base[s4.name])
        done = wait_for(lambda: got() >= want, args.budget_s / scale)
        t = (time.monotonic() - t0) * scale
        return {"arm": arm, "delivered": got(), "wanted": want,
                "complete": done, "time_s": t,
                "Bps": got() * args.bulk / t}
    finally:
        for c in cons:
            c.quit()
        drv.kill()
        drv.wait()


def model(arm, args, seeds=20):
    """The network model's figure for the same setup."""
    from mesh import netsim as N
    from mesh.assign import Plan
    from mesh.topology import preset
    topo = preset("full", 4, 20.0)
    park = [[0], [0], [0], [0]] if arm == "one" else [[0], [0], [1], [1]]
    rates = []
    for seed in range(seeds):
        net = N.Network(topo, Plan(arm, 2, "home", park), seed=seed)
        net.add_flow(0, 1, args.bulk, count=args.items)
        net.add_flow(2, 3, args.bulk, count=args.items)
        net.run(20000)
        if net.m["items_done"] == 2 * args.items:
            rates.append(2 * args.items * args.bulk / max(net.m["done_times"]))
    return sum(rates) / len(rates) if rates else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--arms", choices=("one", "two", "both"), default="both")
    ap.add_argument("--items", type=int, default=4,
                    help="bulk items each sender queues")
    ap.add_argument("--bulk", type=int, default=3000)
    ap.add_argument("--time-scale", type=float, default=4.0)
    ap.add_argument("--budget-s", type=float, default=1500.0)
    ap.add_argument("--logs", default=None)
    args = ap.parse_args()
    if not os.path.exists(CON):
        sys.exit(f"{CON} missing: run make in demoapp")
    arms = ("one", "two") if args.arms == "both" else (args.arms,)
    res = {}
    for arm in arms:
        logdir = os.path.join(args.logs, arm) if args.logs else \
            tempfile.mkdtemp(prefix=f"mc_logs_{arm}_")
        os.makedirs(logdir, exist_ok=True)
        r = run_arm(arm, args, logdir)
        m = model(arm, args)
        res[arm] = (r, m)
        tm = f"{r['time_s']:.0f} s" if r["complete"] else "INCOMPLETE"
        print(f"{arm} channel(s): C stack delivered {r['delivered']}/"
              f"{r['wanted']} in {tm} = {r['Bps']:.0f} B/s aggregate; "
              f"model {m:.0f} B/s ({(r['Bps'] - m) / m:+.0%})   "
              f"(logs {logdir})", flush=True)
    if len(res) == 2:
        (r1, m1), (r2, m2) = res["one"], res["two"]
        print(f"\ntwo channels vs one: C stack x{r2['Bps'] / r1['Bps']:.2f}, "
              f"model x{m2 / m1:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
