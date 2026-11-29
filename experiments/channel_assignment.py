#!/usr/bin/env python3
"""Frequency reuse for the mesh: how much throughput do more channels buy,
and which way of assigning them gets it? (docs/mesh-design.md section 9)

The network model (mesh/netsim.py, calibrated on the C stack: one link
114 B/s, the hidden-terminal run within its bands) runs random topologies
of 24 stations at three densities, plus one dense cluster where everyone
hears everyone. Traffic: random disjoint sender -> receiver pairs, each
flat out (so the aggregate measures how many transfers the channels
carry at once). Strategies (mesh/assign.py):

  single     everyone on one channel (today's net)
  cells      cellular reuse: cells coloured with k channels, a transfer on
             the receiver's cell channel
  cells2     the same, with a second radio at gateway stations
  dynamic    a control channel + k-1 data channels, one negotiated per
             transfer

Each topology also gets its BOUND: the sum of every pair's throughput
with that pair alone on the air -- what perfect separation would give.

    ./venv/bin/python experiments/channel_assignment.py            # ~1-2 min
    ./venv/bin/python experiments/channel_assignment.py --quick

Writes results/channel_assignment.json and .png (non-default runs get a
suffix, so a quick run never overwrites the record).
"""
import argparse
import json
import math
import os
import statistics
import sys
import time
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mesh import netsim as N                                   # noqa: E402
from mesh.assign import cells, dynamic, single                 # noqa: E402
from mesh.topology import preset, random_topology              # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DENSITIES = [("sparse", 3.0), ("medium", 6.0), ("dense", 12.0),
             ("cluster", None)]
STRATS = ["cells", "cells2", "dynamic"]
LABEL = {"single": "one channel", "cells": "cells (cellular reuse)",
         "cells2": "cells, 2-radio gateways",
         "dynamic": "dynamic (control + data channels)"}
# reference categorical palette, slots 1-3 in fixed order (validated:
# light surface, CVD worst adjacent dE 12.6; contrast WARN -> every line
# is direct-labelled and has its own marker)
COLOR = {"cells": "#257de0", "cells2": "#f47230", "dynamic": "#00b894"}
MARKER = {"cells": "o", "cells2": "s", "dynamic": "^"}
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"


def topo_for(density, seed, n):
    if density is None:
        return preset("full", n // 2, 20.0)
    return random_topology(n, density, seed=seed)


def plan_for(topo, strat, k):
    if strat == "single" or k == 1:
        return single(topo)
    if strat == "cells":
        return cells(topo, k)
    if strat == "cells2":
        return cells(topo, k, radios=2)
    return dynamic(topo, k)


def job(args):
    kind, dname, density, seed, strat, k, n, seconds = args
    topo = topo_for(density, seed, n)
    pairs = N.random_pairs(topo, seed)
    if kind == "bound":
        tot = 0.0
        for p in pairs:
            net = N.Network(topo, single(topo), seed=seed)
            net.start_pairs([p], 300.0)
            net.run(min(seconds, 2400.0))
            tot += net.results()["throughput_Bps"]
        return (kind, dname, seed, strat, k, {"bound": tot,
                                               "pairs": len(pairs)})
    net = N.Network(topo, plan_for(topo, strat, k), seed=seed)
    net.start_pairs(pairs, 300.0)
    net.run(seconds)
    return (kind, dname, seed, strat, k, net.results())


def ci95(xs):
    if len(xs) < 2:
        return 0.0
    return 1.96 * statistics.stdev(xs) / math.sqrt(len(xs))


def geo(ratios):
    """Geometric mean of paired ratios and its 95 % band (on the log
    scale): an arithmetic mean of ratios is dragged by the one topology
    where the baseline happens to be tiny."""
    lg = [math.log(r) for r in ratios if r > 0]
    m = statistics.mean(lg)
    e = ci95(lg)
    return math.exp(m), math.exp(m - e), math.exp(m + e)


def plot(rec, path):
    """Gain over one channel, PAIRED per topology (each run divided by its
    own topology's one-channel throughput): the strategies share their
    topologies, so the spread between topologies is not the comparison."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ks = rec["config"]["k"]
    names = [d for d, _ in DENSITIES if d in rec["densities"]]
    fig, axes = plt.subplots(1, len(names), figsize=(4.2 * len(names), 4.4),
                             sharey=True)
    if len(names) == 1:
        axes = [axes]
    for ax, dname in zip(axes, names):
        d = rec["densities"][dname]
        bound = d["bound_gain"]["mean"]
        ax.axhline(bound, color=INK2, lw=1.2, ls=":", zorder=1)
        ax.text(ks[-1], bound, f"every pair alone x{bound:.1f}", color=INK2,
                fontsize=8, va="bottom", ha="right")
        ax.axhline(1.0, color=INK2, lw=1.2, ls="--", zorder=1)
        ax.text(ks[-1], 1.0, "one channel", color=INK2, fontsize=8,
                va="top", ha="right")
        for strat in STRATS:
            ys = [1.0] + [d[strat][str(k)]["gain"] for k in ks if k >= 2]
            lo = [1.0] + [d[strat][str(k)]["gain_lo"] for k in ks if k >= 2]
            hi = [1.0] + [d[strat][str(k)]["gain_hi"] for k in ks if k >= 2]
            ax.fill_between(ks, lo, hi, color=COLOR[strat], alpha=0.12, lw=0,
                            zorder=2)
            two = strat == "cells2"     # dashed + hollow: it overlays cells
            ax.plot(ks, ys, color=COLOR[strat], lw=2,
                    ls="--" if two else "-", marker=MARKER[strat], ms=8,
                    markerfacecolor="white" if two else COLOR[strat],
                    markeredgecolor=COLOR[strat] if two else "white",
                    markeredgewidth=2, zorder=3 + two, label=LABEL[strat])
        if dname == names[-2]:            # direct labels where lines part
            for strat, txt in (("dynamic", "dynamic"),
                               ("cells", "cells, 1 or 2 radios")):
                y = d[strat][str(ks[-1])]["gain"]
                ax.text(ks[-1] - 0.15, y + 0.06, txt, color=INK, fontsize=8,
                        ha="right", va="bottom")
        title = {"sparse": "sparse (degree 3)", "medium": "medium (degree 6)",
                 "dense": "dense (degree 12)",
                 "cluster": "one cluster (all hear all)"}[dname]
        ax.set_title(title, color=INK, fontsize=10, loc="left")
        ax.set_xlabel("channels", color=INK2, fontsize=9)
        ax.set_xticks(ks)
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color(GRID)
        ax.tick_params(colors=INK2, labelsize=8)
    axes[0].set_ylabel("aggregate throughput, x one channel", color=INK2,
                       fontsize=9)
    axes[0].set_ylim(0.8, max(rec["densities"][n]["bound_gain"]["mean"]
                              for n in names) * 1.08)
    h, lab = axes[0].get_legend_handles_labels()
    fig.legend(h, lab, loc="lower center", ncol=3, frameon=False, fontsize=9)
    fig.suptitle(f"What more channels buy: {rec['config']['n']} stations, "
                 "random disjoint pairs flat out, gain over one channel "
                 f"paired per topology (geometric mean, 95 % band, "
                 f"{rec['config']['seeds']} topologies)", color=INK,
                 fontsize=10, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0.07, 1, 0.94))
    fig.savefig(path, dpi=130, facecolor="white")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--stations", type=int, default=24)
    ap.add_argument("--seconds", type=float, default=3600.0)
    ap.add_argument("--quick", action="store_true",
                    help="2 densities, 3 seeds, k = 1, 2, 4, 30 min each")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    args = ap.parse_args()
    ks = [1, 2, 3, 4, 7]
    dens = DENSITIES
    if args.quick:
        args.seeds, args.seconds, ks = 3, 1800.0, [1, 2, 4]
        dens = [DENSITIES[1], DENSITIES[3]]
    jobs = []
    for dname, density in dens:
        for seed in range(args.seeds):
            jobs.append(("bound", dname, density, seed, "single", 1,
                         args.stations, args.seconds))
            jobs.append(("run", dname, density, seed, "single", 1,
                         args.stations, args.seconds))
            for strat in STRATS:
                for k in ks:
                    if k >= 2:
                        jobs.append(("run", dname, density, seed, strat, k,
                                     args.stations, args.seconds))
    t0 = time.time()
    with Pool(args.workers) as pool:
        out = pool.map(job, jobs, chunksize=2)
    rec = {"config": {"n": args.stations, "seeds": args.seeds, "k": ks,
                      "seconds": args.seconds, "warmup": 300.0,
                      "traffic": "random disjoint pairs, saturated, 3200 B"
                                 " items", "calibration":
                      "one link 114 B/s; full/chain within the "
                      "hidden-terminal bands (mesh/test_netsim.py)"},
           "densities": {}}
    for dname, _ in dens:
        d = {"bounds": [], "pairs": []}
        for kind, dn, seed, strat, k, r in out:
            if dn != dname:
                continue
            if kind == "bound":
                d["bounds"].append(r["bound"])
                d["pairs"].append(r["pairs"])
                continue
            cell = d.setdefault(strat, {}).setdefault(str(k), {"runs": []})
            cell["runs"].append(r)
        base = {}                  # one-channel throughput per topology
        for kind, dn, seed, strat, k, r in out:
            if dn == dname and kind == "run" and strat == "single":
                base[seed] = r["throughput_Bps"]
        for strat, byk in d.items():
            if strat in ("bounds", "pairs"):
                continue
            for k, cell in byk.items():
                seeds = [sd for kind, dn, sd, st, kk, _ in out
                         if dn == dname and kind == "run" and st == strat
                         and str(kk) == k]
                xs = [r["throughput_Bps"] for r in cell["runs"]]
                gains = [x / base[sd] for x, sd in zip(xs, seeds)
                         if base.get(sd)]
                cell["mean"] = statistics.mean(xs)
                cell["ci95"] = ci95(xs)
                cell["gain"], cell["gain_lo"], cell["gain_hi"] = geo(gains)
                cell["jain"] = statistics.mean(r["jain"] for r in cell["runs"])
                cell["wasted"] = statistics.mean(r["wasted_air_share"]
                                                 for r in cell["runs"])
                cell["control"] = statistics.mean(r["control_air_share"]
                                                  for r in cell["runs"])
        d["bound_mean"] = statistics.mean(d["bounds"])
        bseeds = [sd for kind, dn, sd, *_ in out
                  if dn == dname and kind == "bound"]
        bg = [b / base[sd] for b, sd in zip(d["bounds"], bseeds)
              if base.get(sd)]
        g, lo, hi = geo(bg)
        d["bound_gain"] = {"mean": g, "lo": lo, "hi": hi}
        rec["densities"][dname] = d
    suffix = "" if (args.seeds == 10 and args.stations == 24
                    and args.seconds == 3600.0) else f"_n{args.seeds}"
    if args.quick:
        suffix = "_quick"
    base = os.path.join(ROOT, "results", f"channel_assignment{suffix}")
    with open(base + ".json", "w") as f:
        json.dump(rec, f, indent=1)
    plot(rec, base + ".png")
    # the table
    print(f"{len(jobs)} runs in {time.time() - t0:.0f} s "
          f"({args.seeds} topologies per density, {args.stations} stations)")
    for dname, d in rec["densities"].items():
        one = d["single"]["1"]["mean"]
        print(f"\n{dname}: {statistics.mean(d['pairs']):.1f} pairs, bound "
              f"{d['bound_mean']:.0f} B/s (x{d['bound_gain']['mean']:.2f}), "
              f"one channel {one:.0f} B/s")
        print("  k   " + "  ".join(f"{LABEL[s][:22]:>24s}" for s in STRATS))
        for k in ks:
            if k < 2:
                continue
            row = []
            for s in STRATS:
                c = d[s][str(k)]
                row.append(f"{c['mean']:5.0f} B/s x{c['gain']:4.2f} "
                           f"[{c['gain_lo']:.2f}-{c['gain_hi']:.2f}]".rjust(26))
            print(f"  {k}   " + "  ".join(row))
    print(f"\nwrote {base}.json and .png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
