#!/usr/bin/env python3
"""Calibration and invariants of the network model (mesh/netsim.py).

    ./venv/bin/python mesh/test_netsim.py

Calibration targets are MEASURED on the C stack:
  - one rung-12 link: 114 B/s (two boards, aligned 3.2 kB parts);
  - three stations, s1 and s3 sending 2 x 3000 B to s2, s3 starting 3 s
    later (demoapp/hidden_terminal.py, results/hidden_terminal.md): full
    153 / 159 s, chain 214 / 224 s.
The model reproduces the single link exactly and runs FASTER than the C
stack under contention (median full 132 s, chain 166 s): it understates
hidden-terminal costs, so what it says separate channels buy is, if
anything, conservative. The bands below hold it to that.
"""
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mesh import netsim as N                                  # noqa: E402
from mesh.assign import Plan, cells, dynamic, single, _dsatur  # noqa: E402
from mesh.topology import preset, random_topology             # noqa: E402

FAIL = 0


def check(name, ok):
    global FAIL
    print(f"[{'PASS' if ok else 'FAIL'}] {name}")
    if not ok:
        FAIL += 1


def hidden(name, seeds=40):
    times = []
    for seed in range(seeds):
        topo = preset(name, 3, 20.0)
        net = N.Network(topo, single(topo), seed=seed)
        net.add_flow(0, 1, 3000, count=2, start=0.0)
        net.add_flow(2, 1, 3000, count=2, start=3.0)
        net.run(5000)
        if net.m["items_done"] == 4 and net.m["items_dropped"] == 0:
            times.append(max(net.m["done_times"]))
    return times


def pairs_rate(topo, plan, pairs, seconds=3600.0, seed=1):
    net = N.Network(topo, plan, seed=seed)
    net.start_pairs(pairs, 300.0)
    net.run(seconds)
    return net.results()


def main():
    # 1. one rung-12 link
    topo = preset("full", 2, 20.0)
    net = N.Network(topo, single(topo), seed=1)
    net.add_flow(0, 1, 3200, count=40)
    net.run(20000)
    rate = 40 * 3200 / net.m["done_times"][-1]
    check(f"one rung-12 link: {rate:.1f} B/s, measured 114 (+-5 %)",
          abs(rate - 114.0) <= 0.05 * 114.0)

    # 2. hidden terminals: chain vs full, against the C stack
    full, chain = hidden("full"), hidden("chain")
    mf, mc = statistics.median(full), statistics.median(chain)
    check(f"hidden terminals: every run delivers everything "
          f"(full {len(full)}/40, chain {len(chain)}/40)",
          len(full) == 40 and len(chain) == 40)
    check(f"full: median {mf:.0f} s within [117, 172] (C stack 153 / 159 s)",
          117 <= mf <= 172)
    check(f"chain: median {mc:.0f} s within [153, 241] (C stack 214 / 224 s)",
          153 <= mc <= 241)
    check(f"chain slower than full (x{mc / mf:.2f}; C stack x1.40)",
          mc > 1.1 * mf)

    # 3. two pairs in one cluster: one channel shared, two channels apart
    topo = preset("full", 4, 20.0)
    pairs = [(0, 1), (2, 3)]
    one = pairs_rate(topo, single(topo), pairs)["throughput_Bps"]
    two_plan = Plan("two", 2, "home", [[0], [0], [1], [1]])
    two = pairs_rate(topo, two_plan, pairs)["throughput_Bps"]
    check(f"two pairs, one channel: {one:.0f} B/s (one link's worth)",
          90 <= one <= 130)
    check(f"two pairs, two channels: {two:.0f} B/s (x{two / one:.2f}, ~2x)",
          two >= 1.8 * one)

    # 4. a retuning radio hears nothing it was not on for
    topo = preset("full", 2, 20.0)
    net = N.Network(topo, single(topo), seed=1, retune_s=0.5)
    r = net.st[1].radios[0]
    r.retune(10.0, 1, 0.5, net)
    tx = N.Tx()
    tx.ch, tx.start, tx.end = 1, 10.2, 11.0
    early = net.rx_radio(tx, 1)
    tx.start, tx.end = 10.6, 11.0
    late = net.rx_radio(tx, 1)
    tx.ch = 0
    old = net.rx_radio(tx, 1)
    check("retune: deaf while retuning, hears the new channel after, not "
          "the old one", early is None and late is r and old is None)

    # 5. DSATUR: enough colours leave no conflict
    topo = random_topology(30, 6.0, seed=7)
    adj = [set(topo.neighbours(a)) for a in range(topo.n)]
    k = max(len(a) for a in adj) + 1
    _, bad = _dsatur(adj, k)
    pl = cells(topo, 7)
    check(f"DSATUR with k = max degree + 1 ({k}) leaves 0 conflicts; cells "
          f"plan has {len(pl.heads)} cells", bad == 0 and pl.cell is not None)

    # 6. dynamic channels scale where cells cannot (one dense cluster)
    topo = preset("full", 8, 20.0)
    pairs = N.random_pairs(topo, 1)
    s1 = pairs_rate(topo, single(topo), pairs)["throughput_Bps"]
    c5 = pairs_rate(topo, cells(topo, 5), pairs)["throughput_Bps"]
    d5 = pairs_rate(topo, dynamic(topo, 5), pairs)["throughput_Bps"]
    check(f"one cluster of 8: single {s1:.0f}, cells k=5 {c5:.0f} (one cell, "
          f"no gain), dynamic k=5 {d5:.0f} B/s (>1.8x)",
          abs(c5 - s1) < 0.1 * s1 and d5 > 1.8 * s1)

    # 7. deterministic for a seed
    topo = random_topology(16, 5.0, seed=2)
    a = N.simulate(topo, dynamic(topo, 3), seconds=1800, seed=5)
    b = N.simulate(topo, dynamic(topo, 3), seconds=1800, seed=5)
    check("deterministic for a seed", a == b)

    print("\n" + ("FAILED" if FAIL else "all ok"))
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
