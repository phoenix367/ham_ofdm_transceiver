#!/usr/bin/env python3
"""Tests for the virtual channel's topology and channels (driver.py).

No sockets: Driver.tick() is driven directly with audio queued on the
stations, and each receiver's output is measured.

    ../venv/bin/python test_driver.py
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import driver as drv                                    # noqa: E402

FAIL = 0
LOUD = 8000.0          # a transmitter's tone amplitude (noise floor ~20 rms)


def check(name, ok):
    global FAIL
    print(f"[{'PASS' if ok else 'FAIL'}] {name}")
    if not ok:
        FAIL += 1


def run(d, talkers, ticks=60):
    """Every station in `talkers` sends a tone for `ticks` ticks; returns
    each station's received RMS over the second half (the delay line and
    the signal-level tracker have settled by then)."""
    t = np.arange(ticks * drv.TICK)
    tone = (LOUD * np.sin(2 * np.pi * 1000.0 * t / drv.FS)).astype(np.int16)
    for k in talkers:
        d.st[k].txq = tone.copy()
    got = [[] for _ in d.st]
    for n in range(ticks):
        out = d.tick()
        if n >= ticks // 2:
            for i, o in enumerate(out):
                got[i].append(o.astype(np.float64))
    return [float(np.sqrt(np.mean(np.concatenate(g) ** 2))) for g in got]


def fresh(n, **cfg):
    d = drv.Driver("/tmp/ofdmchan-test", 1.0, stations=n)
    d.cfg["snr_db"] = 60.0          # noise far below the tone
    d.cfg.update(cfg)
    return d


def main():
    # full (the default): s2 hears s1
    d = fresh(3)
    r = run(d, [0])
    check("full: s2 and s3 hear s1", r[1] > 0.5 * LOUD and r[2] > 0.5 * LOUD)

    # chain s1 - s2 - s3: s3 does not hear s1 (hidden), s2 does
    d = fresh(3)
    d.set_topology("chain")
    r = run(d, [0])
    check("chain: s2 hears s1", r[1] > 0.5 * LOUD)
    check("chain: s3 does NOT hear s1 (hidden terminal)", r[2] < 100.0)
    # both ends keying: s2 hears the SUM (a collision), the ends only noise
    d = fresh(3)
    d.set_topology("chain")
    r = run(d, [0, 2])
    check("chain: s1 and s3 keying at once collide at s2 (both summed)",
          r[1] > 1.2 * LOUD)

    # star: the hub hears the leaves, the leaves hear only the hub
    d = fresh(4)
    d.set_topology("star")
    r = run(d, [1])
    check("star: the hub s1 hears leaf s2; leaf s3 does not",
          r[0] > 0.5 * LOUD and r[2] < 100.0)

    # ring of 4 closes the chain: s1 hears s4
    d = fresh(4)
    d.set_topology("ring")
    r = run(d, [3])
    check("ring: s1 hears s4, s2 does not", r[0] > 0.5 * LOUD and r[1] < 100.0)

    # link gain: -6 dB halves the amplitude, one way only with a>b
    d = fresh(3)
    d.set_links({"s1>s2": -6})
    r = run(d, [0])
    ratio = r[1] / r[2]
    check(f"link s1>s2 at -6 dB: s2 hears s1 at {20*np.log10(ratio):+.1f} "
          "dB re s3", abs(20 * np.log10(ratio) + 6.0) < 0.2)
    d = fresh(3)
    d.set_links({"s1>s2": -6})
    r = run(d, [1])
    check("a>b is one way: s1 still hears s2 at full level", r[0] > 0.9 * r[2])
    d = fresh(3)
    d.set_links({"s1-s3": "off"})
    r = run(d, [2])
    check("a-b off is both ways: s1 does not hear s3", r[0] < 100.0)

    # channels: a receiver hears only its own channel
    d = fresh(3)
    d.set_channel("s3", 1)
    r = run(d, [0])
    check("channels: s3 on channel 1 does not hear s1 on channel 0",
          r[1] > 0.5 * LOUD and r[2] < 100.0)
    d.set_channel("s1", 1)
    r = run(d, [0])
    check("channels: after s1 retunes to 1, s3 hears it and s2 does not",
          r[2] > 0.5 * LOUD and r[1] < 100.0)

    # retune time: deaf and silent until the synthesizer settles
    d = fresh(2, retune_ms=200.0)        # 20 ticks
    d.set_channel("s1", 1)
    d.set_channel("s2", 1)
    t = np.arange(40 * drv.TICK)
    d.st[0].txq = (LOUD * np.sin(2 * np.pi * 1000.0 * t / drv.FS)).astype(np.int16)
    early = [d.tick()[1] for _ in range(18)]
    late = [d.tick()[1] for _ in range(22)]
    e = float(np.sqrt(np.mean(np.concatenate(early).astype(float) ** 2)))
    l_ = float(np.sqrt(np.mean(np.concatenate(late[6:]).astype(float) ** 2)))
    check(f"retune_ms 200: nothing crosses while retuning (rms {e:.0f}), "
          f"then the link works (rms {l_:.0f})", e < 100.0 and l_ > 0.5 * LOUD)

    # the control path: merge, state, refusals
    d = fresh(3)
    d.apply({"topology": "chain", "channel": {"s2": 2}, "snr_db": 12})
    st = d.state()
    check("ctl: state reports the topology, links off and channels",
          st["topology"] == "chain" and st["links"].get("s1>s3") == "off"
          and st["channels"]["s2"] == 2 and st["snr_db"] == 12.0)
    ok = 0
    for bad in ({"topology": "mesh"}, {"links": {"s1-s9": -3}},
                {"links": {"s1": -3}}, {"links": {"s1-s1": -3}}):
        try:
            d.apply(bad)
        except (ValueError, TypeError):
            ok += 1
    check("ctl: unknown topology, unknown station, malformed and self links "
          "are refused", ok == 4)

    print("\n" + ("FAILED" if FAIL else "all ok"))
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
