"""Spreading interleaver (header ver 3, fec="cc2") vs the article's
transpose (fec="cc") on the article channel model -- the A/B that says
the fix for dead subcarriers costs nothing where the article's design
was meant to work: multipath, Rayleigh fading (QSB), bit flips and
erasures (simulate_channel), plus a dead-carrier arm (an FM radio's
sub-audio high-pass, the case it was built for).

Paired: both arms see the SAME channel realisation per trial (seeded per
trial), so a difference is the interleaver's, not the noise's.

Run:  python experiments/interleaver_ab.py [--trials N] [--workers W]
"""

import argparse
import multiprocessing as mp
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

from scipy import signal as sps  # noqa: E402

from ofdm_phy import simulate_channel  # noqa: E402
from ofdm_phy.modes import LinkMode, make_modem  # noqa: E402
from ofdm_phy.packets import CCSpeed, Data, ModType  # noqa: E402
from ofdm_phy.transceiver import Transceiver  # noqa: E402

# (label, mode, mod, spd, payload bytes, channel kwargs, dead carriers?)
POINTS = [
    ("NORMAL QPSK R1/2, article ch -4 dB", LinkMode.NORMAL, ModType.QPSK, CCSpeed.R12, 27,
     dict(snr_db=-4.0), False),
    ("NORMAL QPSK R1/2, QSB 0.5 Hz, -1 dB", LinkMode.NORMAL, ModType.QPSK, CCSpeed.R12, 27,
     dict(snr_db=-1.0, fading_doppler_hz=0.5), False),
    ("NORMAL QAM16 R1/2, article ch +6 dB", LinkMode.NORMAL, ModType.QAM16, CCSpeed.R12, 27,
     dict(snr_db=6.0), False),
    ("NORMAL QAM16 R1/2, QSB 0.5 Hz, +9 dB", LinkMode.NORMAL, ModType.QAM16, CCSpeed.R12, 27,
     dict(snr_db=9.0, fading_doppler_hz=0.5), False),
    ("NORMAL QAM16 R2/3, article ch +9 dB", LinkMode.NORMAL, ModType.QAM16, CCSpeed.R23, 27,
     dict(snr_db=9.0), False),
    ("ROBUST BPSK R1/3, QSB 0.5 Hz, -10 dB", LinkMode.ROBUST, ModType.BPSK, CCSpeed.R13, 27,
     dict(snr_db=-10.0, fading_doppler_hz=0.5), False),
    ("NORMAL QPSK R1/2, dead 281-375 Hz, clean", LinkMode.NORMAL, ModType.QPSK, CCSpeed.R12, 27,
     None, True),
    ("NORMAL QAM16 R1/2, dead 281-375 Hz, clean", LinkMode.NORMAL, ModType.QAM16, CCSpeed.R12, 27,
     None, True),
]
HPF = sps.cheby1(10, 1, 315, "highpass", fs=12000, output="sos")


def one(args):
    pi, trial = args
    label, mode, mod, spd, plen, ch, dead = POINTS[pi]
    tr = Transceiver(make_modem(mode))
    prng = np.random.default_rng(1000003 * pi + trial)
    pkt = Data(reserved=int(prng.integers(0, 1 << 20)),
               payload=bytes(prng.integers(0, 256, plen).astype(np.uint8)))
    res = []
    for fec in ("cc", "cc2"):
        sig = tr.build_frame(pkt, mod=mod, spd=spd, fec=fec)
        crng = np.random.default_rng(7919 * pi + trial)          # same channel
        if dead:
            rx = np.concatenate([np.zeros(700), sps.sosfilt(HPF, sig)])
            rx = rx + crng.normal(0, 0.003 * np.std(sig), len(rx))
        else:
            rx = simulate_channel(sig, time_shift=700, freq_shift_hz=float(crng.uniform(-40, 40)),
                                  sample_rate=12000, rng=crng, **ch)
        try:
            got, _ = tr.demod_frame(rx)
            res.append(got == pkt)
        except Exception:
            res.append(False)
    return pi, res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=60)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args()
    jobs = [(pi, t) for pi in range(len(POINTS)) for t in range(a.trials)]
    ok = {pi: [0, 0] for pi in range(len(POINTS))}
    with mp.Pool(a.workers) as pool:
        for pi, res in pool.imap_unordered(one, jobs, chunksize=4):
            ok[pi][0] += res[0]
            ok[pi][1] += res[1]
    print(f"{'point':44s} {'article (cc)':>14s} {'spread (cc2)':>14s}   PER  (n={a.trials} paired)")
    for pi, (label, *_rest) in enumerate(POINTS):
        c, s = ok[pi]
        print(f"{label:44s} {100 * (1 - c / a.trials):12.1f} % {100 * (1 - s / a.trials):12.1f} %")


if __name__ == "__main__":
    main()
