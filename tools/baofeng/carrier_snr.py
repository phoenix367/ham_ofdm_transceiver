"""Per-subcarrier SNR of the frames in an audio-tap recording.

    ./venv/bin/python tools/baofeng/carrier_snr.py PREFIX_BOARD [...] [-o PNG]

Runs every NORMAL-mode transmission found in PREFIX_BOARD.wav (the
tap_spectrogram.py detector) through the FLOAT model's own demodulator --
the same per-symbol Wiener/MMSE equaliser the receivers share -- and reads
the per-carrier Es/N0 it estimates for the data block. With the header it
reports the frame's rung (mod/rate) and whether the C receiver's verdict
for that frame, given by the harness, was a data-CRC failure.

The question it answers: are the failures carried by particular
subcarriers -- e.g. the lowest ones, on the radio's 300 Hz high-pass edge
-- or spread across the band?

The data block is demodulated for its full length, derived from the header
as the C port does (EXT_DATA, typ 5: 36 + 8 * len bits).
"""
import argparse
import os
import sys

import numpy as np
from scipy.signal import hilbert

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)

from ofdm_phy.modes import LinkMode, make_modem            # noqa: E402
from ofdm_phy.ofdm import freq_shift                       # noqa: E402
from ofdm_phy.packets import Header                        # noqa: E402
from ofdm_phy import transceiver as tr                     # noqa: E402
import tap_spectrogram as ts                               # noqa: E402

MOD = {0: "BPSK", 1: "QPSK", 2: "QAM16"}
SPD = {0: "1/3", 1: "1/2", 2: "2/3", 3: "3/4"}


class Hdr:
    def __init__(self, ver, typ, mod, spd, ln):
        self.ver, self.typ, self.mod, self.spd, self.len = ver, typ, mod, spd, ln


def parse_header(hb):
    """the header fields, CRC-checked, WITHOUT the model's type check: the
    C port's EXT_DATA (typ 5) is not a model PacketType"""
    hb = np.asarray(hb, dtype=np.uint8)
    try:
        Header.decode(hb, check_crc=True)       # CRC (and a known type)
    except Exception as e:                       # noqa: BLE001
        if "CRC" in str(e) or "missmatch" in str(e):
            return None
    f = Header._from_bits
    d = hb[:17]
    return Hdr(f(d[0:2]), f(d[2:5]), f(d[5:7]), f(d[7:9]), f(d[9:17]))


def analyse(x, t):
    """one transmission -> dict, or None if no preamble/header"""
    m = t.modem
    sig, _ = m.excise(np.asarray(x, dtype=np.float64))
    analytic = hilbert(sig).astype(np.complex64)
    det = m.detect_preamble(analytic)
    if det is None:
        return None
    start, cfo = det
    c = freq_shift(m.sample_rate, analytic, cfo)
    c = np.concatenate([c, np.zeros(m.symbol_len, dtype=c.dtype)])
    m.set_mapper(tr.HEADER_MAPPER)
    nh = t._num_symbols(tr.HEADER_CODEC.calc_cc_elements(Header.PACKET_SIZE),
                        tr.HEADER_MAPPER)
    hl, h_pc, _ = t._demod_symbols(c, start, nh)
    hb = t._decode_block(hl, tr.HEADER_CODEC, Header.PACKET_SIZE)
    h = parse_header(hb)
    if h is None:
        return {"cfo": cfo, "header": None, "hdr_pc": h_pc}
    bits = 36 + 8 * h.len if h.typ == 5 else h.len
    codec = next(v for k, v in tr.CODECS.items() if k.value == h.spd)
    mapper = next(v for k, v in tr.MAPPERS.items() if k.value == h.mod)
    m.set_mapper(mapper)
    n = t._num_symbols(codec.calc_cc_elements(bits), mapper)
    pos = start + nh * m.symbol_len
    n = min(n, (len(c) - pos) // m.symbol_len)
    _, d_pc, d_all = t._demod_symbols(c, pos, n)
    return {"cfo": cfo, "header": h, "hdr_pc": h_pc, "data_pc": d_pc,
            "n_syms": n}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("recordings", nargs="+",
                    help="PREFIX_BOARD (the .wav/.json pair, no suffix)")
    ap.add_argument("-o", "--out", help="PNG of per-carrier SNR")
    a = ap.parse_args()

    t = tr.Transceiver(make_modem(LinkMode.NORMAL))
    m = t.modem
    freqs = m._data_carriers * m.sample_rate / m._fft_bins
    rows = []
    for rec in a.recordings:
        prefix, board = rec.rsplit("_", 1)
        x, fs, meta = ts.load(prefix, board)
        for s0, s1 in ts.segments(x, fs, meta.get("gaps_s", [])):
            seg = x[max(0, int((s0 - 0.5) * fs)):int((s1 + 0.5) * fs)]
            r = analyse(seg, t)
            if r is None or r["header"] is None or "data_pc" not in r:
                print(f"{rec} {s0:5.1f} s: no header")
                continue
            h = r["header"]
            snr = 10 * np.log10(np.maximum(r["data_pc"], 1e-6))
            rows.append((rec, s0, h, snr))
            print(f"{rec} {s0:5.1f} s: typ {h.typ} {MOD[h.mod]} {SPD[h.spd]}"
                  f" ver {h.ver}, {r['n_syms']} data syms, cfo {r['cfo']:+.1f}"
                  f" Hz | carrier SNR dB: "
                  + " ".join(f"{v:4.1f}" for v in snr))
    print("carrier centres, Hz: " + " ".join(f"{f:.0f}" for f in freqs))
    if a.out and rows:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(10, 5))
        for rec, s0, h, snr in rows:
            q = h.mod == 2
            ax.plot(freqs, snr, marker="o", ms=3, lw=1.2 if q else 0.8,
                    alpha=0.9 if q else 0.45,
                    label=f"{os.path.basename(rec)} {s0:.0f} s "
                          f"{MOD[h.mod]} {SPD[h.spd]}")
        ax.axvline(300, color="0.3", ls="--", lw=1)
        ax.text(305, ax.get_ylim()[0] + 1, "radio high-pass\n~300 Hz",
                fontsize=8, color="0.3")
        ax.set_xlabel("data subcarrier, Hz")
        ax.set_ylabel("Es/N0 per carrier, dB (model's estimate)")
        ax.set_title("Per-subcarrier SNR of the recorded frames", loc="left")
        ax.grid(alpha=0.25)
        ax.legend(fontsize=7, frameon=False, ncol=2)
        fig.tight_layout()
        fig.savefig(a.out, dpi=110)
        print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
