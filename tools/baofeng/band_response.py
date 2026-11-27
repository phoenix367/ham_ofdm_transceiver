"""End-to-end response of a radio path from the board's test chirp.

    ./venv/bin/python tools/baofeng/band_response.py RX_PREFIX_BOARD \\
        --f1 100 --f2 4500 --ms 8000 [-o PNG] [--json OUT]

RX_PREFIX_BOARD is an audio-tap recording (host/audio_tap.py) of the board
that RECEIVED the other board's `config chirp` (with `chirp_lo/chirp_hi`
set to --f1/--f2). The script re-synthesises the chirp exactly as the
firmware generates it (usb_radio_main.c "TEST CHIRP" phase law), finds it
in the recording, corrects the two boards' sample-clock offset, and
deconvolves:

  |H(f)|        the path's amplitude response (TX radio's pre-emphasis,
                sub-audio high-pass, limiter; RX radio's de-emphasis and
                filters; both boards' converters), re its 1 kHz value;
  group delay   from the phase of H (ms, re its median in band);
  harmonics     H2, H3 of the fundamental along the sweep, dBc;
  noise         the PSD under the unmodulated carrier of the PTT lead
                (the noise a frame actually sees: FM quieting applied);
  SNR(f)        what a flat OFDM frame at the chirp's RMS (= a frame's)
                would get per subcarrier: |H|^2 * P / B_occupied / N(f).

Then it slides the modem's 23-subcarrier band (93.75 Hz spacing) over the
measured SNR(f) and ranks every placement: min, mean and capacity of the
per-carrier SNR, the group-delay spread inside the band, and the worst
harmonic level inside it.
"""
import argparse
import json
import os
import sys

import warnings

import numpy as np
from scipy import signal

warnings.filterwarnings("ignore", category=RuntimeWarning)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tap_spectrogram as ts     # noqa: E402

FS = 12000
AMP = 18400.0
RAMP = 120
SPACING = 12000.0 / 128          # subcarrier spacing, Hz
N_SC = 23                        # subcarriers in the band (pilots + data)


def synth_chirp(f1, f2, ms):
    n = ms * 12
    i = np.arange(n)
    inc = (f1 + i * (f2 - f1) / (n - 1)) / FS
    ph = np.concatenate([[0.0], np.cumsum(inc)[:-1]]) % 1.0
    env = np.ones(n)
    j = np.minimum(i, n - 1 - i)
    m = j < RAMP
    env[m] = np.sin(np.pi / 2 * j[m] / RAMP) ** 2
    return AMP * env * np.sin(2 * np.pi * ph), (f1 + i * (f2 - f1) / (n - 1))


def locate(y, x):
    """sample offset of x inside y (FFT cross-correlation)"""
    n = 1 << int(np.ceil(np.log2(len(y) + len(x))))
    c = np.fft.irfft(np.fft.rfft(y, n) * np.conj(np.fft.rfft(x, n)), n)
    k = int(np.argmax(np.abs(c[:len(y)])))
    return k


def sub_offset(y, x, k0, a, b):
    """fine delay of x[a:b] in y near k0 (parabolic peak), samples"""
    seg = x[a:b]
    lo = max(0, k0 + a - 200)
    hi = min(len(y), k0 + b + 200)
    c = signal.correlate(y[lo:hi], seg, mode="valid")
    p = int(np.argmax(np.abs(c)))
    if 0 < p < len(c) - 1:
        y0, y1, y2 = np.abs(c[p - 1:p + 2])
        p = p + 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2 + 1e-12)
    return lo + p - a


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("rec", help="RX recording PREFIX_BOARD (no suffix)")
    ap.add_argument("--f1", type=float, required=True)
    ap.add_argument("--f2", type=float, required=True)
    ap.add_argument("--ms", type=int, required=True)
    ap.add_argument("-o", "--out", help="PNG")
    ap.add_argument("--json", help="write the curves and the ranking")
    ap.add_argument("--label", default="")
    ap.add_argument("--lead-ms", type=int, default=None,
                    help="the TRANSMITTER's ptt_lead during the sweep (its "
                         "unmodulated carrier is the noise reference); "
                         "default: from this recording's events, else 400")
    a = ap.parse_args()

    prefix, board = a.rec.rsplit("_", 1)
    y, fs, meta = ts.load(prefix, board)
    x, finst = synth_chirp(int(a.f1), int(a.f2), a.ms)
    n = len(x)
    k0 = locate(y, x)
    # sample-clock offset between the boards: delay of the first and the
    # last fifth of the sweep
    d1 = sub_offset(y, x, k0, n // 10, 3 * n // 10)
    d2 = sub_offset(y, x, k0, 7 * n // 10, 9 * n // 10)
    ppm = (d2 - d1) / (0.6 * n) * 1e6
    # NOT resampled: with one sweep the clock offset cannot be told from
    # a group-delay slope (each moment of the sweep is one frequency), and
    # linear interpolation would itself cut the highs (-1.5 dB on average
    # at 3 kHz). The amplitude response does not care; the group delay
    # gets a straight line fitted over 0.8-2 kHz removed instead, which
    # takes the clock slope with it (the `ppm` printed is only indicative:
    # it is the delay difference between two parts of the sweep, and the
    # filters' own group delay enters it).
    s0 = int(round(d1))
    yy = y[max(0, s0):max(0, s0) + n + 4096].astype(np.float64)
    if len(yy) < n + 4096:
        yy = np.concatenate([yy, np.zeros(n + 4096 - len(yy))])

    # deconvolution, then a time window on the impulse response: the
    # harmonics of a linear sweep smear to other lags, the linear part
    # sits within a few tens of ms of the main peak
    L = 1 << int(np.ceil(np.log2(len(yy) + n)))
    X = np.fft.rfft(x, L)
    Y = np.fft.rfft(yy, L)
    f = np.fft.rfftfreq(L, 1.0 / FS)
    band = (f > a.f1 + 20) & (f < a.f2 - 20)
    Hraw = np.zeros_like(Y)
    Hraw[band] = Y[band] / X[band]
    h = np.fft.irfft(Hraw, L)
    pk = int(np.argmax(np.abs(h[:L // 2])))
    w = np.zeros(L)
    pre, post = int(0.010 * FS), int(0.060 * FS)
    idx = np.arange(pk - pre, pk + post) % L
    w[idx] = signal.windows.tukey(len(idx), 0.2)
    H = np.fft.rfft(h * w, L)
    # 1/12-octave-ish smoothing on a linear grid: 20 Hz boxcar
    df = f[1] - f[0]
    sm = max(1, int(20.0 / df))
    mag = np.abs(H)
    mag_s = np.convolve(mag, np.ones(sm) / sm, mode="same")
    ref = np.interp(1000.0, f, mag_s)
    mag_db = 20 * np.log10(np.maximum(mag_s, 1e-9) / ref)
    # group delay re the window's peak lag
    ph = np.unwrap(np.angle(H * np.exp(2j * np.pi * f * pk / FS)))
    gd = -np.gradient(ph, 2 * np.pi * f[1]) * 1000.0      # ms
    gd_s = np.convolve(gd, np.ones(sm * 4) / (sm * 4), mode="same")
    mid = (f > 800) & (f < 2000)
    fit = np.polyfit(f[mid], gd_s[mid], 1)
    gd_s = gd_s - np.polyval(fit, f)

    # harmonics along the sweep: STFT power at k*f(t) re the fundamental
    seg = yy[:n]
    fr, tt, S = signal.stft(seg, fs=FS, nperseg=1024, noverlap=768)
    P = np.abs(S) ** 2
    harm = {2: [], 3: []}
    fund_f = []
    for j, tc in enumerate(tt):
        ni = min(n - 1, int(tc * FS))
        f0 = finst[ni]
        if f0 < a.f1 + 50 or f0 > a.f2 - 50:
            continue
        def pw(fq):
            sel = np.abs(fr - fq) < 25
            return P[sel, j].sum() if sel.any() else np.nan
        p1 = pw(f0)
        fund_f.append(f0)
        for k in (2, 3):
            harm[k].append(10 * np.log10(pw(k * f0) / p1 + 1e-12)
                           if k * f0 < FS / 2 - 50 else np.nan)

    # noise under the carrier: the PTT lead before the sweep (unmodulated)
    lead_ms = a.lead_ms or 400
    for e in ([] if a.lead_ms else meta.get("events", [])):
        if e.get("config", "").startswith("ptt_lead="):
            lead_ms = int(e["config"].split("=")[1])
    start = int(round(d1))                             # sweep sample 0 in y
    n0 = start - int(lead_ms * 12) + int(0.35 * FS)    # skip key-up/squelch
    n1 = start - int(0.02 * FS)
    noise = y[max(0, n0):max(0, n1)]
    fn, Pn = signal.welch(noise, fs=FS, nperseg=512) if len(noise) > 1024 \
        else (None, None)

    # SNR a flat OFDM frame at the chirp's RMS would get per subcarrier
    P_frame = AMP ** 2 / 2.0
    S_tx = P_frame / (N_SC * SPACING)                  # LSB^2/Hz, in band
    out = {"label": a.label, "rec": a.rec, "ppm": ppm, "lag_samples": pk}
    if fn is not None:
        Hpow = np.interp(fn, f, np.abs(H) ** 2)
        snr = 10 * np.log10(Hpow * S_tx / np.maximum(Pn, 1e-9))
        # rank placements: bins b..b+22 at b*93.75 Hz
        rank = []
        hf = np.array(fund_f)
        for b in range(1, 40):
            fc = (b + np.arange(N_SC)) * SPACING
            if fc[0] < a.f1 + 30 or fc[-1] > a.f2 - 30:
                continue
            s = np.interp(fc, fn, snr)
            g = np.interp(fc, f, gd_s)
            h2 = np.interp(fc, hf, np.array(harm[2])) if len(hf) else fc * 0
            h3 = np.interp(fc, hf, np.array(harm[3])) if len(hf) else fc * 0
            rank.append({"bin_lo": b, "f_lo": fc[0], "f_hi": fc[-1],
                         "snr_min": float(s.min()),
                         "snr_mean": float(s.mean()),
                         "cap_bits": float(np.log2(1 + 10 ** (s / 10)).sum()),
                         "gd_spread_ms": float(g.max() - g.min()),
                         "h2_max": float(np.nanmax(h2)),
                         "h3_max": float(np.nanmax(h3))})
        rank.sort(key=lambda r: -r["snr_min"])
        out["rank"] = rank
        print(f"{a.rec}: clock offset {ppm:+.1f} ppm, response peak lag "
              f"{pk} samples")
        print(" bin_lo   band, Hz     SNRmin  SNRmean  capacity  gd-spread"
              "   H2max  H3max")
        for r in sorted(rank, key=lambda r: r["bin_lo"]):
            print(f"  {r['bin_lo']:3d}  {r['f_lo']:5.0f}-{r['f_hi']:5.0f}"
                  f"   {r['snr_min']:5.1f}   {r['snr_mean']:5.1f}"
                  f"   {r['cap_bits']:6.1f}   {r['gd_spread_ms']:5.2f} ms"
                  f"  {r['h2_max']:5.1f}  {r['h3_max']:5.1f}"
                  + ("   <- now" if r["bin_lo"] == 3 else ""))
    sel = (f > a.f1) & (f < a.f2)
    out["f"] = f[sel][::8].tolist()
    out["mag_db"] = mag_db[sel][::8].tolist()
    out["gd_ms"] = gd_s[sel][::8].tolist()
    if fn is not None:
        out["fn"] = fn.tolist()
        out["noise_db"] = (10 * np.log10(Pn + 1e-9)).tolist()
        out["snr_db"] = snr.tolist()
    out["harm_f"] = fund_f
    out["h2"] = harm[2]
    out["h3"] = harm[3]
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(out, fh)
    if a.out:
        plot(out, a.out, a.f1, a.f2)
        print(f"wrote {a.out}")


def plot(o, path, f1, f2):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(4, 1, figsize=(11, 11), sharex=True)
    f = np.array(o["f"]) / 1000.0
    band_now = (3 * SPACING / 1000, 25 * SPACING / 1000)

    def shade(a):
        a.axvspan(*band_now, color="0.85", lw=0, zorder=0)
    shade(ax[0])
    ax[0].plot(f, o["mag_db"], color="#1f77b4")
    ax[0].set_ylabel("|H|, dB re 1 kHz")
    ax[0].set_ylim(-40, 15)
    ax[0].set_title(f"{o['label'] or o['rec']}: end-to-end radio path "
                    f"(grey: the current modem band 281-2344 Hz)",
                    loc="left", fontsize=10)
    shade(ax[1])
    ax[1].plot(f, o["gd_ms"], color="#1f77b4")
    ax[1].set_ylabel("group delay, ms\n(re a line over 0.8-2 kHz)")
    g = np.array(o["gd_ms"])
    mid = g[(f > 0.8) & (f < 2.0)]
    if len(mid):
        ax[1].set_ylim(np.median(mid) - 3, np.median(mid) + 6)
    shade(ax[2])
    hf = np.array(o["harm_f"]) / 1000.0
    ax[2].plot(hf, o["h2"], label="H2", color="#ff7f0e")
    ax[2].plot(hf, o["h3"], label="H3", color="#2ca02c")
    ax[2].set_ylabel("harmonic, dBc")
    ax[2].legend(frameon=False, fontsize=8)
    shade(ax[3])
    if "snr_db" in o:
        ax[3].plot(np.array(o["fn"]) / 1000.0, o["snr_db"], color="#d62728")
        ax[3].set_ylabel("flat-OFDM SNR\nper carrier, dB")
        ax[3].set_ylim(-10, 60)
    ax[3].set_xlabel("frequency, kHz")
    for a in ax:
        a.grid(alpha=0.25)
        a.set_xlim(f1 / 1000.0, f2 / 1000.0)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
