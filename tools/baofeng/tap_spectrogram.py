"""Spectrograms of audio-tap recordings (host/audio_tap.py).

    ./venv/bin/python tools/baofeng/tap_spectrogram.py PREFIX [PREFIX ...]

For each PREFIX (the -o of audio_tap.py) it reads PREFIX_<board>.wav and
its JSON sidecar and writes:

  PREFIX_spec.png    one full-length spectrogram per board, the board's own
                     transmissions (tap gaps) shaded, submissions and
                     deliveries marked;
  PREFIX_frames.png  every received transmission zoomed (one column each,
                     per board), and the average spectrum of those
                     transmissions against the idle input -- the channel's
                     response, where a dead or weak subcarrier shows.

A received transmission is found the way the firmware's FM noise squelch
finds one: the input above 3.6 kHz (where a frame has nothing) QUIETS 5 dB
under its median for at least 0.3 s. On an input with no hiss to quiet
(a squelched radio) it falls back to in-band energy 10 dB over the median.
"""
import json
import os
import sys
import wave

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402
from scipy import signal          # noqa: E402

FS = 12000
WIN = 480                         # 40 ms analysis windows for detection


def load(prefix, board):
    wav = f"{prefix}_{board}.wav"
    with wave.open(wav, "rb") as w:
        fs = w.getframerate()
        x = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2")
    with open(f"{prefix}_{board}.json") as f:
        meta = json.load(f)
    return x.astype(np.float64), fs, meta


def band_power(x, fs, lo, hi):
    n = len(x) // WIN
    f, t, s = signal.stft(x[:n * WIN], fs=fs, nperseg=WIN, noverlap=0,
                          boundary=None, padded=False)
    sel = (f >= lo) & (f < hi)
    return (np.abs(s[sel]) ** 2).mean(axis=0)


def segments(x, fs, gaps):
    """received transmissions as (start_s, end_s)"""
    hf = band_power(x, fs, 3600, 5500)
    ib = band_power(x, fs, 300, 3000)
    n = min(len(hf), len(ib))
    hf, ib = hf[:n], ib[:n]
    live = np.ones(n, bool)        # not inside the board's own gaps
    for g0, gl in gaps:
        live[int(g0 * fs / WIN):int((g0 + gl) * fs / WIN) + 1] = False
    live &= ib > 0
    if live.sum() < 10:
        return []
    med_hf = np.median(hf[live])
    hiss = med_hf > 8.0 * np.percentile(hf[live], 2)   # an open squelch
    if hiss:
        on = live & (hf < 0.316 * med_hf)
    else:
        on = live & (ib > 10.0 * np.median(ib[live]))
    out, i = [], 0
    while i < n:
        if on[i]:
            j = i
            while j < n and on[j]:
                j += 1
            if (j - i) * WIN / fs >= 0.3:
                out.append((i * WIN / fs, j * WIN / fs))
            i = j
        else:
            i += 1
    # the receiver's own key-down leaves a short transient at a gap's end:
    # not a transmission
    ends = [g0 + gl for g0, gl in gaps]
    out = [(s0, s1) for s0, s1 in out
           if not any(0.0 <= s0 - e < 0.5 for e in ends)]
    # merge across sub-0.2 s dropouts inside one transmission
    merged = []
    for s0, s1 in out:
        if merged and s0 - merged[-1][1] < 0.2:
            merged[-1] = (merged[-1][0], s1)
        else:
            merged.append((s0, s1))
    return merged


def spec_db(x, fs, nperseg):
    f, t, s = signal.spectrogram(x, fs=fs, nperseg=nperseg,
                                 noverlap=nperseg * 3 // 4,
                                 window="hann", scaling="density")
    return f, t, 10.0 * np.log10(s + 1e-3)


def events_s(meta):
    t0 = meta["first_tick"]
    out = []
    h0 = meta.get("first_frame_host_s") or 0.0
    for e in meta.get("events", []):
        if e.get("tick") is not None:
            s = (e["tick"] - t0) / meta["sample_rate"] * meta.get("decim", 1)
        else:                      # no tick near it: host time instead
            s = e["host_s"] - h0
        if "submitted" in e:
            out.append((s, "submitted"))
        elif "delivered" in e:
            out.append((s, "delivered"))
    return out


def plot_prefix(prefix):
    boards = sorted(b for b in ("A", "B")
                    if os.path.exists(f"{prefix}_{b}.wav"))
    data = {b: load(prefix, b) for b in boards}
    title = os.path.basename(prefix)

    # -- full-length spectrograms ------------------------------------
    fig, axes = plt.subplots(len(boards), 1, figsize=(15, 4.2 * len(boards)),
                             squeeze=False)
    found = {}
    for ax, b in zip(axes[:, 0], boards):
        x, fs, meta = data[b]
        f, t, db = spec_db(x, fs, 512)
        vmax = np.percentile(db, 99.5)
        im = ax.pcolormesh(t, f / 1000.0, db, shading="auto",
                           cmap="viridis", vmin=vmax - 60, vmax=vmax)
        for g0, gl in meta.get("gaps_s", []):
            ax.axvspan(g0, g0 + gl, color="0.15", alpha=0.85, lw=0)
            ax.text(g0 + gl / 2, 5.6, "own TX", color="w", ha="center",
                    fontsize=8)
        segs = segments(x, fs, meta.get("gaps_s", []))
        found[b] = segs
        for s0, s1 in segs:
            ax.plot([s0, s1], [0.12, 0.12], color="#ff7f0e", lw=4,
                    solid_capstyle="butt")
        for s, kind in events_s(meta):
            ax.axvline(s, color="w" if kind == "submitted" else "#ff7f0e",
                       ls="--", lw=0.8)
            ax.text(s, 5.85, kind, color="w", fontsize=7, rotation=90,
                    va="top", ha="right")
        ax.set_ylim(0, 6)
        ax.set_ylabel(f"board {b}\nfrequency, kHz")
        ax.set_title(f"{title}: what board {b} heard "
                     f"({len(segs)} transmission(s) detected, orange bar)",
                     fontsize=10, loc="left")
        fig.colorbar(im, ax=ax, label="dB re 1 LSB²/Hz", pad=0.01)
    axes[-1, 0].set_xlabel("time, s (board's own tick timeline)")
    fig.tight_layout()
    fig.savefig(f"{prefix}_spec.png", dpi=110)
    plt.close(fig)

    # -- zoomed transmissions + average spectra ----------------------
    ncol = max(1, max(len(v) for v in found.values()))
    ncol = min(ncol, 6)
    fig, axes = plt.subplots(len(boards), ncol + 1,
                             figsize=(3.0 * ncol + 5, 3.8 * len(boards)),
                             squeeze=False,
                             gridspec_kw={"width_ratios": [1] * ncol + [1.6]})
    for r, b in enumerate(boards):
        x, fs, meta = data[b]
        segs = found[b][:ncol]
        for c in range(ncol):
            ax = axes[r, c]
            if c >= len(segs):
                ax.axis("off")
                continue
            s0, s1 = segs[c]
            a0 = max(0, int((s0 - 0.3) * fs))
            a1 = min(len(x), int((s1 + 0.3) * fs))
            f, t, db = spec_db(x[a0:a1], fs, 256)
            vmax = np.percentile(db, 99.5)
            ax.pcolormesh(t + a0 / fs, f / 1000.0, db, shading="auto",
                          cmap="viridis", vmin=vmax - 50, vmax=vmax)
            ax.set_ylim(0, 6)
            ax.set_title(f"{b}: {s0:.1f}-{s1:.1f} s ({s1 - s0:.1f} s)",
                         fontsize=9)
            if c == 0:
                ax.set_ylabel(f"board {b}\nkHz")
            ax.set_xlabel("s", fontsize=8)
            ax.tick_params(labelsize=7)
        # average spectrum: inside detected transmissions vs the rest
        ax = axes[r, ncol]
        mask_on = np.zeros(len(x), bool)
        for s0, s1 in found[b]:
            mask_on[int(s0 * fs):int(s1 * fs)] = True
        mask_live = np.ones(len(x), bool)
        for g0, gl in meta.get("gaps_s", []):
            mask_live[int(g0 * fs):int((g0 + gl) * fs)] = False
        for sel, lab, col in ((mask_on & mask_live, "inside transmissions",
                               "#ff7f0e"),
                              (~mask_on & mask_live, "idle input", "0.4")):
            y = x[sel]
            if len(y) < 4096:
                continue
            f, p = signal.welch(y, fs=fs, nperseg=1024)
            ax.plot(f / 1000.0, 10 * np.log10(p + 1e-3), color=col,
                    label=lab, lw=1.2)
        ax.set_xlim(0, 6)
        ax.set_xlabel("frequency, kHz")
        ax.set_ylabel("dB re 1 LSB²/Hz")
        ax.set_title(f"board {b}: average spectrum", fontsize=9)
        ax.grid(alpha=0.25)
        ax.legend(fontsize=8, frameon=False)
    fig.suptitle(f"{title}: received transmissions, zoomed", fontsize=11,
                 x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(f"{prefix}_frames.png", dpi=110)
    plt.close(fig)
    for b in boards:
        print(f"{prefix}_{b}: {len(found[b])} transmission(s): "
              + ", ".join(f"{s0:.1f}-{s1:.1f}" for s0, s1 in found[b]))
    print(f"wrote {prefix}_spec.png and {prefix}_frames.png")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for p in sys.argv[1:]:
        plot_prefix(p)
