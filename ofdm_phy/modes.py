"""SNR-adaptive link modes.

Each mode scales the coherent-accumulation tile factor (and the preambles
with it), trading bitrate for sensitivity in ~6 dB steps:

  NORMAL   4x tiles   353 bit/s channel   sensitivity ~ -7 dB    (the article)
  ROBUST  16x tiles    88 bit/s channel   sensitivity ~ -11.5 dB
  EXTREME 64x tiles    22 bit/s channel   sensitivity ~ -18 dB

The receiver cannot learn the tile factor from the header (it needs the tile
factor to demodulate the header), so each mode uses a distinct Zadoff-Chu
preamble root: the preamble itself identifies the mode, and
`Transceiver.demod_frame_auto` simply tries the modes in turn -- a
wrong-root matched filter does not correlate.

Shannon context: at -20 dB the 2100 Hz band carries at most ~30 bit/s;
EXTREME runs at 22 bit/s (78% of capacity), so ~-19 dB is the practical
floor for this waveform and -20.7 dB the theoretical one.
"""

from dataclasses import dataclass
from enum import Enum

from .ofdm import DEFAULT_SAMPLE_RATE, FullOFDMModem, STFOFDMModem
from .packets import ModType, CCSpeed

# THE SYSTEM BAND, in FFT bins (93.75 Hz apart at 12 kHz / 128). The
# article's modem occupies bins 3..25 (281-2344 Hz), an SSB channel's
# 300-2700 Hz. Through the stand's FM radios that band sits on the radios'
# sub-audio high-pass. Measured end to end with the board's test chirp
# (tools/baofeng/band_response.py; results/radio_captures/2026-11-28_chirp_*,
# both directions, two levels): the group delay across bins 3..25 spans
# 47 ms against a 2.67 ms cyclic prefix -- the 281 Hz pilot is in the
# high-pass's stopband and 375 Hz arrives ~7 ms late -- which is ISI, and
# it showed as per-symbol errors that repeat exactly with a frame's
# content (rung 11 failing the same message on every retry, both ways).
# Bins 7..29 (656-2719 Hz) have the smallest spread, 1.1 ms, below the
# 3.1 kHz low-pass's own rise, every carrier >= 35 dB over the noise under
# the carrier. FOUR bins exactly, on purpose: the Newman combs need their
# centre bin = 2 (mod 4) (tone field A is a 32-sample block, field B a
# 64-sample one -- the C port stores them that way), so the preamble moves
# with the band unchanged. Every mode uses it; FullOFDMModem() on its own
# keeps the article's band, and so does Transceiver() (the faithful
# reproduction and its BER/PER figures).
SYSTEM_BAND_BINS = (7, 29)
ARTICLE_BAND_BINS = (3, 25)


class LinkMode(Enum):
    NORMAL = 0
    ROBUST = 1
    EXTREME = 2


@dataclass(frozen=True)
class ModeSpec:
    sym_tile: int
    newman_tile: int          # tone preamble tiles (first tone lasts 2x this)
    zc_count: int             # ZC symbols in the sync preamble
    zc_root: int              # distinct per mode -> preamble identifies mode
    newman_threshold: float   # tone-contrast detection threshold
    freq_range: float         # per-symbol residual-CFO search range, Hz
    detect_fft_len: int       # tone detection FFT block length
    zc_group: int             # ZC symbols correlated coherently per kernel
    zc_threshold: float       # ZC normalized-correlation base threshold


MODE_SPECS = {
    LinkMode.NORMAL: ModeSpec(sym_tile=4, newman_tile=10, zc_count=4, zc_root=17,
                              newman_threshold=1.6, freq_range=8.0,
                              detect_fft_len=128, zc_group=1, zc_threshold=0.2),
    LinkMode.ROBUST: ModeSpec(sym_tile=16, newman_tile=40, zc_count=16, zc_root=19,
                              newman_threshold=1.5, freq_range=8.0,
                              detect_fft_len=512, zc_group=2, zc_threshold=0.08),
    LinkMode.EXTREME: ModeSpec(sym_tile=64, newman_tile=160, zc_count=64, zc_root=21,
                               newman_threshold=1.30, freq_range=25.0,
                               detect_fft_len=512, zc_group=4, zc_threshold=0.05),
}


def make_modem(mode: LinkMode, stf: bool = False, band_bins=None,
               **overrides) -> FullOFDMModem:
    """The system modem for `mode`. `band_bins` = (first, last) FFT bin of
    the occupied band, SYSTEM_BAND_BINS by default (ARTICLE_BAND_BINS for
    the article's placement)."""
    spec = MODE_SPECS[mode]
    cls = STFOFDMModem if stf else FullOFDMModem
    lo, hi = band_bins if band_bins is not None else SYSTEM_BAND_BINS
    step = overrides.get("sample_rate", DEFAULT_SAMPLE_RATE) \
        / overrides.get("fft_bins", 128)
    kwargs = dict(
        # mid-bin edges: OFDMModem takes int(freq / step)
        freq_lo=(lo + 0.5) * step,
        freq_hi=(hi + 0.5) * step,
        sym_tile=spec.sym_tile,
        newman_preamble_tile=spec.newman_tile,
        zc_preamble_count=spec.zc_count,
        zc_preamble_root=spec.zc_root,
        newman_threshold=spec.newman_threshold,
        demod_freq_range=spec.freq_range,
        detect_fft_len=spec.detect_fft_len,
        zc_coherent_group=spec.zc_group,
        detection_threshold=spec.zc_threshold,
    )
    kwargs.update(overrides)
    return cls(**kwargs)


def select_mode(snr_db: float, margin_db: float = 1.0):
    """Pick (mode, modulation, coding rate) for an expected channel SNR.

    Thresholds are the measured PER<=10% sensitivities shifted by margin_db.
    """
    s = snr_db - margin_db
    if s >= 4.2:
        return LinkMode.NORMAL, ModType.QAM16, CCSpeed.R34
    if s >= 2.4:
        return LinkMode.NORMAL, ModType.QAM16, CCSpeed.R23
    if s >= 0.1:
        return LinkMode.NORMAL, ModType.QAM16, CCSpeed.R12
    if s >= -2:
        return LinkMode.NORMAL, ModType.QPSK, CCSpeed.R12
    if s >= -4:
        return LinkMode.NORMAL, ModType.QPSK, CCSpeed.R13
    if s >= -6:
        return LinkMode.NORMAL, ModType.BPSK, CCSpeed.R12
    if s >= -7:
        return LinkMode.NORMAL, ModType.BPSK, CCSpeed.R13
    if s >= -11.5:
        return LinkMode.ROBUST, ModType.BPSK, CCSpeed.R13
    return LinkMode.EXTREME, ModType.BPSK, CCSpeed.R13
