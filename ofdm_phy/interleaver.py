"""Transpose-based block interleaver over the data subcarriers."""

import numpy as np
import numpy.typing as npt


def interleave(bits: npt.NDArray, num_carriers: int) -> npt.NDArray:
    data_len = len(bits)

    num_rows = int(np.ceil(data_len / num_carriers))
    total_cells = num_rows * num_carriers

    indices = np.arange(total_cells)
    interleaved_indices = indices.reshape(num_rows, num_carriers).T.flatten()
    pruned_indices = interleaved_indices[interleaved_indices < data_len]

    return bits[pruned_indices]


def deinterleave(symbols: npt.NDArray, num_carriers: int) -> npt.NDArray:
    data_len = len(symbols)

    num_rows = int(np.ceil(data_len / num_carriers))
    total_cells = num_rows * num_carriers

    indices = np.arange(total_cells)
    interleaved_indices = indices.reshape(num_rows, num_carriers).T.flatten()
    pruned_indices = interleaved_indices[interleaved_indices < data_len]

    deinterleaved = np.zeros(data_len, dtype=symbols.dtype)
    deinterleaved[pruned_indices] = symbols

    return deinterleaved


# --- SPREADING INTERLEAVER (header ver 3, fec="cc2") --------------------
#
# A system improvement, not the article's: the transpose above stays the
# default and the only one the article checks see. Measured on the
# two-Baofeng stand (2026-11-27): each radio's sub-audio high-pass kills
# the 281-469 Hz subcarriers, and the transpose turns two dead carriers
# into a CONTIGUOUS 128-coded-bit hole every 1024 bits whenever the row
# count R = n_syms * mu is a multiple of 64 (50 %-dense windows at R % 64
# == 32). Decode success then depended on frame LENGTH, all-or-nothing:
# QAM16 R1/2 failed at 57 and 120 B, R2/3 at 77/120/203 B, R3/4 at 40 B,
# on a clean channel with just two carriers erased. Any notch does it --
# including our own CW-carrier excision.
#
# This one is a linear permutation: coded bit i goes to transmit position
# (SPREAD_MULT * i) mod n. A dead carrier's positions form a lattice, and
# a lattice maps to a lattice, so its losses arrive evenly spaced for
# EVERY block size (worst 64-bit window exactly the average loss,
# longest lost run 1 bit, over every 1-3 adjacent dead carriers, 1..280
# symbols, BPSK/QPSK/QAM16). The FEC test (soft Viterbi, all three
# punctured rates, 2 or 3 dead carriers anywhere, 31 lengths) went from
# 12-19 % failed to none, and a whole lost symbol stays at none.
#
# 617 is prime, so the map is a permutation of any block shorter than
# 617 symbols; and 617 = 41 (mod 64) puts consecutive coded bits at
# least 4 carriers apart for BPSK, QPSK and 16-QAM alike (the article's
# design goal: a fade on one carrier must not take neighbouring bits).
SPREAD_MULT = 617


def _spread_index(n: int) -> npt.NDArray:
    """Transmit position of each coded bit: (SPREAD_MULT * i) mod n."""
    assert n == 1 or np.gcd(SPREAD_MULT, n) == 1, \
        "spread interleaver: block length shares a factor with 617"
    return (np.arange(n, dtype=np.int64) * (SPREAD_MULT % max(n, 1))) % max(n, 1)


def spread_interleave(bits: npt.NDArray) -> npt.NDArray:
    out = np.empty_like(bits)
    out[_spread_index(len(bits))] = bits
    return out


def spread_deinterleave(symbols: npt.NDArray) -> npt.NDArray:
    return symbols[_spread_index(len(symbols))]
