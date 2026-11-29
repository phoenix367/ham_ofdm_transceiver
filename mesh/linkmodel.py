"""The link as numbers, for the network model (mesh/netsim.py).

Every figure comes from the repository's own link layer, so the network
model's absolute numbers mean something where they are calibrated:

  - the rate ladder and its sensitivities: ofdm_phy.link.LADDER;
  - a streamed burst window's air time, block by block:
    Transceiver.stream_layout (the C builder agrees to 0.1 s);
  - a frame's air time: ofdm_phy.station.estimate_air_time;
  - the station's timing constants: cport/src/station.{c,h} (turnaround,
    reply slack, stream commit, backoff, hold-off, retry limit, ack rung
    cap, fragment sizes, window ceiling and air cap).

What the model does NOT take from the C code is measured instead: the
gaps around an acknowledgment (receiver commit + turnaround before the
bitmap, sender turnaround after it) are FITTED so that one rung-12 link
moves a 3200-byte part in 28.07 s, the measured 114 B/s of the two-board
stand (docs/performance.md; mesh/test_netsim.py holds it to +-5 %).
"""
from __future__ import annotations

import functools
import math
from dataclasses import dataclass

from ofdm_phy.link import LADDER
from ofdm_phy.modes import make_modem
from ofdm_phy.station import estimate_air_time
from ofdm_phy.transceiver import Transceiver

N_RUNGS = len(LADDER)
BURST_MIN_RUNG = 4          # bursts engage at NORMAL only (station.h)
UP_MARGIN_DB = 2.5          # a rung is requested at sens + 2.5 dB (link.py)
ACK_RUNG_MAX = 7            # ST_ACK_RUNG_MAX: no-data frames never above 7
WINDOW_MAX = 16             # BURST_STREAM_MAX on the radio firmware
WINDOW_AIR_MAX_S = 30.0     # BURST_WIN_MAX_AIR_S
RESYNC_EVERY = 4            # BURST_STREAM_RESYNC
SUBHDR = 3                  # burst sub-header bytes per block
ADDR_BYTES = 1              # station addressing: the source byte


@dataclass(frozen=True)
class Timing:
    turnaround_s: float = 0.3       # station.c: reply after turnaround/2
    reply_slack_s: float = 2.3      # initial RTO slack (station.c)
    stream_commit_s: float = 5.0    # RTO_STREAM_COMMIT_S
    backoff_lo_s: float = 1.0       # collision backoff U(1, 6)
    backoff_hi_s: float = 6.0
    hold_max_x: int = 3             # ST_HOLD_MAX_X
    max_tries: int = 8              # ST_MAX_TRIES
    # FITTED to the measured 114 B/s at rung 12 (see the module docstring):
    gap_before_ack_s: float = 0.60  # window end -> bitmap keyed
    gap_after_ack_s: float = 0.49   # bitmap end -> next window keyed
    jitter_s: float = 0.05          # poll/processing spread at an idle edge


TIMING = Timing()


def rung_for_snr(snr_db: float) -> int:
    """The highest rung whose sensitivity + the up margin the SNR clears
    (the steady state of link.py's ladder); -1 if not even rung 0."""
    best = -1
    for r, rung in enumerate(LADDER):
        if snr_db >= rung.sens_db + UP_MARGIN_DB:
            best = r
    return best


def sens_db(rung: int) -> float:
    return LADDER[rung].sens_db


def frag_size(rung: int) -> int:
    """station.h: 25 B below rung 7, 100 B for 7-9, 200 B for 10-12."""
    if rung >= 10:
        return 200
    if rung >= 7:
        return 100
    return 25


@functools.lru_cache(maxsize=None)
def _trx(mode):
    return Transceiver(make_modem(mode))


@functools.lru_cache(maxsize=None)
def stream(rung: int, n_blocks: int, frag: int) -> dict:
    """stream_layout of a window of n_blocks fragments of `frag` bytes at
    `rung`. The fragment size is fixed when a transfer engages and the
    rung may move under it (station.c), so both are arguments."""
    r = LADDER[rung]
    pkt_bits = 36 + 8 * (SUBHDR + ADDR_BYTES + frag)
    lay = _trx(r.mode).stream_layout(pkt_bits, r.mod, r.spd, n_blocks,
                                     resync_every=RESYNC_EVERY)
    fs = _trx(r.mode)._modem.sample_rate
    head = (lay["preamble"] + lay["header"]) / fs
    blk = lay["block"] / fs
    zc = lay["resync"] / fs
    # block k starts after the preamble+header, k blocks, and the resync
    # symbols that precede it (one before blocks 4, 8, 12, ...)
    starts = tuple(head + k * blk + (k // RESYNC_EVERY) * zc
                   for k in range(n_blocks))
    return {"seconds": lay["seconds"], "head_s": head, "block_s": blk,
            "starts": starts}


@functools.lru_cache(maxsize=None)
def window_len(rung: int, frags_left: int, frag: int) -> int:
    """Blocks in the next window: min(16, what is left), cut so one
    transmission stays under 30 s of air (burst_win_air_cap)."""
    n = min(WINDOW_MAX, frags_left)
    while n > 1 and stream(rung, n, frag)["seconds"] > WINDOW_AIR_MAX_S:
        n -= 1
    return n


@functools.lru_cache(maxsize=None)
def frame_air(rung: int, payload: int) -> float:
    return estimate_air_time(rung, payload)


def ack_rung(rung: int) -> int:
    return min(rung, ACK_RUNG_MAX)


def ack_air(rung: int, n_blocks: int) -> float:
    """The bitmap acknowledging a window: ceil(n/8) bytes + the address."""
    return frame_air(ack_rung(rung), math.ceil(n_blocks / 8) + ADDR_BYTES)


def frags_for(nbytes: int, rung: int) -> int:
    return math.ceil(nbytes / frag_size(rung))
