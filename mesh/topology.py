"""Who hears whom, for the network model: a per-pair SNR matrix.

Random topologies place stations uniformly on a square with log-distance
path loss (exponent 3 by default, plus optional lognormal shadowing). The
distance unit is the BURST RANGE: at distance 1 a link sits exactly at
rung 4's request point (sens -7.6 dB + the 2.5 dB up margin = -5.1 dB),
the lowest rung a bulk transfer runs at. So with exponent 3:

    d = 1.00   -5.1 dB   rung 4 (NORMAL BPSK 1/3), the burst range
    d = 0.39   +7.2 dB   rung 12 (QAM16 3/4)
    d = 0.34   +9.0 dB   the energy carrier-sense threshold

Carrier sense hears a transmitter only above ~9 dB (the energy detector
reads busy at ~9x its floor), so most of a station's decodable
neighbours are hidden from its carrier sense: the model inherits that
from the real detector, it is not an artefact.

Presets mirror demoapp/driver.py (full, chain, star, ring) at a given
link SNR, so the model and the C stack can run identical setups.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .linkmodel import BURST_MIN_RUNG, rung_for_snr, sens_db, UP_MARGIN_DB

EDGE_SNR_DB = sens_db(BURST_MIN_RUNG) + UP_MARGIN_DB    # -5.1 dB at d = 1
CS_DB = 9.0
OFF = -200.0                                           # "not heard at all"


@dataclass
class Topology:
    snr: np.ndarray            # snr[tx, rx] in dB; OFF on the diagonal
    pos: np.ndarray | None = None
    name: str = ""

    @property
    def n(self) -> int:
        return self.snr.shape[0]

    def rung(self, a: int, b: int) -> int:
        """Steady-state rung of the link a -> b (-1 = unusable)."""
        return rung_for_snr(self.snr[a, b]) if a != b else -1

    def can_burst(self, a: int, b: int) -> bool:
        """Both directions usable at a burst rung (data one way, the
        bitmap the other)."""
        return (self.rung(a, b) >= BURST_MIN_RUNG
                and self.rung(b, a) >= 0)

    def neighbours(self, a: int) -> list[int]:
        return [b for b in range(self.n) if b != a and self.can_burst(a, b)]

    def senses(self, listener: int, tx: int, cs_db: float = CS_DB) -> bool:
        return listener != tx and self.snr[tx, listener] >= cs_db

    def mean_degree(self) -> float:
        return float(np.mean([len(self.neighbours(a)) for a in range(self.n)]))


def random_topology(n: int, degree: float = 5.0, seed: int = 0,
                    exponent: float = 3.0, shadow_db: float = 0.0,
                    connected: bool = True, tries: int = 200) -> Topology:
    """n stations uniform on a square sized for `degree` expected burst
    neighbours (n * pi / side^2 = degree). With `connected`, redraw until
    every station has at least one burst neighbour."""
    rng = np.random.default_rng(seed)
    side = math.sqrt(n * math.pi / degree)
    for _ in range(tries):
        pos = rng.uniform(0.0, side, size=(n, 2))
        d = np.hypot(pos[:, None, 0] - pos[None, :, 0],
                     pos[:, None, 1] - pos[None, :, 1])
        np.fill_diagonal(d, 1.0)
        snr = EDGE_SNR_DB - 10.0 * exponent * np.log10(np.maximum(d, 1e-3))
        if shadow_db > 0:
            sh = rng.normal(0.0, shadow_db, size=(n, n))
            snr = snr + (sh + sh.T) / math.sqrt(2.0)   # reciprocal links
        np.fill_diagonal(snr, OFF)
        t = Topology(snr=snr, pos=pos, name=f"random n={n} deg={degree:g}")
        if not connected or all(t.neighbours(a) for a in range(n)):
            return t
    raise RuntimeError("no connected topology in the tries allowed")


def preset(name: str, n: int, snr_db: float = 20.0) -> Topology:
    """driver.py's presets: every heard pair at snr_db, the rest OFF."""
    snr = np.full((n, n), OFF)
    for a in range(n):
        for b in range(n):
            if a == b:
                continue
            heard = {
                "full": True,
                "chain": abs(a - b) == 1,
                "ring": abs(a - b) in (1, n - 1),
                "star": 0 in (a, b),
            }[name]
            if heard:
                snr[a, b] = snr_db
    return Topology(snr=snr, name=f"{name} n={n}")
