"""Channel assignment strategies for the network model.

Each strategy returns a Plan: where every station's radio(s) sit when
idle, and how a transfer finds its channel.

  single   -- every station on channel 0 (the baseline: today's net).
  cells    -- cellular-style frequency reuse. Cell heads are chosen
              greedily (a dominating set on the burst-neighbour graph),
              every station joins its strongest head, and the cells are
              coloured with k channels (DSATUR) so that two cells that
              could hear or interfere with each other get different
              channels where k allows. A station's HOME channel is its
              cell's; a transfer runs on the RECEIVER's home channel, so
              a sender in another cell retunes there and back (deaf at
              home meanwhile). With radios=2, a GATEWAY (a station with
              burst neighbours in a cell on another channel) parks its
              second radio on the foreign channel most of those
              neighbours use, and transfers on a channel both ends
              already sit on need no retune.
  dynamic  -- channel 0 is a control channel everyone idles on; a
              transfer opens with a request/grant exchange there, the
              grant names a data channel (1..k-1) the receiver has not
              heard reserved, both ends retune for the transfer and come
              back. Stations that decode a grant mark its channel busy.
              (The exchange itself is in netsim.py.)
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .topology import Topology


@dataclass
class Plan:
    name: str
    k: int
    policy: str                       # "home" or "dynamic"
    park: list[list[int]]             # per station, its radios' idle channels
    cell: list[int] | None = None     # cells: cell id per station
    heads: list[int] = field(default_factory=list)
    conflicts: int = 0                # conflicting cell pairs sharing a channel
    control: int = 0                  # dynamic: the control channel
    data: list[int] = field(default_factory=list)   # dynamic: data channels

    @property
    def radios(self) -> int:
        return max(len(p) for p in self.park)

    def home(self, s: int) -> int:
        return self.park[s][0]


def single(topo: Topology) -> Plan:
    return Plan("single", 1, "home", [[0] for _ in range(topo.n)])


def _heads(topo: Topology) -> list[int]:
    """Greedy dominating set on the burst-neighbour graph."""
    nb = [set(topo.neighbours(a)) | {a} for a in range(topo.n)]
    uncovered = set(range(topo.n))
    heads = []
    while uncovered:
        best = max(range(topo.n),
                   key=lambda a: (len(nb[a] & uncovered), -a))
        heads.append(best)
        uncovered -= nb[best]
    return heads


def _dsatur(adj: list[set[int]], k: int) -> tuple[list[int], int]:
    """Colour a graph with k colours (DSATUR order); where no colour is
    free, take the one with the fewest conflicting neighbours. Returns
    the colours and the number of conflicting edges left."""
    n = len(adj)
    col = [-1] * n
    for _ in range(n):
        cand = [v for v in range(n) if col[v] < 0]
        v = max(cand, key=lambda u: (len({col[w] for w in adj[u]
                                          if col[w] >= 0}),
                                     len(adj[u]), -u))
        used = [0] * k
        for w in adj[v]:
            if col[w] >= 0:
                used[col[w]] += 1
        col[v] = min(range(k), key=lambda c: (used[c], c))
    bad = sum(1 for v in range(n) for w in adj[v] if w > v and col[v] == col[w])
    return col, bad


def cells(topo: Topology, k: int, radios: int = 1,
          interf_db: float = -5.0) -> Plan:
    """Cellular reuse with k channels. Two cells conflict when any member
    of one is heard by any member of the other at >= interf_db (a
    transmitter that strong raises a receiver's noise by >= 1.2 dB)."""
    heads = _heads(topo)
    cell = []
    for s in range(topo.n):
        if s in heads:
            cell.append(heads.index(s))
            continue
        best = max((h for h in heads if topo.can_burst(h, s)
                    or topo.can_burst(s, h)),
                   key=lambda h: topo.snr[h, s], default=None)
        if best is None:   # no burst link to any head: the strongest one
            best = max(heads, key=lambda h: topo.snr[h, s])
        cell.append(heads.index(best))
    nc = len(heads)
    adj = [set() for _ in range(nc)]
    for u in range(topo.n):
        for v in range(topo.n):
            if u != v and cell[u] != cell[v] and (
                    topo.snr[u, v] >= interf_db or topo.snr[v, u] >= interf_db):
                adj[cell[u]].add(cell[v])
                adj[cell[v]].add(cell[u])
    col, bad = _dsatur(adj, k)
    park = [[col[cell[s]]] for s in range(topo.n)]
    if radios >= 2:
        for s in range(topo.n):
            foreign = {}
            for b in topo.neighbours(s):
                ch = col[cell[b]]
                if ch != park[s][0]:
                    foreign[ch] = foreign.get(ch, 0) + 1
            if foreign:   # a gateway: second radio on its busiest foreign channel
                park[s].append(max(foreign, key=lambda c: (foreign[c], -c)))
    name = "cells" + (" 2-radio gateways" if radios >= 2 else "")
    return Plan(name, k, "home", park, cell=cell, heads=heads, conflicts=bad)


def dynamic(topo: Topology, k: int) -> Plan:
    if k < 2:
        raise ValueError("dynamic needs a control channel and >= 1 data channel")
    return Plan("dynamic", k, "dynamic", [[0] for _ in range(topo.n)],
                control=0, data=list(range(1, k)))
