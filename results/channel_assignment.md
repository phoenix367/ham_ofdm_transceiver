# Channel assignment: what more frequencies buy (mesh)

`experiments/channel_assignment.py` (2026-11-30): the network model in
`mesh/` (calibration and invariants `mesh/test_netsim.py`), 24 stations,
random topologies at three densities plus one dense cluster (12
stations, all in range), 10 topologies each; random disjoint
sender -> receiver pairs, every pair flat out with 3200-byte items; 1 h
simulated after 5 min warm-up. Gains are over the same topology's one
channel (paired), geometric mean and 95 % band. `results/channel_assignment.png`.

| Density | Pairs | One channel | Every pair alone | cells k=2 / 3 / 7 | dynamic k=2 / 3 / 4 / 7 |
|---|---|---|---|---|---|
| sparse (degree 3) | 10.3 | 439 B/s | x1.39 | x1.19 / 1.19 / 1.19 | x0.93 / 1.09 / 1.16 / 1.24 |
| medium (degree 6) | 10.2 | 293 B/s | x1.94 | x1.34 / 1.36 / 1.36 | x0.97 / 1.21 / 1.36 / 1.56 |
| dense (degree 12) | 11.0 | 239 B/s | x3.23 | x1.44 / 1.77 / 1.81 | x0.97 / 1.59 / 1.74 / 2.22 |
| one cluster | 6 | 114 B/s | x6.01 | x1.00 / 1.00 / 1.00 | x0.91 / 1.40 / 1.99 / 2.94 |

- **Density decides the payoff.** On sparse random networks one channel
  already reuses space (72 % of the every-pair-alone bound); in one
  cluster it gets 17 % (one link's worth for everyone).
- **Cells (cellular reuse)** gain from k = 2 and saturate by k = 3-4:
  contention INSIDE a cell stays on one channel. In a single cluster
  (one cell) they buy nothing.
- **2-radio gateways** change nothing for this traffic (pairs inside
  cells); they matter for traffic crossing cells, not measured here.
- **Dynamic** per-transfer channels cost 3-9 % at k = 2 (a control channel
  and one data channel), match cells near k = 4 and keep scaling: x2.94
  in the cluster at k = 7. Control traffic is 4-20 % of the air.

## Full-stack check (`demoapp/multichannel.py`, C stations, time scale 4)

Four stations, two pairs (s1 -> s2, s3 -> s4) all in range, 4 x 3000 B
per sender:

| Arm | C stack | Model |
|---|---|---|
| one channel | 81 B/s (295 s) | 119 B/s |
| two channels (s3, s4 on channel 1) | 235 B/s (102 s) | 230 B/s |
| gain | x2.89 | x1.94 |

The model is exact for separate channels and for one link (114 B/s),
and OPTIMISTIC wherever stations contend on one channel: 15 % (full,
hidden-terminal run), 24 % (chain), 32 % (two pairs here). On the C
stack the senders collide at every idle edge (both key the moment the
channel clears) and pay probes, timeouts and backoff; the model loses
less there. So its multi-channel gains are LOWER BOUNDS: the real stack
gained x2.89 from a second channel where the model says x1.94.
