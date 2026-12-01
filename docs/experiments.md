# Experiments and validation guide

All scripts run as `./venv/bin/python experiments/<name>.py` and are
self-verifying (PASS/FAIL exit codes where applicable).

## Regression tier — run after touching the corresponding layer

```mermaid
flowchart TD
    CH["change in…"] --> Q{"which layer?"}
    Q -->|"ofdm_phy core<br/>(any file)"| VA["verify_article.py<br/>44 bit-exact article checks"] --> SM["smoke_e2e.py<br/>15 e2e cases incl. modes,<br/>STF, auto-mode"]
    Q -->|"link/station"| SX["simplex_session.py<br/>two stations, one frequency,<br/>QoS both ways, mid-fade"]
    Q -->|"fixed/"| FP["fixed_point.py<br/>31 checks: primitives, parity,<br/>LDPC+QAM16 TX+RX/HARQ/calibration"]
    Q -->|"rf.py"| RC["rf_channel.py<br/>SSB transparency, LO-derived<br/>CFO, fading chain"]
    Q -->|"AFC"| AN["afc_netting.py<br/>netting + budget/anchor guards"]
```

## Full catalogue

| Script | Purpose | Typical runtime |
|---|---|---|
| `verify_article.py` | 44 bit-exact checks against the article's worked examples | seconds |
| `smoke_e2e.py` | 15 end-to-end TX→channel→RX cases | ~1 min |
| `shannon_limit.py` | article Tables 1–2 (capacity, efficiency) | seconds |
| `ber_per_simulation.py [--modem stf] [--trials N]` | article Fig. 23/24: 8 mod/rate configs × 12 SNRs, multiprocess | ~2 min |
| `adaptive_modes.py` | PER waterfalls for NORMAL/ROBUST/EXTREME | ~3 min |
| `ladder_sweep.py` | re-measure all 13 rung sensitivities (recal RX) | ~3 min |
| `stf_vs_newman.py` | preamble variant A/B over ±300 Hz CFO | ~2 min |
| `compare_stf_newman.py` | overlay + 2σ statistical comparison of the two sweeps | seconds |
| `llr_calibration.py` | LLR reliability measurement, temperature fit, LDPC A/B | ~3 min |
| `ldpc` (inside `llr_calibration.py` / ad-hoc) | AWGN BLER conv vs LDPC | — |
| `fixed_point.py [--trials N]` | fixed-point validation (31 checks) | ~5 min |
| `fixed_qam16_sweep.py [--trials N]` | QAM16 rung sensitivities, fixed vs float RX A/B | ~2 min |
| `coarse_search_ab.py [--trials N]` | gated two-stage freq search vs full grid: PER waterfalls, float+fixed, parity-asserted | ~20 min |
| `stream_mode.py [--trials N] [--blocks N] [--resync N]` | streamed bursts vs per-frame preambles: delivery + goodput, fitted dB cost | ~5 min |
| `interference.py [--trials N] [--quick] [--no-c] [--voice-wav F]` | resistance to a third party's continuous signal (same/other-mode preamble train, its data frames, SSB voice, CW carrier): PER vs interference-to-signal ratio for the float frame-at-once receiver AND the C streaming receiver the boards run (`make -C cport interfrx`), plus receiver capture (commits per minute on the interferer alone); `--workers N` (default cores−2, one BLAS thread each) | ~30 min |
| `cfo_unwrap.py [--trials N] [--replot]` | what the coarse-CFO unwrap is worth: timing outliers and frame delivery swept across one detection bin | ~6 min |
| `broadcast_demo.py [--trials N]` | non-ARQ delivery vs SNR for speech and telemetry rungs, plus a late-joining receiver | ~6 min |
| `broadcast_fading.py [--trials N]` | broadcast group size under fading: preamble amortization vs whole-group loss | ~6 min |
| `burst_alpha_ab.py` | negative result kept as its harness: per-block LLR temperature refit is not worth it | ~3 min |
| `viterbi_recal.py` · `ldpc_recal.py` · `llr_shape.py` · `fec_comparison.py` · `extreme_recal.py` · `qam16_recal.py` (all `[--trials N]`) | reproduction entry points for the report's calibration figures; 300 trials/point reference, JSON beside each PNG, non-default trial counts get suffixed filenames | ~5–20 min each |
| `rf_channel.py` | RF layer validation (6 checks) | ~1 min |
| `afc_netting.py` | AFC convergence + trim-budget/anchor scenarios | ~3 min |
| `interleaver_ab.py [--trials N] [--workers W]` | spreading interleaver (header ver 3) vs the article's transpose, paired per trial, on the article channel and a dead-carrier arm (an FM radio's sub-audio high-pass) | ~1 min at 400 |
| `retry_limit.py` | the Python station's retransmission limit, hold-off, sequence jump and ack rung cap over a pass-through PHY (twin of the C `test_link.c` cases) | ~1 s |
| `station_addressing.py [--quick]` | the Python station's addressing: switching, busy drops, stale partials, the peer table, the header seed on both PHYs (19 checks over a pass-through PHY that keeps the real header CRC, the last one three stations over the float PHY; twin of the C `test_link.c` "addressing" cases) | ~20 s |
| `link_adaptation.py` | controller-level two-station sim over a fading timeline | ~2 min |
| `channel_assignment.py [--quick] [--seeds N]` | frequency reuse for the mesh: aggregate throughput vs number of channels for one channel, cellular cells (1 or 2 radios at gateways) and dynamic per-transfer channels, over random topologies at three densities and one dense cluster, against the every-pair-alone bound; the network model in `mesh/` (calibration and invariants: `mesh/test_netsim.py`, ~1 s); results in `results/channel_assignment.{json,png,md}` | ~20 s (`--quick` 3 s) |
| `simplex_session.py` | whole-system simplex test, bit-exact delivery assert | ~5 min |
| `demo_wav.py [--snr X] [--phy fixed]` | records the system demo WAV over the RF chain + blind transcript + timeline plot; `--phy fixed` runs stations and monitor on the full fixed-point pipeline | ~3–8 min |
| `make_wav.py --mode M` | per-mode test WAVs (clean + at sensitivity limit), decode-verified | ~1 min |
| `figures.py` | ZC ACF, TX spectrogram, equalization constellations | ~1 min |
| `ota_demo.py` | article-style decoder log over adaptive modes | ~2 min |

## The demo pipeline

```mermaid
flowchart LR
    RUN["demo_wav.py"] --> SES["two LinkStations,<br/>simplex scheduler,<br/>RF chain per frame"]
    SES --> WAV["system_demo.wav<br/>(monitor's demodulated audio,<br/>historical per-frame carriers)"]
    SES --> TL["system_demo_timeline.png<br/>SNR / rungs / delivery"]
    WAV --> TR["blind transcript:<br/>mode, rate, CFO, LC word<br/>per decoded frame"]
```

`--snr -2` (default): QPSK-era session with AFC netting visible in the CFO
column. `--snr 5`: 16-QAM top-rung session. `--phy fixed` (tags outputs
`_fixed`): the same sessions on the integer pipeline end to end.

## Conventions

- Fixed seeds for A/B comparisons (same channel realizations per arm).
- PER points: ≥40 trials for probes, 48–120 for published numbers.
- Any new sensitivity claim gets a JSON dump in `results/` next to the plot.
