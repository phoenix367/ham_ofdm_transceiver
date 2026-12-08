# Measured performance

All figures: article channel model (multipath `[1,0,0.4,0,0,0.2]`, BSC 10⁻³,
BEC 2·10⁻², random ±100 Hz CFO + drift, random timing), PER ≤ 10% criterion,
SNR referenced to the 6 kHz audio band unless stated.

## Article reproduction

| Metric | Article | This implementation |
|---|---|---|
| Worked examples (CRC, Base38, conv outputs, scrambler…) | — | 44/44 bit-exact |
| Sensitivity, BPSK ⅓ | ≈ −7.5 dB | −7.2 dB (raw RX); genie-sync −7.6 |
| OTA log (Es/N0, SNR, BER ranges) | 14 km real test | reproduced in simulation |

The residual reproduction gap was diagnosed as synchronization (the ZC ±1-bin
scan bug, fixed) — the decode chain itself matches the article.

## The ladder (recalibrated receiver)

Sensitivity in dB at PER ≤ 10%, user rate in bit/s:

```mermaid
flowchart LR
    R0["7.8 bps<br/>−17.9"] --> R1["31<br/>−11.7"] --> R2["46<br/>−11.8"] --> R3["62<br/>−11.3"] --> R4["118<br/>−7.6"] --> R5["176<br/>−7.3"] --> R6["235<br/>−7.0"] --> R7["353<br/>−5.3"] --> R8["471<br/>−3.8"] --> R9["529<br/>−2.2"] --> R10["706<br/>+0.7"] --> R11["941<br/>+2.6"] --> R12["1059<br/>+4.7"]
```

EXTREME runs at 78% of Shannon capacity at −20 dB (theoretical wall −20.7 dB).

## Feature gains (A/B measured)

| Feature | Measured effect |
|---|---|
| LLR recalibration (monotone reliability map) | +1.5–2 dB on BPSK/QPSK rungs (−9 dB: 6/40 → 29/40); regresses 16-QAM → gated MU≤2 |
| HARQ chase combining | 2nd attempt 15/20 vs 10/20 at −8.5 dB (noise-limited regime; fade losses are sync-level) |
| LDPC (IRA 768/256) vs conv | +0.7 dB AWGN at BLER 10%; ≈ parity end-to-end (front-end LLR quality binds, not the code) |
| STF preamble variant | equal to Newman everywhere (±0.14 dB over 8 configs, 2σ agreement per point) |
| AFC netting | +284 Hz → <12 Hz in 5 exchanges; steady ≤6.5 Hz under 0.09 Hz/s relative drift |
| Fixed-point RX vs float | ≤0.5 dB loss at −7; **ahead** at −9/−10 (22 vs 20, 11 vs 5 of 30 against float+recal); QAM16 within 0.3–0.8 dB after per-modulation LLR quantization (8-bit for MU=4; the 6-bit path cost ~2 dB at rates 2/3–3/4) |
| Integer SNR estimator (fixed RX) | ≤1.5 dB error, −17…+8 dB, all modes/modulations; gain-weighted pooling required — equal-weight was 5–15 dB pessimistic on faded EXTREME frames and stalled the ladder |
| Gated two-stage frequency search | ~5.5× fewer derotated samples above the 2.25× contrast gate; PER identical to the exhaustive grid at every waterfall point, float and fixed; the ungated coarse-only ablation loses 0.5–1 dB at the EXTREME edge (`coarse_search_ab.png`) |

## Robustness data points

- Tiled chain survives ≤65% contiguous audio erasure (4× tiles keep partial
  symbols alive).
- Detection: 0/20 false alarms on pure noise, all modes.
- CFO: physically-derived offsets to +284 Hz handled; measured-vs-predicted
  agreement 0.1 Hz through the RF chain.

## System-level demos (in `results/`)

| Artifact | Shows |
|---|---|
| `system_demo.wav` + `system_demo_timeline.png` | full QSO over the RF chain: EXTREME negotiation → speed climb → AFC netting → bidirectional transfer, blind-decoded transcript with per-station CFO fingerprints |
| `system_demo_fixed.wav` (−2/−1 dB) · `system_demo_fixed_qam16.wav` (+5 dB) + timelines | the same QSO with stations **and** monitor on the full fixed-point pipeline (`demo_wav.py --phy fixed`): 37/47 and 26/40 frames blind-decoded; the +5 dB session climbs into QAM16 (rungs 9–10) |
| `per_adaptive_modes.png` | the three modes' PER waterfalls |
| `ber_vs_snr.png`, `per_vs_snr.png` (+`_stf`) | article Fig. 23/24 reproduction, both preambles |
| `link_adaptation.png` | controller-level two-station adaptation over a fading timeline |
| `ladder_recal.json` | full PER curves behind every ladder sensitivity |

## The two-board stand (C port on silicon)

Measured on two STM32H743 boards wired DAC→ADC (details and transcripts
in the technical report, §12):

| Result | Number |
|---|---|
| 68 kB file over burst ARQ, rung 12 | 114 B/s = 87 % of the raw channel rate (window-aligned 3.2 kB parts, window 16) — reproduce with `host/measure_sendfile.sh` |
| The same file before the capability handshake era | 87 B/s (2 kB parts, window 8, 3 acks/part) |
| Capability handshake | one second, three legs; an unanswered probe is a ladder loss, and after two the defaults apply |
| 73 kB broadcastfile (non-ARQ) | byte-identical in 22.3 min at rung 12, 3089 frames, 0 lost |
| Adaptive broadcast under a deep fade (`make bcfade`, −5 dB floor) | +32 % delivered vs fixed rung; trajectory 12→10→8→4→12 |
| SNR output map (fixed twin) | ladder climbs 0→11 in one exchange; EXTREME reads +16.2 dB where it read +0.5 |
| 8 kB stress transfer after the hardening campaign | byte-exact in 241 s with burst defaults ON |
| IP over the link (`host/ip_tun.py`, TUN, no AX.25) | 4/4 pings, 0 % loss, RTT 3.8–5.5 s at rung 12 (92-byte packets); the ladder climbs from cold in ~5 s once the tunnel probes |
| TCP over that tunnel, 4 kB | 43.7 B/s byte-identical, smooth (948 B per 10 s), ping 3.8 s at rung 12 — with fq_codel tuned to the link. The defaults (5 ms target against 8.6 s packets) cost either 130-second stalls or 117-second round trips, depending on the queue length |

## The radio stand (Baofeng FM handheld + HackRF)

Board1 keys a Baofeng on 479.975 MHz NFM; a HackRF is the far end
(details, wiring and method in [radio.md](radio.md)):

| Result | Number |
|---|---|
| Receive: tone through radio and RC front end into PA0 | SINAD 35.9 dB at −3.7 dBFS |
| EXTREME text message, HackRF → radio → board | 16/16 delivered and acknowledged, 16.2 dB (the estimate's ceiling) |
| Board's acknowledgement off the air, `mic_gain` −3..−18 dB | 6/6 decoded at 16.2 dB; at 0 dB 12.8 dB (limiter) |
| Channel linearity (test chirp) | ±0.1 dB up to the limiter at ~4.2–4.3 kHz peak deviation; H2 ≤ −36 dBc, H3 ≤ −40 dBc above 700 Hz at full level |
| Frequency response | 750 µs pre-emphasis ±0.5 dB, 500–2650 Hz; −10 dB extra at 300 Hz (sub-audio filter) |
| Keyed-silent floor | 65 Hz rms deviation as recorded — mostly the HackRF's: a comb at its 8192-sample USB rhythm (244.14 Hz at 2 MS/s, 305.18 at 2.5) of ~50 Hz rms that RF gain does not reduce; the rest falls to 14 Hz rms at LNA 16 |
| Frame SNR on the air at `mic_gain` −6 | ≥ 38 dB against that 14 Hz rms |
| PTT | pin exact to the tick; the radio hangs ~0.35 s after release (STE on or off) |
| EXTREME preamble truncation (host replay) | 0.4 s missing → 7.4 dB, 0.6 s → −5.7 dB, 0.8 s → no decode |

## Link budget context (EXTREME, −17.5 dB operating point)

S/N₀ ≈ +20.3 dB-Hz ≈ −13.7 dB in the ham 2.5 kHz convention (≈7 dB shy of
FT8). On 80 m at 10 W: 500–2000 km nightly, 3000–5000 km from quiet rural
sites; on 40 m at 10 W: 300–1500 km all day, worldwide multi-hop on winter
nights from quiet sites; 100 W adds one ionospheric hop to everything.
Details in [design-notes.md](design-notes.md#link-budget-10-w-on-80-m-with-extreme-mode).
