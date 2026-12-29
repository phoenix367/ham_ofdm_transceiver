# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

A reproduction of the amateur-radio OFDM PHY from
https://habr.com/ru/articles/1070804/ (audio-band OFDM over SSB), grown into
a complete system:

- `ofdm_phy/` — the Python model (NumPy/SciPy, no packaging): modem, FEC,
  framing, channel simulator, the article's BER/PER results, the link layer
  (`link.py`, `station.py`), and `fixed/`, the integer reference model.
- `cport/` — the C port (golden-vector suites, `make -C cport test`) and the
  STM32H743 radio firmware (`cport/usb/usb_radio_main.c`).
- `demoapp/` — `ofdm_console` (two stations over a virtual channel, or a
  board over USB) and `board_console.py`.
- `host/` — the USB transport (`ofdm_modem.py`) and host tools; `voice/` —
  the LSCodec speech pipeline.

The stand is two boards, each keying a Baofeng, radio only (docs/stand.md,
docs/radio.md). Architecture docs live in `docs/` (index `docs/README.md`) —
keep them in sync when changing layer behaviour.

## Commands

Python runs from `./venv/bin/python` (`./venv/bin/pip install -r
requirements.txt -c constraints.txt`); inside the build container it is plain
`python`. Scripts in `experiments/` add the repo root to `sys.path`. No
linter. Every option: docs/invariants.md, "Commands and tools in full".

- `./bootstrap.sh [--firmware] [--report] [--check] [--hw]` — a shell in the
  build container (`docker/`, Ubuntu 24.04; every terminal joins the same
  container; `--check` adds every C suite and the article checks; `--hw` =
  all of /dev + host network, for the probe and flashing). `--native` sets up
  the host instead; `docker/run.sh CMD` runs one command. Rules: the apt
  package lists live ONLY in `bootstrap.sh`; the container's venv is
  `/opt/venv` (`OFDM_VENV`) — never a host `./venv` in there; build outputs
  belong to the system that built them; `constraints.txt` is the freeze the
  golden vectors were validated with (a bump must regenerate them
  byte-identical); the scripts run under macOS bash 3.2 (no empty
  `"${arr[@]}"` under `set -u`).
- `experiments/verify_article.py` — 44 bit-exact checks against the article;
  run after any change to `ofdm_phy/`.
- `experiments/smoke_e2e.py` — end-to-end sanity, 15 cases.
- `experiments/fixed_point.py` — float vs fixed; run after touching either.
- `experiments/ber_per_simulation.py [--trials N]` — the main result
  (Figs 23-24); `--trials 10` is a quick regression of the whole chain.
- `experiments/retry_limit.py`, `station_addressing.py [--quick]`,
  `simplex_session.py` — the Python station's twins of `test_link.c`.
- `experiments/interference.py [--quick]` — co-channel sweep on the float and
  C streaming receivers; `--quick` is the 1-minute regression.
- `experiments/ota_demo.py`, `interleaver_ab.py`, `stream_mode.py`; the
  calibration scripts `fec_comparison.py`, `viterbi_recal.py`,
  `ldpc_recal.py`, `llr_shape.py`, `extreme_recal.py`, `qam16_recal.py`
  (300 trials/point reference; non-default counts write suffixed files);
  `figures.py --<figure>-only`.
- `host/board_bench.py [--quick] [--voice-start] [--scenarios ...]` — the
  two-board integration benchmark (~17 min, `--quick` ~5; record in
  `results/board_bench.*`). Needs both boards free.
- `cd cport && ../venv/bin/python bench/flash_boards.py [--boards b,a]
  [--check]` — flash the radio firmware WATCHED (skill `flash-boards`);
  never a bare `make flash-radio-*` unattended.
- `host/audio_tap.py` — record what each board hears, one WAV per board.
- `host/msg_stress.py [--strict]` — two-board message stress; use `--strict`
  for a receiver change (ARQ hides a lost frame from the plain verdict).
- `tools/baofeng/` — radio-path measurements (`band_response.py`,
  `chirp_measure.py`, `mic_sweep.py`, `reply_decode.py`,
  `tap_spectrogram.py`, `carrier_snr.py`); docs/radio.md.

## Architecture

Signal path (`ofdm_phy/`): `packets` (Header/Beacon/Data + CRC) → `coding`
(rate-1/3 conv. code K=7, punctured to 1/2·2/3·3/4, soft Viterbi) →
`interleaver` → `scrambler` → `ofdm` (mapper, pilots, CP, 4× tiling,
preambles, channel est., MMSE, LLRs) → `papr` clip-and-filter.
`transceiver.Transceiver` glues the chain (`build_frame` / `demod_frame`);
`channel.simulate_channel` is the impairment model. In `ofdm.py`:
`OFDMModem` → `TiledOFDMModem` (4× repeat + phase-drift polyfit) →
`FullOFDMModem` (Newman tone preamble + two-stage detection).

## Invariants

Cross-module rules that are easy to break. Each **bold name** is a section
of `docs/invariants.md` with the reason and the measurements behind it:
read that entry before changing the code a rule covers, and update both
when a rule changes.

### Project policy

- **No backward compatibility** between builds (2026-12-09). Every board and
  host program comes from one tree: flash both boards and rebuild the
  consoles together. Kept, because it is not version compatibility: the
  article's formats (header ver 1, the transpose, the 90-bit Beacon, CRCs,
  net key 0; C receivers decode ver 1-3), real runtime states, forward
  tolerance (longer payloads read as far as known, unknown types and keys
  ignored), debug A/B switches (`OFDM_USB_SYNC_READ`, `ZC_ANCHOR_LEGACY`),
  and "legacy" as the stop-and-wait path's name. Retired numbers are never
  reused (INFO caps bit 5, record bit 6, envelope magics 0x01/0x02). No
  version shims: a format change changes every side in one commit.

### PHY and the Python model

- **LLR sign convention**: positive = logical 1 (BPSK bit 1 → +1); the
  Viterbi `EXPECTED_SYMS`, `descramble` and hard decisions (`llr > 0`)
  assume it. The article's prose says the opposite of its own code; don't
  "fix" it.
- **Interleave, then scramble** on TX; RX descrambles, then deinterleaves.
  **FEC padding before interleaving**: coded blocks are zero-padded to whole
  OFDM symbols first; RX crops to `codec.calc_cc_elements(bits_count)` after
  deinterleaving.
- **The header** is always BPSK rate 1/3 (6 tiled symbols, 93 coded bits);
  its `mod`/`spd`/`len` drive the data demod. **Packet sizes** count CRC
  bits: `Header.len` is the data packet's bits including CRC (90 for a
  Beacon); in C, `PKT_TYP_EXT_DATA` (typ 5) reads `len` as payload BYTES —
  convert with `PKT_BITS_FROM_HDR(typ, len)`.
- **Preamble bin scaling** (×2 ZC, ×√5.75 tones) equalizes per-sample power
  with data; detection sensitivity depends on it.
- **ZC detection at max_cfo=0** in the composite detector and the stream
  resync: widening the scan brings back the ZC time-frequency ambiguity
  (~1 dB at low SNR).
- **STFOFDMModem**: comb tone bins share a divisor d (tone block periodic in
  `fft_bins/d`), and the residual-CFO lag is a multiple of that period.
  `FullOFDMModem` stays the default.
- **Mode presets** (`modes.py`; NORMAL 4×/ROBUST 16×/EXTREME 64× ≈
  −7/−13.5/−19 dB): `detect_fft_len` divides the tone-field lengths; each
  `zc_root` is distinct (the root IS the mode signal); `sym_tile > 4` modes
  use the per-symbol frequency search, `freq_range` ≥ ±25 Hz for EXTREME;
  thresholds were tuned on noise-only false alarms — don't lower them
  casually.
- **System band** (`modes.SYSTEM_BAND_BINS` = 7..29, 656-2719 Hz) for every
  link mode, the fixed model, the C ROM and the boards; `FullOFDMModem()` /
  `Transceiver()` keep the article's 3..25. Shift only by multiples of 4 bins
  (the Newman combs need bin_center ≡ 2 mod 4); the TX low-pass follows the
  band (`tx_lpf_hz`); run `gen_vectors.py` by hand after a band change (make
  does not see `ofdm_phy/`). Chosen for the FM stand; an SSB 300-2700 Hz
  filter cuts the top carriers.
- **Streaming (build_stream / demod_stream)**: every block of a burst has
  the same type, size, mod and rate; the block count is not in the waveform;
  the resync uses `max_cfo=0` and discards a lock outside ±`win`; the clip
  threshold is a whole-waveform RMS (a 1-block burst without resync is
  bit-identical to a frame; both suites assert it); conv-FEC only. Use it at
  NORMAL (0.08 dB), not EXTREME (~0.35 dB). Three twins: `transceiver.py`,
  `fixed/tx.py` + `fixed/rx.py`, C `tx_build_burst`/`rxd_receive_burst`
  (golden `TX_BURST_*`). The C resync buffer is sized for ROBUST; EXTREME
  resyncs open loop.
- **Spreading interleaver (header ver 3)**: coded bit i → (617·i) mod n.
  Twins `interleaver.py` `spread_interleave` (`fec="cc2"`) and C
  `spread_interleave_u8` (`TX_FEC_CC2`). The C stations build EVERY link,
  broadcast and BCSTAT frame with it; the Python default and the callsign
  beacon stay on the article's transpose (which turns a dead carrier into a
  128-bit hole when R % 64 == 0). In C `fec` = ver − 1 (1 = LDPC).
  Regressions: `test_stream` "dead carriers" (ver 1 must fail), `test_link`
  "ver 3 link".
- **Net key**: the header CRC-8 seed is 0xFF ^ key (key 0 = the article's
  CRC). BEACON and BCAST are public: keyed receivers re-check them under key
  0, a BEACON is built under key 0, a BCAST carries the sender's key. One key
  per program in C; both ends must match; no negotiation.
- **Interference weighting** (`block_weights`, fixed `WeightAcc`, C
  `rxd_wacc_t`; integer twins bit-exact): LLRs × min(1, (median/sum)²) per
  carrier and per symbol, Q15, floored at 1/64. DOWN only (the LLR already
  carries |H|²); after exponent alignment, before calibration; the header
  too; `rxs_continue_burst` resets the accumulator.
- **Mixing float and fixed receivers**: the fixed detector returns
  positions in ANALYTIC index space (+31-sample Hilbert delay); detect and
  slice in one space.

### Fixed model and the C receivers

- **The fixed-point model** (`ofdm_phy/fixed/`, validated by
  `fixed_point.py`): CFO is a 32-bit phase word everywhere
  (`hz_to_phase_word` only at boundaries); the FFT carries 1/N scaling and
  BFP exponents are tracked through every energy/LLR comparison (scale ∝
  2^(2·exp)); the ZC metric's Q-scaling includes both /2^15 factors; Hilbert
  taps are negated vs scipy's remez; NORMAL fixed detection uses a 256-point
  FFT by design. The SNR estimator gain-weights symbol rows by mean |LLR|
  (−7.2 dB constant measured), then the per-(mode, modulation) `SNR_MAP`
  (`fixed/rx.py` → `rom_modes.h` → `rxd_snr_map`) maps it to what the float
  estimator reads; `fixed_point.py` asserts parity at −7/0/+15 dB. Re-run the
  sweep if the estimator or channel model changes. Keep the full-grid
  fallback behind the two-stage frequency search's contrast gate (A/B
  `experiments/coarse_search_ab.py`).
- **Two-lag residual CFO** in every detector (lag-N for the estimate,
  lag-N/2 to pick its cycle): `fixed/rx.py` `_detect_newman`, `rx_detect.c`
  `rx_residual_word`, and the streaming `tone_commit` (both lags summed per
  block in `lag_sum_t`; **Two-lag residual CFO in the streaming
  receiver**). Without it a one-bin coarse miss wraps the residual 93.75 Hz
  out (signature −94.07 Hz) and kills the frame. Don't remove it; don't
  "fix" `_detect_zc`. `test_stream` holds the block-aligned leads.
- **Streaming commit gate (WEAK_COMMIT_X)**: the region-end commit needs a
  STRONG metric (64× thr²); a weak argmax takes the stability path. Do NOT
  replace it with rewinding the search from the raw ring — that melted both
  boards. Regressions: `make bcsoak` (in `make robust`), `make zcab`.
- **Raw ring sizing** (`RXS_RAW_RING_LEN`) is set by the reach at tone
  COMMIT: the lag sums stay per block and the ZC scan is anchored at the tone
  field's END (`ZC_ANCHOR_MARGIN_BLK` = 8, tuned: 4 and 16 fail). Re-run
  `make zcab` (`-DZC_ANCHOR_LEGACY` is the old arm) after changing either.
- **Scratch arena** (`arena.h`): safe only because receive scratch is
  call-scoped AND the link is half duplex (the TX generator shares it).
  Anything live across calls that is not TX state stays out (`g_raw`,
  `g_blk`, `g_h64`/`g_d64`). Receive entry points call
  `arena_claim(ARENA_RX)` — stamp any new one; `txs_pull` aborts a generator
  a receive overwrote (`txs_faulted()`). Measure with `make armmeas`, never
  by hand.
- **Preemption** (`RXS_PREEMPT`): during ZC-wait, header and data the tone
  stage keeps evaluating a challenger; one with 3 dB more tone-bin ENERGY
  aborts the decode and is committed instead. Load-bearing: the bar is energy
  restored through the block exponent (the contrast metric saturates); a live
  challenger region is carried into the search at `rearm` (gated on recency
  and the 64× bar); own data puts ~−8 dB into a challenger's tone bins, so a
  frame never preempts itself. A preempt aborts a burst walk. `test_stream`
  pins both directions.
- **Coloured-noise mode** (`RXS_WHITEN`): whitens by a learned log-domain
  noise shape and references the contrast to the reach band (scaled by
  `cfac`). It engages only on a tilted shape (median-based; on > 1 octave,
  off < 0.6), so white input runs the shipped detector bit for bit. Only
  NOISE teaches the shape: not while decoding, not away from the tracked
  background level (the TRUE level, log2(mantissa mean) − 2·exp), not after
  a strong window, not from a block with a bin 60 dB under or 18 dB over the
  rest; steps clipped to ±2 octaves. A notch add restarts fast learning; a
  mode switch blanks one tone window. Regression `test_stream` "coloured
  noise"; A/B with `-DRXS_WHITEN=0` on identical input, counting TONE
  COMMITS (STREAM_DEBUG), not failed headers.
- **Stationary-carrier excision**: the receivers find stationary carriers
  and notch them from the SAMPLES before the Hilbert (float `excise`; fixed
  `_find_tones` + `dsp.Notch`; C `rx_find_tones`/`rx_excise_analytic`;
  streaming `carrier_track` + ONE global `notch_bank_t`). Shared, measured
  definitions: ON = 2·pow > 3·mean; STATIONARY = ON in ≥ 85 % of blocks over
  the last EXTREME tone field (never a shorter history: a preamble train's
  comb bin is on 2/3 of the time); CANDIDATE = averaged ratio ≥ 2.5; NOT A
  CARRIER when a neighbour one subcarrier away is on half the time at ≥ 1/8
  of its ratio. The bank runs once per sample index (`g_notch_done`;
  `rxs_open` clears it — open every instance before the first push), releases
  at rejected < input/64 (`NOTCH_REL_DIV`) or < 4 LSB rms, and tracks the
  carrier (`NOTCH_SUB`) only while rejected > input/32. Adding a notch drops
  the search's pending region only if it is WEAK. The streaming finder judges
  from per-bin EWMAs (`ravg`) and re-reads the raw ring only for a passing
  candidate. A PREAMBLE BLOCK TEACHES THE FINDER NOTHING (`block_summary`):
  ≥ 1/2 of the band in one comb mask AND that mask's second-strongest tone ≥
  1/8 of it (`COMB_TONE2_DEN`). Replay a back-to-back failure with EXTREME
  alone (`interf_rx` keeps NORMAL active and hides it). Regressions:
  `test_rx` (phase word bit-exact), `test_stream` (engage/decode/release,
  "carrier between two bins", the 0.58-s back-to-back tilted-comb frame, the
  preamble over humped idle noise, the CW carrier 10 dB over an EXTREME
  frame).
- **Co-channel interference** (`experiments/interference.py`; table in
  docs/design-notes.md): against a stranger's preambles or frames the only
  margin is being the stronger signal (10 % PER at ISR −3..−5 dB); CW
  carriers are handled by excision; voice stays at −6..−10 dB. Before
  blaming a receiver change, A/B the captured audio through the old and new
  host receivers. The radio image needs `-DMAX_SYMS=280` and `g_wacc` in
  DTCM.
- **Receive gate** (`rxs_set_gate`/`rxs_carrier`; firmware `config rx_gate`,
  default ON; library default OFF): an idle receiver commits a tone peak
  only if carrier sense saw a carrier when its tone field began and still
  does. TIME-ALIGNED: the tick stamps one bit per 256 captured samples
  (`g_car_bits`, from `cs_carrier()`) and the receive loop pushes them with
  each chunk — never `cs_busy()`. `cs_carrier()` judges only where it can (FM
  mode, or a quiet input; otherwise the gate is open). The flag may rise
  GATE_LATE (0.3 s) late and flicker for GATE_HANG (0.5 s); a preamble ≥
  GATE_STRONG_X (512× thr²) passes without it (gate 1; gate 2 is strict, for
  tests). Only the search and the challenger are gated. On an SSB radio set
  `rx_gate 0`. Regressions: `test_stream` "receive gate", `cstest` 13-14.

### Link layer and station

- **Link-layer basics** (`link.py`, `station.py`; system test
  `experiments/simplex_session.py`): every 2-bit seq value is legitimate
  ("nothing received" is `last_rx_seq is None`); a reply timeout is a loss
  only on an idle channel; stations reply only to frames that carried data.
- **Station addressing** (docs/link.md "Addressing"). The `test_link`
  FRAME-HASH PIN ("unaddressed suites", now d3725efb / 815 frames) proves id
  0 = OFF is byte-identical: a station change that moves it changed
  unaddressed behaviour — deliberate or not, say which and record the cause
  in the full entry; add new tests AFTER the pin line. Destination = header
  CRC seed (`0xFF ^ key ^ h(dst)`, DATA/EXT_DATA/BCSTAT only); source = a
  1-byte payload prefix stripped once at the top of `station_on_decoded` and
  added by `st_data_encode`; every payload-size site adds `addr_bytes()`. The
  tx/rx addresses are process globals (`st_build` sets tx; a process running
  several stations sets `packets_set_rx_addr` before each receive). Per-peer
  fields ARE the active peer's link; the table (`st_link_t`) goes through
  `link_save`/`link_load` — a new per-peer field goes into st_link_t and
  BOTH functions. Switch only when `st_quiet` (13 terms, each pinned); a
  frame from another station while not quiet is dropped before it touches
  state. Transmit decisions use `q_ready`, never `qcount`. Expire a silent
  peer's partial only when another station wants the channel; a
  stop-and-wait partial POISONS; evict only after `ST_PEER_FORGET_S`; `brx`
  is per peer. Addressed: `max_tries` 0 means 8, a timeout behind others'
  traffic is not charged, only the AFC anchor issues frequency requests.
  Broadcast's reserved bits carry src<<12 and the ONE stats responder<<4.
  The receive strip buffer is a STACK array (as a static it overflowed AXI).
  Python twin: `_LINK_FIELDS` + `_link_fresh`; PHY adapters take `addr` per
  call; unaddressed experiments print identical output line for line.
- **Capability handshake** (`FLAG_CAPS` = flags 7): the record goes out only
  when BULK waits and nothing is in flight (`caps_probe_wanted`). An
  unanswered probe is a timeout charged to the ladder, except when other
  stations held the channel (addressing on, busy > reply air +
  `ST_BUSY_FORGIVE_S`: neither a try nor a loss); after `CAPS_TRIES` the peer
  is `unanswered` (status `peer_state` 1) until `CAPS_RETRY_S`. A record
  shorter than `CAPS_LEN` (11) is refused. No CAP_STREAM → never streamed to;
  CAP_STREAM is advertised from the `burst_stream` KNOB, never from
  `phy.receive_burst` (NULL by design in streaming receivers). Hand-driven
  unit tests set `caps_disabled`. The record carries `my_win_max` (byte 4)
  and `my_max_rung` (byte 9, ceiling + 1), enforced on BOTH ends: window =
  min(burst_window, BURST_STREAM_MAX, my_win_max, peer.win_max); every tx
  rung goes through `st_tx_rung()` and every request through
  `st_rx_request()` — never clamp inside ctl (it poisons offset learning). A
  config change with a known peer sets `caps_reply_due`. The CALLSIGN (bytes
  11-20) is sent ONLY while one is set (+10 s at EXTREME; unset is
  byte-identical), kept per peer in `st_caps_t`, and reported in
  `EVT_MSG_FROM` (17 bytes with every message). Python `station.py` does not
  mirror the handshake; `test_caps` is the twin.
- **Streamed burst windows** (`burst_stream`): packets stay byte-identical
  to per-frame fragments (bit 7 of the sub-header index byte is the only
  marker), so block 0 alone is the fallback; a stream carries only full-size
  fragments; the ack request rides on the FIRST block as well as the last.
  Every timeout of a streamed window is a strike. The streaming continuation
  (`rxs_continue_burst`) must know where to stop — the last block is "ack
  bit set AND not the stream's first block", plus a consecutive-failure
  bound; chasing unsent blocks makes the receiver deaf.
- **What engages burst ARQ**: `burst_window >= 2`; `burst_stream` alone does
  nothing. Both are ON in the radio firmware.
- **Streaming verdicts are per transfer** (`ST_SOFF_NOACK`/`TIMEOUT`/
  `BUILD`): the next transfer streams again; what a peer cannot do, it
  declares.
- **Burst window fixed at engage**: min(ceiling, buffer cap, fragment
  count), clipped by `BURST_WIN_MAX_AIR_S`. No dynamic resizing (tried and
  reverted: a fade means stop streaming, not stream less).
- **Stream air time from the builder** (`tx_burst_len`), never a model.
- **Reply timer** (`rto_*`): the reply's air time is computed exactly
  (`estimate_air_time`); only the overhead is smoothed (RFC 6298), learned
  PER MODE (`rto_srtt[mode]`, the slower of the exchange's two frames);
  Karn's rule (`rto_ambiguous`); a timeout doubles `rto_backoff`, and the
  **rto_backoff reset** happens on ANY clean exchange, not only a sampled
  one. `test_link` "rto per mode".
- **QoS payload caps on the whole frame**: `payload_cap`/`_payload_cap`
  return the full 27 bytes whenever `estimate_air_time(rung, 1) >= budget`
  (keep the twins in sync).
- **Pooled message storage** (`ST_POOL_SLOTS`): never zero `delivered_n` by
  hand (`station_delivered_reset`); free a slot exactly once and set its
  handle to −1 (`msg_release`); a multi-part submitter checks
  `station_pool_free` first. Python does not mirror it.
- **Window-aligned file parts**: consoles split at `peer_win_max * 200 -
  head`, so a part is whole 200-byte fragments (the streamer refuses short
  tails). The first bulk transfer to a stranger splits at window 8 — prime
  with a small bulk item when it matters.
- **Ack rung cap** (`ST_ACK_RUNG_MAX` = 7, Python `ACK_RUNG_MAX`): no-data
  acks, bitmap acks and CAPS records go at min(control rung, 7); data frames
  are uncapped. Don't raise it to "rung − 1"; rung 8 is a candidate not yet
  measured on the stand. `test_link` "ack cap", `retry_limit.py`.
- **Retransmission limit** (`ST_MAX_TRIES` 8, `config max_tries`, 0 =
  unlimited; Python `MAX_TRIES`): count TRANSMISSIONS, not timeouts
  (`pending.tries`, `btx.tries`; CAPS keeps `CAPS_TRIES`); `enforce_limit`
  runs in the timeout path and before every transmission. A drop sets
  `peer_lost` (`ST_LOST_TRIES` until the peer is heard). Hold-off from the
  2nd consecutive timeout: 1×, 2×, 3× `last_air_s`, no rng draw. A
  mid-message give-up SKIPS a seq (`seq_jump`) and the receiver drops both
  partials on any seq but last + 1 (`rx_seq_check`) — keep "+1" true
  everywhere; no CAPS frame while `legacy_partial()`. A burst taking over a
  legacy-started message resends from byte 0 — don't "fix" it by refusing to
  burst a started message. Abandoned burst ids go into `btx_poison`. Hosts
  see `EVT_LOG` "message dropped" and the status field `dropped`.
- **Every frame carries an ack**: `station_on_decoded` retires the pending
  fragment BEFORE dispatch (the CAPS, BURST_ACK and BURST_DATA branches
  return early).
- **Long interactive messages ride the burst engine** (`btx.prio`; > 27 B,
  engine free, nothing pending, control queue empty). Every burst path
  reads, releases, gives up and counts through `btx_msg()`; take the message
  before `burst_disengage` (it clears `prio`). While `prio`, the burst owns
  cur_prio and `prio_ahead()` decides what passes. A bulk burst on the air
  is not interrupted; `station_abort_bulk` leaves an interactive burst
  alone. `test_link` "interactive burst".
- **An engaged burst owns cur_bulk**: `poll_tx` never falls through to the
  legacy path for it. `btx.active && window_left == 0 && await_until < 0` →
  the unanswered-window probe at once (a try, not a ladder loss).
  `test_burst_unanswered_window`.
- **Burst state must not outlive its message**: disengage only through
  `burst_disengage()`; `msg_data()` returns NULL for a released slot and its
  readers check; `station_abort_bulk` clears `pending`. The engaged window
  is in `stats.last_burst_win`.
- **poll_tx's early-out gate must agree with its paths**: a flag that passes
  `if (!owes_ack && !station_has_traffic && !caps_kick && !caps_reply_due)`
  must be acted on or cleared, or an empty queue keys no-data frames
  forever; the message path refuses to transmit when nothing is owed.
  `test_caps_kick_orphan`.
- **Inbound-silence decay and the request as sent** (`ctl_rx_request` /
  `rx_request`): charged against `req_decay_t`, never recomputed from
  `last_rx_time` (`station_poll_tx` asks twice per frame — a getter that
  mutates state must be idempotent). A decode re-evaluates the request; a
  pause costs one rung, never two. The peer transmits at `ctl.req_sent` (set
  in `st_rx_request`, the only path to the wire) and `follow_rung` listens
  on that, never on `my_req`. Parity trace and `test_link` "request as
  sent".
- **LC word SNR code 0** = "no measurement" (`LC_SNR_NONE`, both twins);
  real reports clamp to 1..15 (−22..+6 dB); the peer-report cap applies only
  when the peer reported.
- **Broadcast default rung** goes through `station_tx_rung()` (operator
  ceiling and the peer's declared maximum), never `ctl_tx_rung()`.

### Broadcast

- **Broadcast on the boards** is a third walk (firmware `bc_open_group` /
  `bc_advance` over the streaming receiver, stepping with
  `rxs_continue_burst`), not `src/broadcast.c`'s `bc_receive`.
  * BCAST frames (typ 6) carry NO link-control word: `bc_advance` runs
    before `burst_advance` and `station_on_decoded`.
  * A walk holds the transmitter and pins its mode active (`g_bc_left`, in
    poll_tx's gate and `follow_rung`), with `BC_WALK_DEADLINE_MS` as the
    escape. One group is ONE keying; a receiver that heard broadcast within
    `BC_RX_HOLD_S` holds its transmitter. Group size is a power of two (SYNC
    carries log2), capped by air time (`bc_group_frames`).
  * PTT hold (`config bc_hold`, default ON): PTT stays keyed between groups
    on mid-rail silence fed by the MAIN LOOP (`tx_silence`), so the
    starved-DAC watchdog still works; released at the stream's end, an EOB,
    4 s idle, 40 s of carrier (`BC_HOLD_MAX_MS`, under every peer CS
    constant), or host gone.
  * Hold-and-probe runs in the FIRMWARE (`bc_poll_link`): no explicit rung
    and an idle or DECAYED link (`req_age_s` > 90) → held while probes raise
    the ladder, released at `BURST_MIN_RUNG`, dropped after 180 s. The probe
    is the caps exchange for a stranger (`caps_kick`, which must be in
    poll_tx's early-out gate). `-r` bypasses the hold; **a new bcast clears
    g_bc_waiting**.
  * The default rung is the peer's own request (`station_tx_rung()`); do NOT
    floor it. An explicit `-r` is honoured as given; `bc_cmd` logs the rung.
  * BROADCASTFILE streams chunks (UP_CMD_BCAST ptype bit 7 = more follows,
    bit 6 = continuation; both clear = one-shot). EOS only after the host
    said complete (`g_bc_complete`); only full groups are keyed while chunks
    arrive; an incomplete stream that is superseded or abandoned (30 s from
    the source RUNNING DRY, not from chunk gaps) is closed with a zero-length
    EOS; one start event per stream (`g_bc_evt_open`), and consoles reset
    their sink on each.
  * Loss accounting: a stream starts at seq 0, so a first lock at seq N is N
    lost; a group is lost WHOLE (a missed acquisition); the sender logs its
    total frame count at EOS.
  * BLOCK STATS (`CAP_BC_STATS`): ~45 s blocks, each ended by an EOB (a
    dataless single-frame SYNC group); the sender pauses for a BCSTAT reply
    and re-rungs. The receiver's desired rung comes from the stream's OWN SNR
    (ladder_sens_db + 2.5), and it stays silent if its reply would not fit
    (r < BURST_MIN_RUNG). A lossy block anchors on the receiver's last ask;
    > 40 % loss → the floor; no reply → down 2 rungs and 20 s blocks.
    Exchange rules: the sender listens on the mode it broadcasts in; the
    reply window arms when the EOB's carrier drops (~9.4 s); the reply goes
    at the NORMAL floor; every active rxs instance is toggled off/on after
    each own transmission; `g_bc_stat_wait` holds poll_tx in the window.
  * Host twins: `make bcrepro`, `bcsoak`, `bcfade`.

### Radio firmware and the boards

- **3328-byte messages and RAM placement** (`-DST_MSG_MAX=3328`,
  `-DBURST_STREAM_MAX=16`): `g_st` (63424 B) lives in SRAM4 (D3, slow, fine
  at frame cadence; zeroed by its own loop, `_ssram4bss` in
  startup_flash.c); `g_stream_blocks` joins the rings in D2 (~2 kB left).
  `UP_MAX_PAYLOAD` 3336 carries one message per USB frame.
- Image size: the radio image is 131696 B (text 131264 + data 432) in
  bank-1 sectors 0-1 (256 KB, `stm32h743_flash.ld`); `ab_flash` erases what
  the ELF covers, `backup-flash`/`restore-flash` handle sector 0 only.
  Measure with `arm-none-eabi-size`/`make armmeas`; the history is in
  "Callsign beacon (and the image-size history)".
- **L1 caches in flash images** (`cache_init`) are mandatory. A debugger
  does not see dirty lines — clean what is read over JTAG (`beacon_flush`);
  `vectors.c` cleans vector-table writes.
- **Linker section order**: in `stm32h743_flash.ld`, `.d2_bss`/`.dtcm_bss`
  come BEFORE `.bss`.
- **Vector table entries**: every IRQ enabled in the NVIC needs an entry in
  `startup_flash.c`'s `g_vectors`.
- **build() may return a length only**: `station_phy_t::build` may return a
  frame's length without rendering it; the firmware streams the frame from a
  generator into a DAC FIFO (pre-fill it before keying). **tx_short**:
  `g_tx_pulled` is checked against `g_tx_total` at key-down; the FIFO
  arithmetic lives in ONE `tx_fill()`.
- **Capture FIFO sizing**: by the receiver's worst blocking burst (2283 ms
  end-of-frame commit; 65536 samples), not its average. Check `cap_overruns`
  and `push_ms_max` in the beacon.
- **One receiver per mode, muted**: the firmware opens all three and mutes
  the unneeded ones (`rxs_set_active`); a muted instance still consumes
  every sample (the raw ring is shared, indexed by each instance's abs_n);
  unmuting rearms.
- **Active modes follow the negotiated rung** (`follow_rung`):
  `ladder_mode(ctl.req_sent)`, plus EXTREME always, plus the mode last
  decoded. Every rung the sender picks on its own (decay, 2-loss drop,
  peer-report cap, class margin) goes through `hearable` (`link.c`; twin
  `link.py` `_hearable`): the lowest rung of the requested mode, EXTREME only
  when the controller says 0.
- **Streamed bursts across two boards** decode via `burst_advance` +
  `rxs_continue_burst` (`phy.receive_burst` stays NULL). `rx_stream.c`
  refuses a header whose block exceeds `MAX_SYMS`/`MAX_LLRS` (type −2); the
  radio build uses `MAX_LLRS` 4416 with `g_d64` in DTCM. A receiver whose
  walk expects more blocks (`g_burst_left`) HOLDS its transmitter, 15 s
  deadline. Host repro: `make burstrepro`.
- **Carrier sense on live samples**: accumulated in the 12 kHz tick and
  published as one 32-bit store, never from the pushed stream (it runs
  seconds behind).
- **LED (PA1)**, active-low (LQFP100: PH2..PH15 do not exist; PA0 floats):
  10 Hz transmitting, 2 Hz receiving, solid with a host attached, dark.
  `led_tick()` reads `g_cs_busy_seen` — never add a second `cs_busy()`
  caller (its floor tracker is per call site). `make run-led` finds pins.
- **PTT (PB14)**, active-high, keyed for EVERY transmission: `tx_begin()`
  (which calls `ptt_arm()` before the pre-fill) → `tx_fill(0)` →
  `tx_key_up()`; the drain site calls `ptt_key_down()`. The ISR serves the
  lead as mid-rail without consuming the FIFO. Boot `ptt_lead`/`ptt_tail`
  400/0 ms. Keep both releases for a stopped firmware (the ISR cuts after
  1 s of starved DAC; Default_Handler calls `fault_safe_state()`). A tail is
  safe only if the peer's lead covers it; the lead must cover the
  receiver's squelch opening.
- **Receive input** (`config rx_input`): 1 = PA0, the radio (boot default;
  `DEF_RX_INPUT`/`DEF_PTT_LEAD_MS`/`DEF_MIC_GAIN_DB` are `radio.conf`'s);
  0 = PA6, the debug wire (`demoapp/wire.conf`). Switch SQR1 only with
  ADSTART clear. `beacon_t` is append-only and `radio_beacon.py`'s FIELDS
  mirror it (no version tags).
- **MIC output, mic_boost, mic_gain, chirp**: DAC ch2 (PA5) is written with
  ch1 in ONE `DHR12RD` store (`DAC_OUT`) at every site; PA3 (the attenuator
  leg) is open-drain, driven LOW before it becomes an output; `mic_gain`
  scales ch2 only, in the tick, by a Q15 factor from the main loop (no
  libm); `config chirp` is a second TX source read only through
  `tx_src_live/pull/close`, and `g_tx_is_test` keeps it away from
  `station_on_tx_end`. PA2 is not a DAC pin.
- **Receive state** (`rx_state_tick`): IDLE (receivers muted, transmitter
  held) unless a host is attached = a command within `RX_HOST_GONE_MS`
  (10 s) and no goodbye. Every host program pings at 1 Hz. Leaving RECEIVING
  resets the transfers (`station_drop_traffic`, broadcast state, walks) and
  CUTS a frame on the air (`g_tx_cut`); the link identity (seq, ladder, peer
  record) is kept. `test_link` "drop traffic".
- **Idle DAC parked at mid-rail** after every transmission. The signature of
  a park fault: the peer's cs nearly constant while frames still decode.
- **RAM benches and the cached vector table**: `vectors_set` /
  `vectors_install` clean by MVA (`vect_flush`); `vectors_irq_enable` clears
  ICPR before ISER.
- **TIM6 cannot measure the sample-rate offset** (each board's clocks come
  off one PLL): measure it on the air from decoded frame spacing.
- **Receive audio tap** (`audtap.c`, `host/audio_tap.py`): reads `g_cap`
  through its OWN index (never moves `g_cap_r`, never fed from the receive
  path); records a SEAM wherever tick − index changes; stages a frame only
  while the USB ring keeps room for an `EVT_MESSAGE` plus a status
  (`TAP_ROOM` assert). Host side: one reader thread per board, ~1 s
  timeouts. `test_tap`.
- **Die temperature** on ADC3 (VSENSE = ADC3_INP18): `adc_init()` owns the
  common ADCSEL, so call `temp_init()` after it; one conversion a second
  from the main loop; the calibration words were read off these boards and
  `temp_init` refuses an implausible pair. ±2 °C: a die temperature, not a
  load meter.
- **Channel debug mode** (`chanimp.c`, `chan_snr`/`chan_fade`/`chan_delay`):
  impairs own TX samples into the DAC FIFO; integer, saturating; `tx_fill`
  flushes the fading tail after the generator runs dry (not counted in
  `g_tx_pulled`); `chanimp_start` at every key-up (three sites). Off by
  default.
- **Third-party submodules** (TinyUSB, cmsis_device_h7, CMSIS_5 under
  `cport/third_party/`, shallow, not in a plain clone; `make -C cport
  deps`): every firmware target depends on `check-deps`, which tests for a
  real header. `radiofw` is the only firmware.
- **Callsign beacon (and the image-size history)**: the article's Beacon
  packet (typ 0, 90 bits + CRC-8) as station identification. Receivers pick
  the data CRC by the HEADER's type (`pkt_check_crc`, all four receive
  sites); a typ-0 header with another `len` is refused. Public on transmit
  (key 0). Dispatched FIRST on receive (firmware ahead of
  BCSTAT/bc_advance/burst_advance; `app.c` ahead of the burst-marker test);
  never sets `g_last_rx_mode`. Keys only when `!station_owes_or_awaits()`,
  on top of the channel, walk and stats gates; `g_tx_is_id` keeps its end
  from `station_on_tx_end` and `ident_note_tx`, and every other keying calls
  `ident_note_tx`. Any buffer handed to `phy_build_stream` must outlive the
  transmission (`g_ident_bits` is file-scope). Say "ident" in firmware code,
  never "beacon" (`g_beacon` is the JTAG record). The CHANNEL BYTE (status
  30): bit 7 VALID; 0 = not reported, never idle.

### Carrier sense

- **csense.c and the reliability gate**: carrier sense is shared,
  host-tested code; `make cstest` replays every measured field failure, and
  `make robust` = cstest + the input-abuse decode matrix. **DC-blind front
  end**: every ADC sample goes through `dcblock.h` before the capture FIFO
  and carrier sense.
- **Time constants exceed the longest frame** (boards: `CS_REBASE_S` 300):
  `poll_tx` disengages a burst whose next fragment would exceed
  `BURST_FRAG_MAX_AIR_S` (45 s) at the current rung; `burst_send_stream`
  refuses a stream over `BURST_WIN_MAX_AIR_S`.
- **Warm-up gate** on producer AND consumer: `channel_busy()` returns idle
  and leaves the floor alone until `g_ms >= 1000`.
- **Floor climb per 40 ms window**, not per call.
- **FM noise squelch** (an open-squelch FM radio is loudest when idle): busy
  = the HF above the voice band (elliptic high-pass from 3.6 kHz, 85 ms
  average) QUIETED 5 dB under the learned hiss for 80 ms; release at 3 dB; a
  quieting held 90 s is rebased. The floor is the converter's noise: keep
  its climb multiplicative and SLOW (2× per 6 h). The hiss is learned only
  from windows 18 dB over the floor and, after acquisition, within 3 dB of
  the current hiss (`CS_HF_LEARN`) — never from a carrier's windows. FM mode
  goes on after ~10 s of hiss, off after ~3 min without. Otherwise the energy
  detector decides. `cstest` 7-14.
- **demoapp energy carrier sense**: the floor drops at once and climbs
  slowly; `CS_REBASE_S` (60 s, above the longest frame) bounds a frozen
  BUSY.

### USB protocol and host programs

- **Framing with CRC; never cancel a bulk IN transfer**: `UP_PROTO_VER` 2,
  CRC-16/CCITT-FALSE over type, len and payload (`up_crc16`; Python
  `binascii.crc_hqx(.., 0xFFFF)`); a bad CRC slips ONE byte, never the
  declared length; size frame buffers with `UP_FRAME_LEN(n)`; hosts open only
  interface protocol 2; both suites pin the goodbye `A5 5A 07 00 00 0C 49`.
  Readers never cancel a transfer that may hold data: the C reader keeps 16
  one-packet transfers queued with no timeout (`OFDM_USB_SYNC_READ=1` = the
  old reader, for A/B); the Python reader is a thread, one packet per
  transfer at `READER_TIMEOUT_MS` 3000, backpressure past `RX_QUEUE_MAX`,
  never a drop. Test with `usb_soak` at 5 ms (a clean transfer proves
  nothing).
- **Sizes in two languages**: `UP_MAX_PAYLOAD` (`usb_proto.h`) and
  `MAX_PAYLOAD` (`host/ofdm_modem.py`) move together, as do `USB_MSG_CAP`
  (`app.c`) and `ST_MSG_MAX`; a mismatch fails silently.
- **Status buffers from UP_STATUS_LEN** (69), never a literal; decoders
  refuse a shorter status and read a longer one as far as they know
  (`test_usb.c` pins both sides). `UP_TEMP_NONE` stays (the emulator has no
  sensor).
- **Host write timeouts** are 5000 ms (> the 2283 ms worst blocking
  receive); only the C side retries, and only a timeout that moved zero
  bytes.
- **CMD_DISCONNECT** (0x07) is the host's goodbye: it drops "host attached"
  at once and changes nothing else; the firmware checks disconnects AFTER
  commands.
- **Reading the serial string**: retry (10 × 300 ms) and clear pyusb's
  cached `dev._langids` on each retry (`host/_read_serial`, `usb_host.c`;
  `host/test_modem.py`).
- **Bulk delivery report and chat marks** (status bytes 49-68;
  `msgs_acked[3]`/`msgs_dropped[3]`): a message is counted once, when the
  peer holds ALL of it, on both paths, and every give-up is counted; the
  counters wrap at 2^16 (hosts take differences). Hosts map them FIFO onto
  what they submitted, so a retire site that does not count (or counts
  twice) misattributes every later part — `test_link` "delivery". The
  console marks chat lines ◷ ↑ ✓ ✗ (`mq_*`); plain mode prints nothing new.
- **KISS stays a host program** (`host/kiss_bridge.py`): its air-time table
  is generated from `estimate_air_time` and asserted never optimistic
  (`host/test_kiss.py`); don't import the model in the bridge (it must start
  wherever pyusb is). Frames are admitted by air time; connected-mode AX.25
  is unsupported.

### Consoles and demoapp

- **Full-screen console** (`demoapp/tui.c`, ncursesw) engages only when
  stdin AND stdout are TTYs; piped or `--plain` output must stay
  byte-identical (scripts parse it).
  * Tag event/debug/notice prints with `tprintf(TUI_*, ...)` (an untagged
    line lands in the chat as a command reply); chat goes through `tui_msg`,
    with the plain `printf` in the else branch.
  * Peer text reaches the screen only through `to_wcs`'s sanitising.
  * Status lines must not call `channel_busy()`.
  * USB attach sends ONE config query and swallows its reply
    (`g_cfg_quiet`).
  * Status markup is `"\001x"` (OCTAL), never `"\x01x"`.
  * `LC_CTYPE` only, never `LC_ALL`.
  * `select()` and `usbh_read`/`usbh_write` treat EINTR as harmless
    (SIGWINCH).
  * The input is multi-line: `usb_command` takes `rest` with
    `strtok(0, "")`; `tui_msg` breaks rows at newlines (`to_wcs_nl`);
    `tui_line` buffers are `TUI_INPUT_MAX + 1`; the app reports
    `tui_input_limit` on every pass.
  * Pastes are bracketed (ESC[?2004h; off in `tui_shutdown` and
    `on_fatal`); a large paste is ONE input character (PH0 U+E000 + slot).
  * The layout follows the terminal on every draw: a status VALUE must not
    contain two spaces (a field break); long file names go through
    `short_name()` (unchanged in plain mode); `scroll` counts rows at
    `chat_w`.
  * Verify in a real pty with a terminal emulator (pyte, with CSI S/T
    added), not by reading the code.
- **File transfers: DEFLATE and envelopes**: a file is DEFLATEd whole before
  splitting (magic 0x04; 0x03 raw; 16-bit LE part index and count);
  compression lives in the app, not `cport/`. An envelope change moves both
  consoles and `test_board_console.py` together.
- **demoapp time scale**: at `--time-scale 25` an 8-core host lets the two
  stations' clocks drift apart (every timeout on one station). Drop the time
  scale before debugging a timeout.
- **sdr_driver.py**: `--tx-ref` must map the audio peak to the DAC full
  scale (lower clips at the int8 rail); time scale ~2× at most;
  `--selftest`/`--loopback` need no hardware.

### Testing

- **make sanitize-ship** runs the suites at the shipping geometries (3328
  radio, 4096 demoapp) as well as 256: ASan only sees an underflow that
  leaves the object, and a sanitizer only sees the paths a test walks.

## Deviations from the article

The intentional ones (normalized ZC detection metric, tone-contrast Newman
metric, preamble gain, Wiener estimator model) are listed in
docs/design-notes.md "Known deviations" — keep that list updated (the root
README carries a four-line summary of it).
