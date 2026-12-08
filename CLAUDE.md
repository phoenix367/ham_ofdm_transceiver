# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

A Python reproduction of the amateur-radio OFDM PHY layer from
https://habr.com/ru/articles/1070804/ (audio-band OFDM over SSB): modem,
FEC, packet framing, air-channel simulator, and the article's BER/PER results.
Pure NumPy/SciPy, no build step, no packaging.

## Commands

Everything runs through the local venv (`./venv/bin/python`); install deps with
`./venv/bin/pip install -r requirements.txt -c constraints.txt`.

- `./bootstrap.sh [--firmware] [--report] [--check] [--hw] [--steps ...]`
  -- a shell in the BUILD CONTAINER (docker/, Ubuntu 24.04; the checkout
  mounted at its own path, your uid and groups): builds the image if
  missing, builds the checkout in it (deps,build; `--check` adds every C
  suite + the article checks), opens bash. Every terminal that runs it
  joins the SAME container (`docker/run.sh --session`: one /tmp, so the
  demo's driver and consoles meet); the last shell out removes it.
  `--native` sets up the host instead (apt packages, `./venv` pinned by
  `constraints.txt`, build, check). `docker/run.sh [--hw] [--report]
  CMD` runs one command in a container of its own. USB (/dev/bus/usb,
  bind-mounted so a re-enumerated board appears, cgroup rule c 189) is
  passed by default on Linux hosts, so the consoles reach the boards;
  `--hw` = all of /dev + host network (probe, flashing). The image has
  /tmp/.hushlogin: bash.bashrc's sudo hint runs `groups`, which warns
  about every host gid the image cannot name. Invariants: the apt
  package lists live ONLY in `bootstrap.sh` (the Dockerfile runs it with
  `--native` -- without it the script would try to start a container
  inside the image build); the container's venv is `/opt/venv`, named by
  `OFDM_VENV`, which `cport/Makefile` reads for `gen_vectors.py` -- a host
  `./venv` was built against the host's Python and must not be used in
  there, so inside it is `python ...` where the commands below say
  `./venv/bin/python`. Build outputs belong to the system that built
  them: the build step rebuilds `cport/build`/`demoapp/build` when their
  program does not load (`ldd`), since make sees a host-built binary as up
  to date. `constraints.txt` is the pip freeze the golden vectors were
  validated with: regenerating them under it must be byte-identical (it
  was, on a fresh clone and in the image); a version bump is a change to
  check that way, not a free upgrade. The image builds the radio firmware
  byte-identical to the host's (same packaged arm-none-eabi), and the
  `report` image (mermaid-cli pinned at 11.12.0) re-renders every
  committed diagram byte-identical. Both scripts run under macOS's bash
  3.2 (tested in `bash:3.2`): no empty `"${arr[@]}"` under `set -u`.

- `./venv/bin/python experiments/verify_article.py` — the test suite: 44 bit-exact
  checks against worked examples from the article (CRCs, Base38/QTH, conv-code
  outputs, scrambler/interleaver sequences). Run after any change to `ofdm_phy/`.
- `./venv/bin/python experiments/smoke_e2e.py` — end-to-end TX→channel→RX sanity
  (15 cases incl. CFO, modes, STF, broadcast and the −6 dB article channel).
- `./venv/bin/python experiments/ber_per_simulation.py [--trials N]` — the main
  result (Figures 23-24), multiprocess sweep; ~2 min at 120 trials on 8 cores.
  Use `--trials 10` as a quick regression check of the whole chain.
- `./venv/bin/python experiments/ota_demo.py` — multi-packet stream decode demo.
- `./venv/bin/python experiments/interleaver_ab.py [--trials N]` — the
  spreading interleaver (header ver 3) against the article's transpose,
  paired, on the article channel and a dead-carrier arm (~1 min at 400).
- `./venv/bin/python experiments/retry_limit.py` — the Python station's
  retransmission limit, hold-off and give-up sequence jump over a
  pass-through PHY (1 s; twin of the C `test_link.c` cases).
- `./venv/bin/python experiments/station_addressing.py [--quick]` — the
  Python station's addressing (switching, busy drops, stale partials,
  the peer table, the header seed on both PHYs) over a pass-through PHY
  that keeps the real header CRC, plus three stations over the float
  PHY (~20 s; `--quick` skips the last; twin of `test_link.c`
  "addressing").
- `./venv/bin/python experiments/stream_mode.py [--trials N]` — streamed
  bursts vs per-frame preambles (delivery, goodput, fitted dB cost).
- `./venv/bin/python experiments/interference.py [--trials N] [--quick]` —
  co-channel interference sweep (stranger's preamble train / frames /
  SSB voice / CW carrier vs ISR) on the float receiver and on the C
  streaming receiver (`make -C cport interfrx` builds its harness);
  ~22 min at 60 frames/point, `--quick` is a 1-minute regression check.
- `./venv/bin/python host/board_bench.py [--quick] [--voice-start]
  [--scenarios a,b,...]` — the two-board INTEGRATION BENCHMARK: drives
  both boards of the stand through warm-up, messages (each way and
  bidirectional), bulk, files (each way, both at once, with chat during
  the transfer), text and file broadcasts (with a reply queued during
  one), push-to-talk speech each way over the webvoice server, and a
  stale-link recovery; ~17 min for the reference record
  (`results/board_bench.json` / `.md`), ~5 min with `--quick`. Needs both
  boards and no other console holding them; speech needs
  `--voice-start` (spawns the server from the lscodec venv) or a
  running server (`--voice-url`, in which case speech runs last and
  keeps the boards). `--merge` re-runs a subset into the record.
- `cd cport && ../venv/bin/python bench/flash_boards.py [--boards b,a]
  [--check] [--selftest]` -- flash the radio firmware WATCHED (skill
  `flash-boards`): pre-flight (no console/bench/voice server holding the
  boards, one OpenOCD, a bridge PROVEN by a beacon read -- `make bridge`
  only checks the port is listening, and a wedged bridge sat a bare
  flash at 0 s CPU for 21 min), a progress line every 15 s, a stall
  (< 0.2 s OpenOCD CPU in 60 s) or 600 s timeout kills it, restarts the
  bridge and retries; a board passes only on its own "flashed and
  reset" line AND a post-flash uptime proving it reset. ~4 min a board.
- `./venv/bin/python host/audio_tap.py -s A=SERIAL -s B=SERIAL -t 60
  -o PREFIX [--send B --count 3]` -- record what each board HEARS over
  USB (the receive audio tap, `config audio_tap`): one time-aligned
  12 kHz WAV per board, silence where it was not listening, plus a JSON
  of gaps and board events. Needs the radio firmware. It holds the
  boards' USB, so traffic goes through `--send`.
- `./venv/bin/python host/msg_stress.py [--count N] [--seed S] [--target
  peer|own|both] [--ceiling R] [--tap PREFIX] [--json PATH]` -- the
  two-board MESSAGE STRESS test: each station submits N short messages
  at random intervals, each one INSIDE a frame already on the air --
  the peer's (it rides on the reply) or its own ACK, sent with nothing of
  its own pending (it goes out back to back, the exchange the EXTREME
  receiver once lost to its own carrier finder). Frames are seen as the
  board's tx counter rising and bounded by the rung's shortest frame;
  the summary counts the back-to-back keyings. PASS = every message delivered
  byte-identical, in order, once, none dropped; timeouts and
  retransmissions are reported, and `--strict` fails on them too -- use
  it for a receiver change, because ARQ recovers a lost frame and the
  plain verdict cannot see one (the 2026-12-02 receiver loses 3 of 15
  frames on seed 2's recordings and would still "deliver"). Default rung
  ceiling 0 (EXTREME, ~7 min for 6 each way); restores the full ladder
  after. Needs both boards and no console holding them.
- `./venv/bin/python tools/baofeng/band_response.py RX_PREFIX_BOARD --f1 100
  --f2 4500 --ms 8000 --lead-ms 1500 -o PNG` -- the END-TO-END radio path
  (board -> Baofeng -> Baofeng -> board) from a test chirp recorded with
  `host/audio_tap.py --at A:0.3:chirp_lo=100 --at A:0.3:chirp_hi=4500
  --at A:1:chirp=8000`: amplitude, group delay, harmonics, noise under the
  carrier, and every placement of the 23-subcarrier band ranked (what
  moved the system band). `tap_spectrogram.py PREFIX` draws a recording's
  spectrograms; `carrier_snr.py PREFIX_BOARD` gives each recorded frame's
  per-subcarrier SNR from the float demodulator.
- `./venv/bin/python tools/baofeng/chirp_measure.py -o FILE` /
  `mic_sweep.py --dir DIR` / `reply_decode.py FILE` — the RADIO stand
  (board1 keys a Baofeng, a HackRF is the far end; they transmit on
  479.975 MHz): channel linearity from the board's test chirp, the
  mic-level sweep with real frames, and off-air decoding with the
  boards' C receiver. Wiring, settings and results: `docs/radio.md`.
- `./venv/bin/python experiments/fec_comparison.py`,
  `experiments/viterbi_recal.py`, `experiments/ldpc_recal.py`,
  `experiments/llr_shape.py`, `experiments/extreme_recal.py`,
  `experiments/qam16_recal.py`
  (all take `[--trials N]`) — reproduction
  entry points for the report's calibration figures (300
  trials/point reference;
  JSON record beside each PNG; non-default trial counts get suffixed
  filenames so smoke runs can't clobber the reference).
  `experiments/figures.py` has per-figure flags for the other report
  figures (`--llr-shape-only`, `--viterbi-recal-only`, etc.).

There is no linter configured. Scripts in `experiments/` insert the repo root
into `sys.path` themselves.

Full architecture documentation with mermaid diagrams lives in `docs/`
(index: `docs/README.md`) — keep it in sync when changing layer behavior.

## Architecture

Signal path (`ofdm_phy/`): `packets` (Header/Beacon/Data + CRC) → `coding`
(rate-1/3 conv. code K=7, punctured to 1/2·2/3·3/4, soft Viterbi) →
`interleaver` → `scrambler` → `ofdm` (mapper, pilots, CP, 4× tiling, preambles,
channel est., MMSE, LLRs) → `papr` clip-and-filter. `transceiver.Transceiver`
glues the whole chain (`build_frame` / `demod_frame`); `channel.simulate_channel`
is the impairment model. Class hierarchy in `ofdm.py`: `OFDMModem` →
`TiledOFDMModem` (4× repeat + phase-drift polyfit) → `FullOFDMModem` (Newman
tone preamble + two-stage detection).

Cross-module invariants that are easy to break:

- **NO BACKWARD COMPATIBILITY between builds of this project**
  (2026-12-09). Every board and every host program is built from one
  tree and updated together, so nothing tolerates an OLDER build: one
  USB framing (`UP_PROTO_VER` 2, CRC always), status and INFO decoded
  only at full length (69 / 26 bytes), `EVT_MSG_FROM` always 17 bytes,
  file envelopes 0x03/0x04 only, capability records >= `CAPS_LEN`, no
  JTAG beacon field tags, every station frame at header ver 3, no
  "legacy peer" verdict. Consequence: FLASH BOTH BOARDS AND REBUILD THE
  CONSOLES TOGETHER -- a console from this tree refuses an older
  board's status frames. What stays, because it is not version
  compatibility: the ARTICLE's formats (header ver 1, the transpose,
  the 90-bit Beacon, CRCs, net key 0 -- every C receiver decodes ver
  1-3, and the golden vectors are ver 1); real runtime states (a lost
  or unanswered record, a fade forging NOACK, a peer that declares no
  streaming, the emulator's missing sensor/channel/transmitter caps,
  "no status yet"); FORWARD tolerance (longer payloads read as far as
  known, unknown types and keys ignored -- it costs nothing and keeps
  experiments cheap); debug A/B switches (`OFDM_USB_SYNC_READ`,
  `ZC_ANCHOR_LEGACY`); and "legacy" as the name of the stop-and-wait
  path (`legacy_partial`, `assembly[0]`). Retired numbers are never
  reused: INFO caps bit 5 (`UP_CAP_ADDR`), record bit 6 (`CAP_IL2`),
  envelope magics 0x01/0x02. Do not add version shims back: when a
  format changes, change every side in the same commit.
- **LLR sign convention: positive = logical 1** (matches BPSK map bit1→+1).
  The Viterbi `EXPECTED_SYMS` (+1 ⇔ bit 1), `descramble` (sign flip), and hard
  decisions (`llr > 0`) all assume it. The article's prose claims the opposite
  of its own code; do not "fix" this back.
- TX applies interleave **then** scramble; RX must descramble **then**
  deinterleave (see `_encode_block`/`_decode_block`).
- FEC-coded blocks are zero-padded to whole OFDM symbols **before**
  interleaving; RX crops to `codec.calc_cc_elements(bits_count)` after
  deinterleaving.
- The header is always BPSK + rate 1/3 (6 tiled symbols = 93 coded bits); the
  header's `mod`/`spd`/`len` fields drive the data-block demod.
- Preamble bins are deliberately scaled (×2 ZC, ×√5.75 tones) to equalize
  per-sample power with data symbols — detection sensitivity depends on it.
- The composite detector calls `detect_zc_preamble(..., max_cfo=0)` on
  purpose: widening the ZC frequency scan re-introduces the ZC time-frequency
  ambiguity and costs ~1 dB of sensitivity at low SNR.
- `STFOFDMModem` is an equivalent-performance preamble variant (tones every
  8 bins, delay-and-correlate CFO); tone bins in any comb variant must share a
  common divisor d so the tone block is periodic with `fft_bins/d` samples —
  the residual-CFO lag must be a multiple of that period or the estimate
  decoheres. `FullOFDMModem` (article-faithful) stays the default.
- `ofdm_phy/fixed/` is the integer-only RTL reference model
  (`experiments/fixed_point.py` validates it against the float model — run it
  after touching either side). Its invariants: CFO is a 32-bit
  phase-increment word everywhere (`hz_to_phase_word` only at boundaries);
  the FFT carries 1/N scaling (per-stage >>1) and BFP exponents must be
  tracked through every energy/LLR comparison (scale ∝ 2^(2·exp)); the ZC
  metric's Q-scaling accounts for the two /2^15 factors from the Q15 kernel;
  the Hilbert FIR taps are negated vs scipy's remez convention. NORMAL-mode
  fixed detection uses a 256-point FFT (not 128) by design. The integer SNR
  estimator (`last_stats.snr_db`, feeds link adaptation via `FixedPHY`)
  gain-weights symbol rows by mean |LLR| — equal-weight pooling counts QSB
  fading as noise (measured 5–15 dB pessimistic on EXTREME frames) and
  stalls the rate ladder; its −7.2 dB calibration constant is measured, not
  derived. On top of that raw estimate sits a per-(mode, modulation)
  OUTPUT MAP (`FixedReceiver.SNR_MAP` in `fixed/rx.py`, emitted into
  `rom_modes.h` by gen_vectors.py, applied by `rxd_snr_map` in both C
  receive paths): the raw estimate rails at a per-combo ceiling (LLRs
  saturate, then the tile_db subtraction spreads the ceilings up to
  12 dB apart), so EXTREME frames read +0.5 dB on a wire NORMAL frames
  read at +12 dB, and every EXTREME decode cratered the peer's filtered
  SNR and whipsawed the ladder (measured: rung 10 -> 0 -> 8 with zero
  losses). The map is measured (est_fixed, est_float) pairs over
  simulate_channel's own nominal convention, so the integer twin now
  reports what the FLOAT estimator -- the reference the ladder was
  system-tested against -- reads on the same waveform; post-map the
  twins agree to ~0.3 dB across the grid and `fixed_point.py` asserts
  that parity at −7/0/+15 (the old "estimate ≈ nominal" check described
  the pre-map contract and is gone). Recalibrate by re-running the
  sweep if the estimator or the channel model changes. The frequency search (fixed: first symbol via `COARSE_GATE_Q4`;
  float: every symbol via `TiledOFDMModem.COARSE_GATE`) is two-stage behind
  a measured contrast gate; don't remove the full-grid fallback — the
  quarter-length coarse argmax alone costs ~0.5 dB at the EXTREME edge
  (A/B: `experiments/coarse_search_ab.py`, parity-asserted).
- Streaming (`build_stream`/`demod_stream`, `stream_layout`) amortizes the
  per-frame preamble+header over a burst. Invariants: every block must have
  the same packet type, size, mod and rate (one header describes all — the
  builder asserts it); the block COUNT is not in the waveform (the link layer
  signals it, or `n_blocks=None` decodes to the end of the samples); the ZC
  resync calls `detect_zc_preamble(..., max_cfo=0)` for the same reason the
  composite detector does, and a lock outside the ±`win` plausibility window
  must be discarded or a spurious correlation walks the stream off its grid.
  The resync is NOT what keeps the stream coherent (open-loop 24 s streams
  decode identically) — it is there for sample-clock drift and mid-burst
  re-entry. Costs 0.08 dB at NORMAL for 1.73x (measured, 6000 blocks/point)
  and ~0.35 dB at EXTREME for 1.21x (200 blocks/point); use it at NORMAL
  rungs, not at EXTREME. Three twins to keep in sync: float
  (`transceiver.py`), fixed (`fixed/tx.py` `build_stream`, `fixed/rx.py`
  `receive_stream`) and C (`tx_build_burst`/`rxd_receive_burst`, golden
  `TX_BURST_*` vectors). Conv-FEC only. The clip threshold is a
  WHOLE-waveform RMS, so a burst is not the concatenation of separately
  built frames — a 1-block burst with no resync is bit-identical to a
  frame, and both test suites assert it. In C the resync window buffer is
  sized for ROBUST on purpose (EXTREME would cost 164 kB of the 453 kB
  budget); an EXTREME burst resyncs open loop and `n_resync_out` shows it.
- Streamed burst windows (`station.c`, `burst_stream = 1`) put a whole
  selective-repeat window in one transmission. Invariants: the packets
  stay byte-identical to per-frame fragments (bit 7 of the sub-header
  index byte is the only marker), so a receiver whose walk fails after
  block 0 still holds block 0 — that property IS the fallback; a stream
  carries only full-size fragments, because the receiver derives the
  message length from the last fragment's own length (`brx.last_len`);
  the ack request rides on the FIRST block as well as the last, so a
  walk that fails after block 0 (or loses the last block) still gets a
  bitmap back and the sender falls back by bitmap (`ST_SOFF_NOACK`)
  instead of by timeout. Every timeout of a streamed
  window is a strike even the forgiven first one — forgiveness is about
  not poisoning the rate controller, not about the evidence. Two
  receivers continue a burst differently: `rxd_receive_burst` re-runs the
  recording and re-locks each ZC; `rxs_continue_burst` (streaming, what
  `demoapp/app.c` uses) steps over the ZC without re-locking. The
  streaming continuation MUST know where to stop — while stepping through
  blocks the receiver is not running the preamble detector, so chasing
  blocks that were never sent makes it deaf for one block-time each (a
  measured ~12 s hole that ate the peer's next burst and produced an
  endless retransmit loop). The stop signal is the ack-request bit on the
  burst's last block, "set AND not the first block of this stream"
  (the first carries it too, for walks that fail), plus a
  consecutive-failure bound for when that last block is itself lost.
- The CAPABILITY HANDSHAKE (`station.c` `FLAG_CAPS` = flags 7, the third
  impossible combination) declares what a peer can do instead of
  discovering it by failing. Invariants: the record goes out only when
  BULK is waiting and nothing is in flight (`caps_probe_wanted`); an
  unanswered probe is a TIMEOUT like any frame's, charged to the rate
  controller (every station answers a record, so the silence is the
  channel's) -- forgiven only by the busy rule below -- and after
  `CAPS_TRIES` the peer is `unanswered` (status `peer_state` 1) and the
  defaults apply until `CAPS_RETRY_S`, which is what ends a probe loop
  on a dead link. Until 2026-12-09 the probe was forgiven and the
  verdict was "legacy peer": that was compatibility with builds that
  predate the handshake, removed with the rest (see NO BACKWARD
  COMPATIBILITY). A record shorter than `CAPS_LEN` (11) is refused. A
  peer whose record lacks CAP_STREAM is never streamed to (the engage
  test reads the record; nothing is remembered). `CAP_STREAM` is advertised
  from the `burst_stream` KNOB, never from `phy.receive_burst`: the
  streaming receivers (demoapp, firmware) leave that hook NULL by
  design and the first version masked on it -- smoke test went 5 -> 29
  frames, every window per-frame against a peer that streams fine.
  Unit tests that drive one station by hand set `caps_disabled` (they
  expect the first frame to be theirs, not a probe). The Python
  `station.py` does NOT mirror this (it never mirrored burst ARQ
  either); `test_link.c` `test_caps` is the twin. The record also
  carries two OPERATOR knobs -- `my_win_max` (byte 4, `config win_max`,
  UP_CFG key 8) and `my_max_rung` (byte 9 as ceiling+1 so 0 stays
  "unspecified"; `config rung_ceiling`, key 1, which was documented
  since the first protocol rev and implemented NOWHERE until this) --
  and both are enforced on BOTH ends: the window at engage is
  min(burst_window, BURST_STREAM_MAX, my_win_max, peer.win_max), and
  every tx-rung decision goes through `st_tx_rung()` = controller
  clamped by my_max_rung and the peer's declared ceiling (clamping
  inside ctl would poison its offset learning -- keep the clamp in
  station.c). Requests go through `st_rx_request()` for the same
  reason. A config change while the peer is known sets
  `caps_reply_due` so the refreshed record is pushed rather than
  waiting for the next transfer. The record also carries the station's
  CALLSIGN (bytes 11-20, `CAPS_ID_LEN`, `station_set_ident`; the
  beacon's call+qth values, `call_qth_pack`) ONLY while one is set --
  a beacon carries no station id, and on the virtual channel three
  stations' messages all read `peer`; the record is what ties a
  callsign to the sender, per peer in `st_caps_t` (so `link_save`
  carries it), reported to hosts in `EVT_MSG_FROM` (17 bytes pushed
  with EVERY message: src, call[10], qth[6], blank = none declared).
  Unset, the
  record is byte-identical (the frame-hash pin did not move); set, it
  is +10 s at EXTREME, so do not make it unconditional. The reply
  budget assumes the long form (`reply_len_guess`). And a probe
  unanswered while OTHER stations held the channel (addressing on,
  busy > reply air + `ST_BUSY_FORGIVE_S`) is NOT a `caps_tries` try and
  not a ladder loss: counting it marked a stranger busy with a third
  station `unanswered` for `CAPS_RETRY_S` -- `test_caps_ident` fails
  without that rule. Cost
  +1024 B of the radio image (132320 B, 1248 B into sector 1) and
  160 B of SRAM4 (`g_st` 63496 B, 2 kB left); the compatibility
  removal then took 664 B and 72 B back (131656 B -- text 131224 +
  data 432 -- 584 B into sector 1; `g_st` 63424 B).
- The radio boards hold 3328-byte messages (`-DST_MSG_MAX=3328`,
  `-DBURST_STREAM_MAX=16` in radiofw). Placement: `g_st` (~63 kB with
  the addressing peer table; 2.5 kB of SRAM4 left)
  lives in SRAM4 -- the D3 domain, the SLOWEST RAM for the M7 (two bus
  bridges), which is fine because the station runs at frame cadence
  from the main loop and never the ISR; the 16-block stream TX buffer
  (`g_stream_blocks`, hoisted to file scope in station.c so the linker
  can place it by name) joins the rings in D2, which is now full to
  ~2 kB. SRAM4 has NO RCC gate for CPU access; it needs its own zero
  loop in startup_flash.c (`_ssram4bss`). `UP_MAX_PAYLOAD` is 3336 so
  one message crosses USB in one frame; the modem's delivered-message
  buffers are static. The consoles take the board's `msg_max` from
  INFO and the peer's from STATUS and split files against the smaller
  -- and the console-side buffer cap (`USB_MSG_CAP`) must move with
  `ST_MSG_MAX`, because the INFO value is only as useful as the buffer
  behind it (a measurement run silently split at the old 2048).
- File parts must be WINDOW-ALIGNED: one part is one station message,
  and the throughput lever is acknowledgments per byte. The consoles
  split at `peer_win_max * 200 - head` so the MESSAGE (envelope
  included) is an exact multiple of the 200-byte fragment -- the
  streamer deliberately refuses short tails in windows
  (`last_len != fs` in burst_send_stream), so a misaligned part pays a
  whole extra ack cycle for its tail. Measured on the 68 kB wire
  transfer at rung 12: 2048-byte parts 87 B/s (3 acks/part), aligned
  1600-byte parts 102 B/s (1 ack/part), 2 kB parts under window 16
  98 B/s (the tail penalty). The FIRST bulk transfer to a stranger
  still splits conservatively (window 8): the caps handshake is
  triggered BY that transfer, so its record arrives too late to size
  it -- prime with any small bulk item when it matters.
- Every streaming verdict (`ST_SOFF_NOACK`/`TIMEOUT`/`BUILD`) is PER
  TRANSFER: the next transfer streams again. A TIMEOUT is the channel
  (a fading channel raises it against a peer that streams fine, so
  making it sticky would kill streaming on a capable link), and a NOACK
  is a walk that failed after block 0, which a fade forges as well. The
  cross-transfer NOACK memory (`peer_stream_ok`, `PEER_STREAM_RETRY`)
  existed for peers built without a streaming receiver and went with
  the compatibility code (2026-12-09); what a peer cannot do it
  DECLARES (no CAP_STREAM in its record). Cost of a walk that keeps
  failing: two windows per transfer instead of two per eight.
- The burst window (`btx.win`) is fixed at engage: min(ceiling, buffer
  cap, fragment count), clipped by `BURST_WIN_MAX_AIR_S`. Do NOT add
  dynamic resizing — it was implemented and reverted: halving the window
  per streamed-window timeout gave 196 tx / 72 timeouts on a fading
  channel vs 134 / 9 for striking out of streaming, because the window
  collapses to 1 and only grows on a fully-acked window (which never
  happens in a fade). A fade means stop streaming, not stream less.
- The reply timer (`station.c` `rto_*`) splits the budget: the reply's air
  time is computed exactly by `estimate_air_time` (it swings 40x across
  the ladder), and only the OVERHEAD is smoothed RFC-6298-style. Karn's
  rule gates the sampling (`rto_ambiguous` set on timeout) and a timeout
  doubles `rto_backoff` until a clean exchange resets it. Do not smooth
  the air-time term, and do not sample an exchange that followed a
  retransmission. The overhead is learned PER MODE (`rto_srtt[mode]`,
  under the slower of the exchange's two frames, `rto_mode_of`); the
  backoff stays shared. It is mostly the two decode latencies -- ~0.5 s
  for a NORMAL exchange, seconds at EXTREME -- and one shared estimate
  let the EXTREME stress runs leave the radio stand's NORMAL timeouts at
  the 30-s `RTO_MAX_SLACK`: a lost chat frame retried 37 s later, and
  16 clean NORMAL exchanges afterwards still budgeting 14-19 s for a
  reply that comes in ~1 s (Karn keeps post-timeout exchanges from
  teaching it). `test_link` "rto per mode" fails on a shared estimate.
- File transfers are DEFLATEd whole before splitting into parts
  (`demoapp/app.c`, magic 0x04 vs 0x03; the part index and count are
  16-bit LE — the byte-indexed 0x01/0x02 envelope is RETIRED, neither
  sent nor received (its 255-part cap refused a 68 kB PNG over USB at
  ~230 B/part), and both consoles + `test_board_console.py` move
  together because nothing at run time reports an envelope mismatch) —
  per-part
  compression would throw the ratio away. Compression lives in the app, not `cport/`, so
  the C port stays dependency-free; an MCU build swaps zlib for
  miniz/heatshrink. Measured 2.82x on a 14 KB config file, which is
  ~1.4x fewer transmissions end to end (acks and the ladder bootstrap do
  not compress).
- The fixed detector's residual CFO uses TWO lags (`fixed/rx.py`
  `_detect_newman`, `cport/src/rx_detect.c` `rx_residual_word`) — keep
  them in step. The lag-N phase wraps beyond +-fs/2N = +-46.9 Hz, which
  is exactly ONE coarse bin, and the coarse mask-shift search is a 4%
  near-tie between adjacent bins; a one-bin miss then makes the residual
  wrap and land 93.75 Hz out, which cyclically shifts the ZC correlation
  ~34 samples past the 32-sample CP and kills the frame. Cost ~8% of ALL
  acquisitions (ARQ hid it by retransmitting). The lag-N/2 phase is
  unambiguous over +-fs/N and picks the right lag-N cycle. Do not remove
  it, and do not "fix" this in `_detect_zc` — the ZC stage was always
  answering correctly for the frequency it was given.
- Station message storage is POOLED (`ST_POOL_SLOTS`, `cport/`): the
  3x8 queue positions, the 16 delivered-log entries and the two
  current messages hold a slot index, and payloads share one store.
  Sizing by addressable positions instead cost 42x`ST_MSG_MAX`
  (161 kB at the demo app's 4096). Consequences to respect: never
  zero `delivered_n` by hand -- that strands slots, use
  `station_delivered_reset`; free a slot exactly once and set its
  handle to -1 (`msg_release` does both, and `pool_free` walks the
  free list to catch the rest); a caller submitting a message in
  several parts must check `station_pool_free` up front, since a full
  store refuses `station_submit` the way a full queue always has. The
  Python twin (`station.py`) does NOT mirror this -- it is an
  allocation change with no behavioural effect, and the C suites
  assert the counters stay zero.
- The raw ring (`RXS_RAW_RING_LEN`) is sized by how far back the
  receiver reaches when the tone detector COMMITS, which is ~2 tone
  fields after the peak. Two things used to anchor at `cs_abs` and set
  that depth; neither does now, and both must stay that way: the lag-N
  residual is accumulated per block (`lag_sum_t`, its own ring because
  `g_blk` only holds ONE tone window and commit needs two), and the ZC
  scan is anchored at the tone field's END
  (`ZC_ANCHOR_MARGIN_BLK`). Together: 124478 -> 67134 samples at
  EXTREME, ring 288 -> 160 kB, and the acquisition burst went from 166 %
  of a 480 MHz M7 to 42 %, i.e. from not keeping up to keeping up.
  The narrower search costs NO sensitivity: `make zcab` A/Bs both arms
  (`-DZC_ANCHOR_LEGACY` builds the old one) over byte-identical EXTREME
  waveforms -- 614 vs 609 decodes per 1000 at the knee, bounding the
  difference at ~0.01 dB, and 0 false alarms in 250 noise-only runs
  each. But `ZC_ANCHOR_MARGIN_BLK` = 8 is TUNED: 4 fails and 16 fails
  (at 16 the anchor clamps to 0 for NORMAL and data symbols re-enter
  the window). Re-run `make zcab` if you change it.
- One scratch arena serves the whole C modem (`cport/src/arena.h`).
  Two separate facts make it safe and BOTH must hold: the receiver's
  detect/demod/decode scratch is call-scoped (nothing survives the
  return from `rxs_push`), and the link is HALF DUPLEX, which is the
  only reason the streaming transmitter's generator state -- live
  across `txs_pull` calls -- may share it. Anything live across calls
  that is NOT transmit state must stay out (`g_raw`, `g_blk`,
  `g_h64`/`g_d64`). Every region asserts its own fit at compile time,
  so `OFDM_ARENA_BYTES` is a safe knob: a transmit-only build sets it
  to 27000 and a too-small value fails the build naming the region.
  The half-duplex half is checked at runtime, not trusted: receive
  entry points call `arena_claim(ARENA_RX)` and `txs_pull` aborts a
  generator whose state a receive phase overwrote (`txs_faulted()`).
  If you add a receive entry point that reaches arena-using code
  without going through `rxs_push`/`rxd_receive*`/`rx_detect*`, stamp
  it too. Measure the result with `make armmeas`, never by hand --
  these figures depend on which entry points an image references, and
  the previously documented pair came from a main nobody kept.
- The C STREAMING receiver's tone commit (`rx_stream.c` `tone_commit`)
  carries the same two-lag residual as the frame-at-once detector:
  lag-N for the fine estimate, lag-N/2 to pick its cycle, unwrapped
  exactly as `rx_residual_word_src`. Both lags are accumulated per
  block in `lag_sum_t` (its own ring, two tone windows deep) and summed
  at commit with the coarse word subtracted as an angle. It did NOT have
  the second lag until the analog loopback stand found the gap: a frame
  whose tone field starts exactly on a detection block (lead 0 or 512)
  missed the coarse bin by one, the lag-N residual wrapped, and every
  modulation failed at -94.07 Hz -- on a loop with zero actual CFO.
  Keep both lags; `test_stream` holds the two block-aligned leads as
  self-consistency cases, and the EXTREME sweep gained 6.9 % decodes
  from it. The Python fixed `_detect_newman` has the same construction.
- The streaming detector's region-end commit (`rx_stream.c` S_SEARCH)
  is gated on the metric being STRONG (`WEAK_COMMIT_X`, 64x thr^2); a
  weak argmax takes the argmax-stability path instead. Why: a tone
  field ENTERING the window can produce an isolated above-threshold
  spike (~10x thr^2 vs 1e4..1e6x for real peaks) whose region dies at
  once, and committing it anchors ~2 blocks before the REAL preamble --
  an ~8-sample window of the frame's start offset mod 256 -- after
  which the failed ZC/header attempts consume the true peak's samples,
  which the newest-block-only search never revisits (the summary ring
  is one tone window deep). The frame is lost whole with nothing logged
  but a seq gap at the next SYNC: that was the ENTIRE 0.76%
  "clean-wire" broadcast group loss of the voice campaign, and the
  "on-air acquisition miss by design" reading of it was wrong. Under
  the gate the weak spike simply waits, the true peak arrives within
  the next window and replaces the argmax, and its own strong commit
  fires -- the garbage is never committed at all. `make bcsoak` (in
  `make robust`) is the regression: 28/720 frames lost before, 0/1800
  after; `make zcab` guards the EXTREME knee. Do NOT fix this by
  rewinding the search and recomputing summaries from the raw ring
  after a failure: that was implemented first, passed every host
  suite, and MELTED both boards (cap_overruns in the millions,
  push_ms_max 2.7 s) -- at EXTREME every failed acquisition re-scanned
  its whole excursion on noise, forever. Prefer not committing garbage
  over recovering from having committed it.
- CO-CHANNEL INTERFERENCE (`experiments/interference.py`, 60
  frames/point, both receivers on byte-identical recordings with the
  interferer on >= 5.1 s before the frame; `--quick` is the 1-minute
  regression; docs/design-notes.md has the table). Against a stranger's PREAMBLE
  TRAIN or FRAMES there is no margin beyond being the stronger signal:
  the 10 % PER threshold is at ISR -3..-5 dB (C streaming) and at
  EXTREME -2.5 dB with the interferer 15 dB under the NOISE -- its tone
  comb integrates over the tone field exactly like ours and STEALS THE
  LOCK. That limit is what remains after four fixes: preemption and
  the net key took the same-mode-frames column from -8.8 dB / never
  to -2.6 / -2.4 dB, and the carrier excision took a CW carrier from
  -4.8 / -4.2 dB to no failure up to ISR +10 dB at every operating
  point (EXTREME: 6.7 % at -3 dB, 3.3 % at 0 dB, under 4 % elsewhere,
  after the per-bin finder, the weak-region reset and the 1/64 release
  ratio). Voice stays at
  -6..-10 dB (harmonics on most carriers, syllables on half the
  symbols: the weighting has no reference, and the lock goes at ISR
  0). Strong SSB voice alone makes the streaming receiver commit ~1x/s
  (41-56/min, header fails, ~25 % deaf); a stranger's frames now cost
  74 header attempts/min (0.27 s each, the rearm re-tries the same
  preamble region up to three times) instead of 25 captured frames.
  The float model's figures at +10 dB on the stranger rows are WORSE
  than the C receiver's: its global argmax over a 7-9 s recording has
  three times the stranger preambles to be stolen by. Open thread: a
  frequency-tracking loop on the notch's rejected component for
  EXTREME. ON THE BOARDS (flashed 2026-09-12, again with the per-bin
  finder and the tracking notch): 6000-byte file byte-identical, 7/7
  frames, 0 timeouts/retx, beacons clean both times; a mismatched net
  key refuses frames on the air (5 timeouts in 72 s) and a matched one
  delivers both queued messages within 25 s, the link holding rung
  12. The quiet wire's ~1/8 s header
  attempts at EXTREME are PRE-EXISTING: 33 s of captured idle audio
  (`g_cap` over JTAG, 200 s per 128 kB at the bridge's 0.64 kB/s)
  replays identically through the pre-change and current host
  receivers (12 NORMAL / 4 EXTREME commits, 0 notches) -- A/B the
  captured wire before blaming a receiver change. The radio image
  needed `-DMAX_SYMS=280` (its largest EXT frame is 276 symbols;
  rx_internal.h's define is now guarded) and `g_wacc` in DTCM; D2 has
  0.6 kB to spare -- a block summary is 552 B x 176 and the excess bins
  are stored as BYTES, the carrier frequency being measured from the
  raw ring at request time (EXC_FREQ_BLOCKS real-input FFTs) rather
  than from stored spectra, which D2 could not hold. The sweep's
  workers run one BLAS thread each (`--workers`); unpinned, 8 workers
  opened 71 threads (load 10 on 8 cores).
- STATIONARY-CARRIER EXCISION (float `FullOFDMModem.excise`, fixed
  `_find_tones` + `dsp.Notch`, C `rx_find_tones`/`rx_excise_analytic`
  frame-at-once and `carrier_track` + ONE global `notch_bank_t` in
  `rx_stream.c`). A CW carrier at the frame's power blinds the tone
  detector (leakage through the rectangular window into a dozen bins,
  a 0.2x-amplitude correlation floor in the ZC stage and its energy
  normalisation) and an ideal 30-Hz notch at its frequency decoded
  15/15 up to ISR +10 dB where the raw receiver decoded 0 -- so the
  receiver finds such carriers and notches them out of the SAMPLES
  before the Hilbert. Definitions shared by all twins, each of them
  measured: a bin is ON when 2*pow > 3*mean (1.5x the block's MEAN
  in-band power; the median is zero for a carrier alone on a quiet
  channel), STATIONARY when ON in >= 85 % of blocks (hits*20 >=
  17*H) over the whole recording or, streaming, the last EXTREME tone
  field (a comb bin of a preamble TRAIN is on exactly 2/3 of the time
  -- do not shorten the history below one tone field or you notch the
  peer's preamble), a CANDIDATE when its averaged bin/mean ratio is
  >= 2.5 (Q8 640), and NOT A CARRIER when a neighbour one subcarrier
  away (B/128 bins) is on half the time at >= 1/8 of its ratio: that
  is a modulated comb -- our own subcarriers at ~11x the mean for the
  whole frame, an EXTREME frame outlasting the streaming history. A
  first finder counted only the top 4 bins above 4x per block: it
  missed a split carrier (35-53 % PER at ISR 0 dB at EXTREME) and its
  slot limit was, unnoticed, what kept our own subcarriers out. The
  1/8 (not 1/2): a subcarrier that is also a comb bin averages <= ~3x
  its data neighbours even in the shortest frame (the 9-byte ROBUST
  golden read 2.8x), a carrier worth notching (ISR >= -4.6 dB) is > 8x
  any subcarrier; and the neighbour needs only 50 % duty because one
  frame plus padding puts that comb-and-subcarrier bin at 87 % and its
  neighbours at 74 %. The float model finds on 512-point blocks
  whatever its detector uses so a split carrier's other half (one bin
  away) is never at the subcarrier spacing. Frequency = bin + phase
  advance between consecutive blocks over ALL pairs (unambiguous over
  +-half a bin; take the strongest bin of an adjacent group, the far
  one wraps), notch r=0.9921 Q14 with the output saturated to int16.
  Streaming keeps the history as one bit per bin (3840 B per
  instance) and judges a stationary group from DET_FIND_BLOCKS=64
  blocks re-read from the raw ring as REAL samples (ratios of the
  group and its neighbours, the strongest bin's phase advance). The bank runs ONCE per sample index
  (`g_notch_done`): every instance pushes the same samples, the first
  filters and writes the ring, the rest skip -- and `rxs_open` clears
  it, so open every live instance before the first push. Release is
  the bank's own monitor (rejected < input/32 for 4 ticks of 4096
  samples -- at 256 white noise tripped the ratio every few ticks --
  OR rejected < 4 LSB rms, without which the notch's ringing on a
  silent input held it forever). While the carrier is present the
  notch TRACKS it (`NOTCH_SUB`): in - out IS the carrier, mixed down
  with the notch's own NCO, the phase of 256-sample sums unwrapped
  sub-block to sub-block (+-23 Hz pull-in = a full bin -- a whole-tick
  phase would alias above 1.5 Hz), half the per-sample error applied
  per tick, clamped to one bin, by RETUNING the coefficients with the
  states kept. Needed because the streaming finder estimates from one
  tone window: at EXTREME that was a few Hz off, the notch attenuated
  the carrier ~10 dB and the arm sat at 35-63 % PER from ISR 0 up
  where the float model (whole-recording estimate) decoded; the loop
  pulls a 3 Hz error to 0.01 Hz in 3 s (`test_primitives`). Track only
  while rejected > input/32 -- tracking on noise walks the notch. And
  the loop was NOT what the EXTREME arm needed: the trace showed the
  word within 0.05 Hz all along; what lost the frame was the 5.1 s
  BEFORE the notch engaged, in which the raw carrier sat in a mask bin
  of one CFO shift and built an above-threshold region whose stability
  commit fired 123 blocks later, as the frame arrived, and whose ZC and
  header attempts held the receiver through the frame's tone field
  (the frame, 10 dB weaker, cannot preempt it). So when a notch is
  ADDED (`notch_bank_request` == 2) `carrier_track` drops the search's
  pending region and only counts windows starting after that block
  (`test_stream` "EXTREME frame under a CW carrier 10 dB above it").
  NORMAL never showed it: a 15-block window's false attempt is over
  long before a frame can arrive. The reset is gated on the region
  being WEAK (< 64x thr^2): a borderline carrier engages mid-frame and
  dropping a strong region cost 68 % at ISR -3 dB. The bank's release
  ratio is 1/64 of the input (`NOTCH_REL_DIV`), not 1/32: white noise
  in the notch's slice is ~0.8 %, the finder engages on carriers from
  ~1 %, and at 1/32 a 1.6 % carrier flapped add/release every 1.4 s
  with a search reset per add -- zero commits. The streaming finder
  judges from per-bin EWMAs of the ratio (`ravg`, tau 64 blocks) and
  re-reads the ring ONLY for a passing candidate's frequency: judging
  every group by re-reading was 1472 FFTs per block during an EXTREME
  frame (23 stationary subcarriers = 23 groups), which stalled QEMU
  for 20 min and would not run on the part. A rest-band trim in the tone metric
  was tried first and REMOVED: it moved a noisy golden vector's
  coarse shift (the near-tie) and bought nothing. `test_rx` pins the
  found phase word and the decode bit-exact against the fixed model;
  `test_stream` pins engage-before-frame, decode and release.
  A PREAMBLE BLOCK TEACHES THE STREAMING FINDER NOTHING
  (`block_summary`): a block with >= 1/2 of its band in one comb mask
  at some shift AND that mask's SECOND strongest tone (a run of
  adjacent mask bins, three wide) holding >= 1/8 of it
  (`COMB_TONE2_DEN`) skips both the ON history and `ravg`. The second
  clause keeps a carrier countable: it fills ONE tone, and the shift
  search can always centre a tone on it, so every carrier inside the
  comb's reach looks like half-the-band-in-a-mask at some shift. Its
  first form, "no BIN holds 1/3 of the band", failed both ways and is
  gone: over the two FM radios the comb arrives TILTED (0.36/0.29/0.20/
  0.15 of the comb, the strongest 0.35 of the band), so every preamble
  block was counted again (below); and a strong carrier BETWEEN two bins
  (~0.4 of it in each) 2-6.7 dB over the band's noise never reached the
  finder. "No bin holds 1/2" would fix the radio and lose that carrier at
  every strength -- `test_stream` "carrier between two bins" fails it.
  The second tone is >= 0.27 of the comb on the stand; it takes a
  ~8 dB-per-tone tilt to fall under 1/8. Cost +200 B of the radio image
  (see CALLSIGN BEACON). THE RADIO CASE (2026-12-02): a station keys a
  queued message turnaround/2 = 0.15 s after its own ack, the receiver
  hears 0.58 s between two EXTREME frames, and the ack's data had kept
  comb bin 48 ON 110 of the finder's 120 history blocks; through the
  counted preamble its neighbours' `ravg` decayed below 1/8 of its own,
  the modulated-comb exemption lapsed ~2 s in, EXTREME's finder notched
  1125-2250 Hz and reset its weak region, the commit came 1.67 s late
  with the wrong shift, header CRC -- the message went through on the
  retransmission 8.4 s later. A host replay with `interf_rx` HIDES it:
  it keeps NORMAL active from sample 0, NORMAL's finder notches first and
  EXTREME survives. On the board the receiver of a no-data ack has
  nothing to send, and the request `follow_rung` follows (`my_req`
  then, `ctl.req_sent` since 2026-12-09) moves only
  when the station BUILDS a frame (`st_rx_request`), so it listened on
  EXTREME alone through the second frame -- replay a back-to-back
  failure with EXTREME alone. `test_stream` "an EXTREME frame 0.58 s
  after the peer's previous one, tones tilted as over the radios" (a
  one-pole 1-kHz low-pass gives the radio's shares) loses the second
  frame at all 3
  leads with the one-bin test. Measured with the count: the stand
  recording decodes on every receiver schedule with 0 notches, 19 of 20
  stored stand recordings (both 11-29 humped ones included) replay
  event-for-event identically, `make zcab` is identical line for line,
  the EXTREME tone/preamble sweep rows are identical to the one-bin
  test's -- and `interference.py --quick` showed what the one-bin test
  had cost: the CW row at ISR +3 dB lost 20 % (carrier notched in 88 %
  of frames, ISR at 10 % PER +1.5 dB) where the receiver before it and
  the count both lose 0 % with every carrier notched (that sweep's
  carriers are at random frequencies; 12 % of them never reached the
  finder at that level, presumably the split-bin case). ON THE BOARDS
  (flashed 2026-12-02): the same exchange keyed 0.18 s apart again,
  "hello!" delivered on its first transmission (35.0 s after the submit
  vs 66.6 s and a timeout before), 0 timeouts either side, A's beacon 2
  events 0 failed; the old receiver still loses that frame on the new
  recording (4 notch changes) -- the hardware control. The reach was
  WIDER than one station keying twice (`host/msg_stress.py`): a board
  cuts its own transmission out of its input, so the peer's frames
  before and after OUR reply are adjacent there as well. On two stress
  runs' recordings the old receiver lost 1 of 15 frames with no station
  keying twice (seed 1) and 3 of 15 with B keying twice 0.19 s after its
  ack (seed 2); the count decoded every one, and both runs delivered
  12/12 on the boards with 0 timeouts and 0 retransmissions. The 11-29
  "identical line for line" below was not true of the one-bin
  receiver; `interference.py` built `interf_rx` only when it was
  MISSING, so a stale harness A/Bs the old receiver against itself.
  It now rebuilds on every run. The 2/3
  guard above assumed idle blocks never light a comb bin; board A's idle
  input is noise humped at 1-2.5 kHz (2x the band mean), its 1875/2250
  Hz bins read ON in 44-55 % of idle blocks, idle + tone field crossed
  85 %, the finder notched OUR comb and the weak-region reset dropped
  the preamble: 27/60 rung-0 beacons lost at +16 dB on the stand,
  alignment-dependent (header CRC, commits seconds late). Measured
  after: A's recording 60/60 (38 before), 0 notch requests (35); the
  interference sweep (quick, and EXTREME tone/preamble rows) and `make
  zcab` identical line for line -- low-SNR preamble blocks never trip
  the gate (NOT true of the quick CW row, see above: re-measured
  2026-12-02). `test_stream` "a strong EXTREME preamble over idle noise
  humped on its comb" fails against the old finder (5/8). The hump is
  INTERMITTENT (present at 22:27 after ~85 min up, flat 0.98x after the
  reflash): a stand rerun that hears 60/60 proves nothing unless A's
  idle shape shows the hump -- replay the recording through the old
  receiver as the control (the post-fix run decoded 60/60 on both).
- INTERFERENCE WEIGHTING (`Transceiver.block_weights`, fixed
  `WeightAcc`, C `rxd_wacc_t` -- integer twins bit-exact, goldens
  regenerated). Per symbol and data carrier the decision-directed
  residual of Y*conj(H) divided by |H| (noise+interference AMPLITUDE in
  received units, scale 2^exp; BPSK uses Im alone); summed per carrier
  on a RUNNING exponent (re-aligned when a louder symbol arrives --
  storing every residual would cost 26 kB per instance) and per symbol
  with its own; at block end every LLR x min(1, (median/sum)^2) of its
  carrier AND its symbol, Q15, floored at 512 (1/64). Down only: the
  LLR scale already carries |H|^2, so an up-weight would double-count
  the fade. Applied after exponent alignment, before calibration and
  quantisation, to the header as well (rx_stream S_HEADER/finish_frame,
  rx_demod demod_block); `rxs_continue_burst` resets the accumulator.
  The SNR estimator now reads ~0.2 dB differently on the CAL vector.
- NET KEY (`packets.Header`, `Transceiver(net_key=)`, fixed
  TX/RX `net_key`, C `packets_set_net_key`, UP_CFG_NET_KEY = 10,
  console `config net_key`): the header CRC-8 seed is 0xFF ^ key, so
  key 0 is the article's CRC (the worked examples still verify) and a
  stranger's link frame fails at the HEADER, before its data block
  costs the receiver 2.1 s and before its link-control word -- which
  carries no identity -- poisons the ARQ and ladder (measured: 25
  stranger frames/min accepted). BEACON and BCAST are public: a keyed
  receiver re-checks those two types under key 0, and a BEACON is also
  BUILT under key 0 (`hdr_seed`, Python `_crc_keyed`) -- a BCAST still
  carries the sender's key. One key per program
  in C (a global); the sweep keys its link 0x5A and its strangers 0.
  Both ends of a link must hold the same key; there is no negotiation.
- STATION ADDRESSING (`station.c` "station addressing", `packets.c`
  `hdr_seed`, `config station_id`/`peer` = UP_CFG 26/27, `SUBMIT_TO`,
  `PEERS`, `EVT_MSG_FROM`; docs/link.md "Addressing"). Several stations
  on one channel, ONE conversation at a time. Invariants:
  * Id 0 = OFF and must stay byte-identical: `test_link` prints the
    FNV hash of every frame the unaddressed suites build ("frame hash
    ... (unaddressed suites)", 93e60606 / 839 frames at introduction,
    7c04538a / 840 since the unanswered-window probe -- deliberate: the
    one extra frame is that probe in `test_burst_owns_its_message`, and
    with it disabled the pin reads 93e60606 again -- and e7c63a5e / 840
    since the per-mode reply timer, also deliberate: the seq-jump
    suite's dead-link retries fall to EXTREME and now start from
    EXTREME's own bootstrap budget, which moves when later frames are
    built; every printed figure is unchanged, and with one shared
    estimate the pin reads 7c04538a again) -- and 1a585766 / 836 since
    the ack-cap test's chat became one frame (54 -> 20 B: a longer chat
    now bursts, and that test is about the stop-and-wait ack; the
    interactive-burst station change itself moves nothing -- the pin is
    the same with it disabled) -- and three deliberate moves with the
    compatibility removal (2026-12-09): de8bae4b / 830 (an unanswered
    record probe is now a ladder loss, which changes the records-lost
    case of `test_caps`, and the hand-driven stream-memory test runs
    with `caps_disabled`), 9d4fe5b6 / 824 (CAP_IL2 gone from every
    record's flags byte, and the il2 test -- before the pin -- became
    one ver-3 transfer instead of two), c99103d0 / 815 (the
    stream-memory test rewritten: five engagements instead of up to
    ten) -- and d3725efb / 815 since a decode re-evaluates the request
    (same day, deliberate): in `test_caps`'s transfer and the
    interactive-burst chat case a station hears a +24.7 dB frame and
    then a stream whose blocks read 0 dB before it next builds; the
    request now climbs to 12 at that decode and the blocks hold it at 9
    (keep margin), where evaluated only at the build it climbed from 0
    to 8 (up margin) -- 23 frames carry request 9 or go at rung 9. A
    station change that moves it changed unaddressed behaviour --
    deliberate or not, say which; add new tests AFTER the pin line, or
    the hash moves for no behavioural reason.
  * Destination = header CRC seed (`0xFF ^ key ^ h(dst)`, h = *0x9D,
    for DATA/EXT_DATA/BCSTAT only); the decoder picks the seed by the
    typ bits it reads, so tries per header are unchanged. Source = a
    1-byte payload prefix, stripped ONCE at the top of
    `station_on_decoded` (everything below reads the old layout) and
    added by `st_data_encode`; every payload-bytes -> air/size site adds
    `addr_bytes()`. The tx address is a process-wide global set by
    `st_build` just before each build (the header is encoded inside the
    build call); the rx address is too -- a process running several
    stations over one PHY sets `packets_set_rx_addr` before each
    receive (test_link's pump does).
  * The station's per-peer fields ARE the active peer's link; the
    table (`st_link_t`, ST_PEERS 8) holds the others, saved/restored
    by `link_save`/`link_load` -- a field added to the per-peer state
    must be added to st_link_t and BOTH functions. Switch only when
    `st_quiet` (13 terms, each pinned alone by "addressing: every quiet
    term alone blocks a switch"); a frame from another station while
    not quiet is dropped BEFORE it touches state.
  * Queue tests in the transmit decision use `q_ready` (head of queue
    for the active peer), never `qcount`, or a message for C blocks a
    burst to B / produces no-data frames (the gate-agreement rule).
  * Expire a silent peer's partial ONLY when another station wants the
    channel; a stop-and-wait partial POISONS (drop its +1 frames
    unanswered until its seq jumps) -- dropping it plainly delivers the
    next fragment headless. Evict / forget only after
    ST_PEER_FORGET_S with nothing heard or sent, or a restarted seq is
    taken for a duplicate. `brx` (with `done`) is per-peer state, or a
    re-sent block of a finished transfer is delivered twice.
  * Addressed: max_tries 0 means 8; a timeout behind other stations'
    traffic (busy > reply air + 2 s) is not charged to the ladder; only
    the AFC anchor issues frequency requests.
  * Broadcast stays public; its reserved bits carry src<<12 and the
    ONE named stats responder<<4 (else every receiver answers an EOB
    into the same window); BCSTAT is addressed to the broadcaster.
  * RAM: g_st is 62.9 kB of SRAM4's 64 kB with the table. The receive
    strip buffer is a STACK array on purpose: as a static it overflowed
    AXI .bss (2.3 kB left) and the radio image stopped linking.
  * PYTHON TWIN (`station.py`, `experiments/station_addressing.py`):
    the same rules on the stop-and-wait station (7 quiet terms -- no
    bursts or CAPS there). Its per-peer fields are `_LINK_FIELDS` plus
    `_link_fresh` (add a field to both). The PHY takes the address PER
    CALL (`build_frame(..., addr=dst)`, `demod_frame_auto(..., addr=
    my_id)`, `Transceiver(addr=)` for the receiver) because one adapter
    may serve several stations (demo_wav.py shares a FixedPHY); a PHY
    adapter or test fake must accept the `addr` keyword. Unaddressed,
    simplex_session / retry_limit / afc_netting print the same output
    line for line as before the twin -- the Python counterpart of the
    frame hash. Each of nine rules removed alone fails a check there.
- CALLSIGN BEACON (`packets.c` `beacon_pack`/`beacon_unpack`/
  `pkt_check_crc`, `src/ident.c`, `CMD_BEACON`/`EVT_BEACON`, keys
  28-30; docs/link.md "Identifying the station"): the article's Beacon
  packet (typ 0, Base38 callsign + Maidenhead locator, 90 bits, CRC-8)
  as station identification, keyed by the board, not station traffic.
  Invariants:
  * The receiver picks the data block's CRC by the HEADER's type
    (`pkt_check_crc`, all four receive sites): typ 0 = exactly 90 bits
    + CRC-8, every other type CRC-16. It was CRC-16 everywhere, so every
    C receiver rejected the article's own beacon as a data-CRC failure.
    A typ-0 header announcing another `len` is refused at the header.
  * Public on transmit too (see NET KEY), or a keyed station's ID
    reaches only its own net.
  * Dispatched FIRST on receive -- firmware ahead of BCSTAT/bc_advance/
    burst_advance, app.c ahead of the streamed-burst marker test, which
    would read a beacon's bits as a burst sub-header -- and it never
    sets `g_last_rx_mode` (a stranger must not steer `follow_rung`).
  * Keys only when `!station_owes_or_awaits()` -- no ack/bitmap/CAPS
    leg owed, no reply awaited -- on top of the channel, walk and
    stats-window gates: an EXTREME ID is 23 s, and an owed ack behind
    it times the peer out. `g_tx_is_id` keeps its end away from
    `station_on_tx_end` and from `ident_note_tx`; every OTHER keying
    calls `ident_note_tx` at its end (that is what "active" means).
  * The identity and timer live in `usb_modem_t.ident` (so the
    emulator answers SET and the query); `UP_CAP_BEACON` means a
    transmitter. Leaving RECEIVING drops a queued SEND and forgets
    unidentified activity.
  * The firmware's beacon bits are FILE-scope (`g_ident_bits`): the
    streaming generator keeps a pointer and encodes the data block only
    when it reaches it, ~17 s into an EXTREME frame. A block-scoped
    array sent a correct header and a garbage data block -- every
    receiver logged type -3 typ 0 -- and the demo app, which renders a
    whole frame at once, could not show it. Any buffer handed to
    `phy_build_stream` must outlive the transmission.
  * "ident" in firmware code, never "beacon": `g_beacon` is the JTAG
    status record.
  * The radio image's flash went 125528 -> 130240 B of the 131072-B
    sector 0 with this and the finder fix (`arm-none-eabi-size`):
    832 B left then, 256 B after the frame CRC and the bulk delivery
    report (130816 B), 232 B since the radio boot defaults (130840 B),
    32 B since the tone-count preamble guard (131040 B), 232 B again
    since the per-mode reply timer and the hearable-rung rule (130840
    B: the timer's array copies came out 200 B smaller than the field
    copies they replaced), 88 B since the chat delivery marks' status
    fields (130984 B). The channel byte (below) overflowed it by 112 B,
    so the linker region is now bank-1 sectors 0-1 (256 KB,
    `stm32h743_flash.ld`): 131184 B, 112 B into sector 1; 132320 B with
    the callsign in the capability record, 131656 B after the
    compatibility removal (2026-12-09), 131696 B with the request
    as sent (`req_sent`, same day). `ab_flash`
    erases whatever the ELF covers, so flashing is unchanged;
    `backup-flash`/`restore-flash` still handle sector 0 alone -- the
    board's ORIGINAL firmware, which fitted in it.
  * CHANNEL BYTE (status byte 30, `UP_CHAN_*`): carrier / our key / a
    frame being received, with bit 7 VALID. It was "reserved, always 0"
    and both consoles printed that as `idle` for good. 0 still means
    NOT REPORTED, never idle. The firmware fills it before each status
    tick from `g_tx_on`, the transmit gate's last verdict
    `g_cs_busy_seen` (the LED's source -- no second `cs_busy()` caller,
    see the LED bullet), and `rxs_locked()` or a live walk. Python keeps
    `"busy"` as the carrier bit and adds `"chan"` (None when not
    reported).
  * No station frame: the `test_link` frame-hash pin is unchanged.
  * MEASURED on the wire (2026-11-29): rung-0 beacons at +16.2 dB
    across net keys both ways; a 20 kB file byte-exact with IDs between
    its parts, 0 timeouts. B heard A 60/60; A heard B only 33/60 -- not
    the beacon: the streaming carrier finder notched A's own comb (see
    STATIONARY-CARRIER EXCISION, "a preamble block teaches the
    streaming finder nothing"), fixed in the same branch.
- COLOURED-NOISE MODE of the C streaming receiver's tone metric
  (`rx_stream.c` `RXS_WHITEN`; `rxs_coloured()`; beacon `rx_colour`).
  An open-squelch FM radio's hiss is ~30 dB louder at 300-1000 Hz than
  at 3-5 kHz, and the shipped contrast (comb vs the whole 0-6 kHz band)
  fires on it: ~1 NORMAL tone commit a second on the stand's hiss. In
  noise COLOURED to that hiss it decoded 0/200 frames at any SNR, and
  in WHITE noise it raised nothing -- so it is the spectrum alone.
  Engaged, the receiver whitens bins by a learned log-domain noise
  shape and references the contrast to the comb's reach band, scaled
  (`cfac`) to keep the white-noise baseline. Invariants, each measured:
  * CONDITIONAL. It engages only on a tilted shape (median of the reach
    band's lowest third minus its highest; > 1 octave on, < 0.6 off;
    FM hiss ~4.4), so a white input runs the shipped detector bit for
    bit. Each half alone cost ~1 dB at the EXTREME knee in white noise
    (211 -> 127/131 of 300 at -18 dB).
  * The shape is a LOG average of log2(pow) - log2(block mean). The
    ratio average under-read the dominant bins by 2.4 dB, because they
    are most of the mean.
  * The tilt is MEDIAN-based. The first measure, mean |deviation|,
    engaged on one CW carrier's bin.
  * Only NOISE teaches the shape. Not while decoding. Not away from the
    BACKGROUND LEVEL (+-3 dB of a tracked log level, rebased after 60 s at
    a new one). An FM carrier QUIETS the hiss, so a peer's 27-45 s
    EXTREME frame is all search blocks 9-30 dB under it. A NORMAL receiver
    learned that frame as its noise and fired 30-44x per 30 s of hiss
    after it (16 failed headers/min on board A). The level must be the
    TRUE one, log2(mantissa mean) - 2*exp: the block-floating-point
    mantissas alone are level-invariant, and the first gate passed every
    frame. Not after a STRONG
    window (>= 64x thr^2): the plain threshold blocked learning on the
    very hiss it is for. Not from a block with a bin 60 dB under the mean
    (noiseless test streams learned their own preamble combs and lost a
    broadcast group). Not from one with a bin 18 dB over the other reach
    bins (a carrier's skirt). Steps are clipped to +-2 octaves.
  * A notch ADDED to the bank restarts the fast learning phase. Without
    the restart, the pre-notch carrier skirt engaged the mode and cost
    the CW row 16.7 % PER at ISR +10 dB.
  * The contrast scale: the shipped contrast counts the comb in its bin
    total, so the reach band alone read 1.31 instead of 1.10 in white
    noise. Without `cfac`, NORMAL made 97 commits in 90 s of white noise.
  * A mode switch blanks one tone window, so no window mixes block kinds.
  * Regression: `test_stream` "coloured noise" (the shipped detector
    fails it). A/B any change with `-DRXS_WHITEN=0` on byte-identical
    input; count TONE COMMITS (STREAM_DEBUG), not failed headers: the ZC
    stage hides commits in white noise.
- The C STREAMING receiver PREEMPTS (`rx_stream.c` "PREEMPTION",
  `RXS_PREEMPT`, `RXS_PREEMPT_LOG2_Q4`): the tone stage keeps
  evaluating windows during the ZC-wait, header and data states as a
  CHALLENGER under the search's own region/stability rules, and a
  challenger that would commit with 3 dB more TONE-BIN ENERGY than the
  locked peak aborts the decode and is committed in its place. Why: a
  same-mode frame 20 dB below ours and 10 dB below the noise still
  detects (its tone comb has ~+9 dB per-bin SNR), its header often
  decodes, and the receiver then spent the stranger's whole data block
  (2.1 s NORMAL, 32 s EXTREME) deaf -- our preamble inside that window
  was consumed and, the search being newest-block-only, never
  revisited: 18-28 % PER at NORMAL +10 dB from ISR -20 dB up against a
  frame-at-once model that lost nothing. Three things in it are
  load-bearing: (1) the bar is ENERGY (mantissa sum at the argmax
  shift, restored through the window's block exponent -- BFP exponents
  count headroom left-shifts, so true = aligned >> 2*e_min), not the
  metric ratio -- the contrast metric saturates against its 1 % floor
  regularizer above ~20 dB per-bin SNR, so two strong preambles 12 dB
  apart score the same; (2) a live challenger region is CARRIED into
  the search when the decode ends (`rearm`), gated on recency and on
  the 64x strength bar -- without the carry a stranger whose data CRC
  failed three blocks after our preamble became the argmax reset the
  search past our preamble (a measured residual 8 % at ISR -20 dB),
  and without the strength gate data-hover regions cost one failed
  header per decoded frame; (3) our own data symbols put only
  n_mask/16 of our power into a challenger window's tone bins (~-8 dB),
  so a frame never preempts itself. Costs nothing measurable: the
  EXTREME knee is identical with `-DRXS_PREEMPT=0` (59/56/54/45/39/11/0
  of 60 per point, 0 false alarms in 60), host time within noise, and
  `test_stream` pins both directions (weak stranger then strong frame
  -> 1 preempt and the strong frame; strong then weak -> 0). A preempt
  aborts a burst walk (`burst_resume_abs` = 0); the 15 s deadline in
  the firmware covers it.
- Mixing float and fixed receivers: the fixed chain's detector returns
  positions in ANALYTIC index space, offset by the 31-sample Hilbert
  group delay. It cancels inside `FixedReceiver.receive()` but any
  caller that detects in one space and slices/advances in the other
  accumulates 31 samples per step.
- The console's FULL-SCREEN mode (`demoapp/tui.c`, ncursesw) engages
  only when stdin AND stdout are TTYs. Piped (`smoke_test.sh`, the
  drive-boards runs, every script) or with `--plain`, the output must
  stay byte-identical, because scripts parse it. So the app keeps
  printing as before, and the full-screen side swaps `stdout`/`stderr`
  for streams that cut the output into lines, filed by the kind set when
  each line's first character was printed. Rules:
  * Tag new event/debug/notice prints with `tprintf(TUI_*, ...)`. It is
    plain `printf` when inactive. An untagged line lands in the chat as
    a command reply.
  * Chat messages go through `tui_msg`, with the plain `printf` kept in
    the else branch.
  * Text from the peer reaches the screen only through `to_wcs`'s
    sanitising: a control character would drive the operator's terminal.
  * Status lines must not call `channel_busy()`: its floor tracker counts
    calls.
  * USB attach sends ONE config query and swallows its reply
    (`g_cfg_quiet`): a board reports its own callsign only in that line,
    and the peer line's distance needs it. A second query (a settings
    file's, a typed `config`) prints as before.
  * The status markup (`TUI_L`, `TUI_C`, ...) is `"\001x"`, OCTAL. A hex
    escape eats every hex digit after it, so `"\x01c"` and `"\x01e"` were
    single bytes (0x1C, 0x1E): cyan and red drew as `?` from the start.
  * `LC_CTYPE` only, never `LC_ALL`. A ru_RU `LC_NUMERIC` turns `%.1f`
    into `1,5` and breaks `atof("1.5")`.
  * The socket loop's `select()` and `usbh_read`/`usbh_write` treat
    EINTR as harmless, because ncurses' SIGWINCH handler interrupts
    them on every resize.
  * The INPUT is a multi-line editor, so an entered line may hold
    `'\n'`:
    - `usb_command` takes `rest` with `strtok(0, "")`. `strtok(0, "\n")`
      cut a message at its first line.
    - `tui_msg` breaks rows at a message's newlines (`to_wcs_nl`). Every
      other path still maps control characters to `?`.
    - Buffers for `tui_line` are `TUI_INPUT_MAX + 1`.
  * The app reports the message size with `tui_input_limit` on every
    pass: `usb_msg_max()` on a board, `ST_MSG_MAX` on a socket.
  * Pastes are BRACKETED: ESC[?2004h at init, off in `tui_shutdown`
    and `on_fatal`. The markers are `define_key` codes far above
    KEY_MAX. Without brackets, a batch of keys with a CR and more
    behind it is a paste: the guard against N lines becoming N
    transmissions. A control or editing key inside such a batch is
    still a key, and acts in order, after the text before it is
    inserted. A slow pass batches keys: the ASan run swallowed a
    Ctrl-C typed before a burst as paste text.
  * A large paste is ONE character of the input: PH0 (U+E000) + slot.
    PUA characters are refused when typed and replaced when pasted.
    History stores the paste between 0x1D marks, newlines as 0x1F.
  * The layout FOLLOWS THE TERMINAL: every draw lays out again from
    LINES/COLS, and KEY_RESIZE redraws at once.
    - A status line wraps between FIELDS (runs of two or more spaces),
      its next rows under the 8-column label. So a status VALUE must
      not hold two spaces: the transfer lines' `%3.0f%%` pad was a field
      break, and lost its padding for it.
    - Short of rows, the panel gives every line its first row, then
      completes the lines needing the fewest more. Top-first handed them
      to the static identity line and cut a transfer's progress.
    - `tui_cols()` is the width (progress bars are a fifth of it).
    - Long FILE NAMES go through `app.c` `short_name()`: head, ellipsis,
      tail with the extension, cut between UTF-8 characters. The status
      panel's names follow the width (`name_cols()`, a third, 16-48). A
      chat or event line is text once printed and cannot follow a later
      resize, so it gets a fixed `LINE_NAME_COLS` (32). The transfer's
      start line and the `stored as` path keep the full name. In plain
      mode `short_name` returns the name unchanged: piped output stays
      byte-identical.
    - `scroll` counts rows at `chat_w`, the width the chat was last laid
      out at. `add_line` counts a new line's rows at that width, and
      `rescroll` moves the count to the new width, so a reader scrolled
      back keeps the same text in view.
  Verify with a real pty and a terminal emulator, not by reading the
  code (pyte; it needs CSI S/T added, which ncurses uses to scroll).
- `demoapp` at `--time-scale 25` outruns an 8-core host: protocol time is
  sample-derived, so the two stations' clocks drift APART (the mostly-
  transmitting side stays current, the decoding side lags) and the
  transmitter times out before the receiver has finished the burst.
  Signature: every timeout on one station, zero on the other, each
  followed at once by the reply. Measured 22 timeouts at 25x, 0 at 8x on
  the same transfer. Drop the time scale before debugging a timeout.
- Flash-resident images MUST enable the L1 caches (`startup_flash.c`
  `cache_init`). Without it code runs from flash at 2 wait states with
  no I-cache and every SRAM access uncached -- 5-10x slower than the
  same code out of ITCM, which is why the RAM benches never showed it.
  It did not matter while the flash images only ran USB and a link
  layer; it is fatal once the streaming RECEIVER must keep up with a
  12 kHz converter. Measured with caches off: the receiving board
  dropped 1522686 samples (64% of everything the ADC produced) and
  decoded nothing; the transmitter underran its DAC 375 times. Two
  consequences: a debugger reading over the AHB-AP does NOT see dirty
  lines, so anything read over JTAG (the beacon) must be cleaned
  explicitly (`beacon_flush`); and `vectors.c` must clean vector-table
  writes for RAM images that inherit DC=1.
- In `stm32h743_flash.ld`, `.d2_bss`/`.dtcm_bss` MUST be placed BEFORE
  `.bss`. The linker assigns an input section to the first output
  section that matches, and `.bss`'s `*(.bss*)` matches `.bss.g_raw`
  too -- with `.bss` first the D2 lines matched nothing, the 160 kB
  sample ring sat in AXI, and adding the receiver overflowed AXI by
  100 kB while D2 stayed empty. `stm32h743_usb.ld` always had the right
  order, which is why only the flash images were affected.
- Any IRQ the firmware enables in the NVIC must have an entry in
  `startup_flash.c`'s `g_vectors`. Designated initialisers leave every
  other slot NULL, so an enabled interrupt with no entry vectors to
  address 0 -- TIM6_DAC (IRQ 54) had no entry when the radio build
  first enabled it.
- `station_phy_t::build` may return a frame's LENGTH without rendering
  a sample. The station never reads or writes that buffer -- it only
  passes it through to `build`/`build_burst` and hands the returned
  count to the caller. `usb_radio_main.c` relies on this: an EXTREME
  frame is ~456000 samples (912 kB), impossible to buffer on the part,
  so `build` opens a streaming generator and the main loop pulls from
  it into a small DAC FIFO. Pre-fill that FIFO before starting the
  carrier -- arming it empty underran once per transmission (166
  underruns over 3 frames).
- The capture FIFO between the converter ISR and `rxs_push` is sized by
  the receiver's WORST BLOCKING BURST, not its average. Measured at
  EXTREME on the part: 2283 ms in a single `rxs_push` (the end-of-frame
  commit) against a 19.5 s frame -- ~12% average duty, comfortably real
  time, but it arrives all at once. 16384 samples (1.37 s) dropped
  33036 samples mid-frame and decoded nothing; 65536 (5.5 s) decodes
  with `cap_overruns` 0. Check it with the beacon's `cap_overruns` and
  `push_ms_max`, never by assuming.
- Opening a receiver per mode is a CPU budget, not a free choice: each
  runs its own detector over every sample and EXTREME is much the most
  expensive. demoapp can afford all three; the part cannot, so
  `usb_radio_main.c` opens all three and MUTES the ones it does not
  need (`rxs_set_active`). A muted instance still consumes every sample
  -- it must, the raw ring is shared and indexed by each instance's own
  abs_n, so an instance that stopped counting would write the others'
  history at the wrong offsets -- and skips only the per-block
  detection, which is where the cost is. Unmuting rearms the search
  rather than resuming a state machine that was mid-frame when it went
  quiet.
- `phy.build` reporting a length it never renders means NOTHING else
  would notice if the generator then produced a different number of
  samples -- the station would believe it transmitted a frame the air
  never carried. `usb_radio_main.c` checks `g_tx_pulled` against
  `g_tx_total` at key-down (`tx_short`). Worth the check: the FIFO
  capacity arithmetic was written twice and the second copy passed
  `TXF_N - (w - r) - (w & (TXF_N-1))`, which with r = 0 is `TXF_N - 2w`
  -- it double-counts the write index against the free space and reaches
  zero once the FIFO is half full. `txs_pull` then returned 0, the
  caller read that as "frame finished", and the board transmitted a
  TRUNCATED frame. It hid at EXTREME (the first pull fills the whole
  FIFO) and for frames shorter than the FIFO, so the link bootstrapped,
  climbed to a rung whose frames are longer than the FIFO but pulled in
  pieces, and then stopped being decodable. One `tx_fill()` now.
- Carrier sense must be measured on LIVE samples, not on whatever the
  decoder has caught up to. demoapp accumulates over the samples it
  pushes into the receiver, which is the same thing there because it
  pushes in real time; on the part a single `rxs_push` can block for
  2.4 s, so the pushed stream runs seconds behind the air and energy
  detection reports the channel as it WAS. `usb_radio_main.c`
  accumulates in the 12 kHz tick and publishes the mean as one 32-bit
  store.
- `burst_window >= 2` is what engages burst ARQ at all (`station.c`);
  `burst_stream` alone does nothing. Both are ON in the radio firmware
  now that the three streamed-burst causes are fixed. The 224-s-frame
  hazard that once argued for OFF (`frag_size` fixed at engage, rung
  collapsing mid-transfer) was a symptom: the collapse was driven by
  those failures poisoning the controller.
- Streamed bursts DECODE across two boards (`burst_advance` driving
  `rxs_continue_burst`; `phy.receive_burst` stays NULL because it is
  only reachable from the frame-at-once `phy.receive` a streaming
  receiver never calls). The failure that looked like a channel problem
  had THREE causes, none of them the burst machinery, and none of them
  the clocks (`cport/bench/burst_repro.c`, `make burstrepro`, decodes
  8/8 under DAC/ADC requantization + DC + 56 ppm):
  1. `-DMAX_LLRS=1024` (copied from the small-frame bench builds)
     overflowed `g_d64` for any `frag_size >= ~100` -- silently, there
     was no guard. Host repro: 0/3 blocks at 1024, 3/3 at the default.
     `rx_stream.c` now REFUSES a header whose block exceeds
     `MAX_SYMS`/`MAX_LLRS` (type -2), and the radio build uses 4416
     (largest EXT frame), with `g_d64` placed in DTCM by the linker.
  2. Carrier sense was DEAD: the edit that was to call `note_busy_isr`
     from the tick had wrong indentation in its pattern and
     `str.replace` silently did nothing -- `g_cs_mean` stayed 0 and
     `channel_busy()` said idle forever. Caught by the beacon's key-up
     recorder (`cs=0` at every key-up where a quiet wire reads ~2e4).
     Assert every patch replacement, and record cs/floor at key-up.
  3. Block 0 of a stream carries the ack request BY DESIGN (for peers
     that cannot stream), so the station answers it immediately -- and
     with CS dead, B keyed its bitmap ack ~2 s into A's 9.75 s stream,
     dropped its own capture at key-up, and the walk decoded -30 dB
     noise. The fix is structural, not just CS: a receiver whose walk
     expects more blocks (`g_burst_left`) HOLDS its transmitter, with a
     15 s deadline so a peer dying mid-stream cannot mute us forever.
  With all three fixed: one 8-block stream acks 8 of 11 frags, the
  1200-byte file crosses byte-exact, `burst_blocks` 8 / `misses` 0, and
  the burst defaults (`burst_window`, `burst_stream`) are ON.
- BROADCAST on the boards is a THIRD walk, not `src/broadcast.c`. That
  file's `bc_receive` scans a whole recording, which a board never has;
  the firmware (`usb/usb_radio_main.c`) builds one group per keying
  (`bc_open_group`) and walks the received group with `bc_advance` over
  the STREAMING receiver, stepping blocks with `rxs_continue_burst`
  exactly as `burst_advance` does. Keep the invariants:
  * BCAST frames (`PKT_TYP_BCAST`, typ 6) are Data-shaped but carry NO
    link-control word, so `bc_advance` runs BEFORE `burst_advance` and
    `station_on_decoded` -- one reaching the ARQ reassembler would be
    read as a fragment.
  * A broadcast walk holds this station's transmitter AND pins its mode
    active (`g_bc_left`, in the poll_tx gate and in `follow_rung`), the
    same as a burst walk -- and therefore needs the same escape hatch,
    `BC_WALK_DEADLINE_MS`. Without it a peer that stops mid-group leaves
    the board permanently mute; the walk only advances on events, and a
    peer that stopped sends none.
  * One group is ONE keying and the yield between groups IS the
    carrier-sense gate; a receiver that heard broadcast traffic within
    `BC_RX_HOLD_S` holds its own transmitter, because the gaps between
    groups are not idle channel.
  * BROADCAST PTT HOLD (`config bc_hold`, UP_CFG 23, default ON;
    beacon `bc_held`): a stream keeps PTT keyed between its groups on
    mid-rail silence FED BY THE MAIN LOOP (`tx_silence`), not an idle
    ISR, so the starved-DAC watchdog still drops the pin if the firmware
    stops; the next group follows with no lead. Released at the
    stream's end, at an EOB (the stats reply needs the channel), after
    BC_HOLD_IDLE_MS (4 s) with nothing to send, after BC_HOLD_MAX_MS
    (40 s) of carrier -- below every peer carrier-sense constant (the FM
    squelch's 90-s quiet rebase) -- and on the host-gone reset. Groups
    keyed inside a hold count in tx_frames but not ptt_keyups; the
    beacon verdict reconciles keyups + held. The yield between groups
    below is what a hold skips; the 40-s ceiling gives it back.
    MEASURED on the radio stand (2026-11-28, SQL 0, 40 s of webvoice
    speech each way at rung 11, back-to-back arms): it engages (A 30 of
    31 groups held, one key-up for the stream) but buys no delivery --
    lost 22.9 / 44.6 % (A->B / B->A) held vs 28.9 / 13.9 % per-group,
    run-to-run spread larger than either. The loss is DATA-CRC failures
    inside frames whose headers decoded (beacon type -3 typ 6), i.e. the
    rung-11 ver-1 content failures (interleaver section), not keying.
    Rung 10 was worse (~70 %), rung 7 too slow for real time (2.3 s per
    2-frame group of ~1 s of speech).
  * Group size must be a power of two -- the SYNC descriptor carries
    log2(group) -- and is capped by air time (`bc_group_frames`): four
    26-byte frames are 9.2 s at rung 4 but over a minute at EXTREME,
    which would break the carrier-sense time constants above.
  * HOLD-AND-PROBE runs in the FIRMWARE (bc_poll_link): a broadcast
    with no explicit rung and an idle link is held while probes bring
    the ladder up, released at BURST_MIN_RUNG, dropped with a log
    after 180 s. It was first left host-side by design and the first
    real operator hit a silent half-hour EXTREME broadcast -- the
    negotiation belongs where the payload waits. An explicit `-r`
    still bypasses the hold. The probe IS the capability exchange when
    the peer is a stranger (`caps_kick`): same ladder movement as a
    LINK frame, and the record is filled before release, so `status`
    answers "who is out there" mid-broadcast and bcastfile warns if
    the known peer never declared CAP_BCAST (a peer that left the
    probes `unanswered` gets a plain LINK probe). The hold ALSO engages when the default rung is
    a DECAYED memory (ctl_diag req_age_s > 90 on entry AND on release):
    the staleness decay walks a remembered rung 12 down one rung per
    90 s of silence, and an operator 10 minutes after the last exchange
    got a 45-minute rung-7 broadcast from what one probe exchange
    refreshes to rung 12 in seconds. Loss accounting: a stream always
    starts at seq 0, so a FIRST lock at seq N counts N frames lost --
    the head loss gap arithmetic cannot see (measured: a first-group
    acquisition miss delivered 73267/73362 with "0 lost"); the sender
    logs its total frame count at the EOS group so the two consoles'
    numbers can be compared. The kick MUST be in poll_tx's early-out gate
    (`!station_has_traffic && !caps_kick && !caps_reply_due`): the
    kicked probe carries no traffic, and the gate silently swallowed
    it -- measured, a held broadcast probed 180 s with tx_frames 0.
  * The rung DECIDES WHETHER THE PEER IS LISTENING AT ALL, because
    active modes follow the negotiated rung (`follow_rung`), and the
    request decays toward EXTREME (one rung per `RX_STALE_S` of
    silence, charged when the station next BUILDS a frame). So the default
    (0xFF) is `ctl_tx_rung()` -- the rung we would send the peer a
    frame at, which IS the peer's own request and therefore the one
    rung it is certainly receiving on. Do NOT floor it: an earlier
    default floored `stats.last_rung` at `BURST_MIN_RUNG`, which
    turned "this link runs at EXTREME" into "broadcast at NORMAL", and
    a peer whose ladder had decayed heard the carrier at 1.1e8 and
    decoded nothing -- twice, with every counter healthy on both
    boards. An explicit `bcast -r N` is honoured as given, including a
    slow one: EXTREME is the only mode an idle station is guaranteed
    to keep active, so a beacon for strangers belongs there. bc_cmd
    logs the rung it chose (UP_EVT_LOG) precisely because "nothing
    arrived" cannot distinguish the two cases from the host.
  * BROADCASTFILE streams the file from the host in CHUNKS: bit 7 of
    UP_CMD_BCAST's ptype byte = more follows, bit 6 = continuation of
    the broadcast in flight (both clear = today's one-shot bcast, so
    old consoles keep working). The board's source buffer is 8 kB in
    DTCM, the host paces against `bc_free` in the status frame, and
    two rules keep the wire format honest: the EOS flag is only
    emitted once the host has said the stream is complete
    (`g_bc_complete`), and while chunks are still arriving only FULL
    groups are keyed -- a starved tail group would otherwise go out
    without EOS and the receiver's walk would never see the end. Raw
    bytes, ptype OPAQUE, same convention as socket-mode broadcastfile:
    every receiver stores rx_broadcast.bin. Three stream-boundary
    rules, each from a measured failure: an incomplete stream that a
    new bcastfile supersedes (or whose host stops feeding for 30 s) is
    CLOSED on the air with a zero-length EOS frame -- without one, the
    stale tail of the aborted stream lands in the next sink (measured:
    a 73 kB file arrived as 74027 bytes, the first 665 the previous
    run's groups); the host-gone timeout counts from the source
    RUNNING DRY, never from chunk gaps -- at rung 8 the drain is
    38 B/s and a healthy host's next chunk is ~27 s out, so gap-timing
    fired "host stopped feeding" three times into a live transfer; the start EVENT to the host fires once per STREAM,
    not per group SYNC (g_bc_evt_open, cleared by EOS or a
    2x-hold-time silence), so consoles reset their sink on every start
    they see; and the C console does exactly that reset.
    Clean-run reference: 73362 B in 22.3 min at rung 12, 3089 frames,
    0 lost, one start event, byte-identical.
  * BLOCK STATS (CAP_BC_STATS in the capability record): when the
    sender HOLDS a peer record with the bit, the stream is cut into
    ~45 s blocks, each ended by an EOB marker -- a dataless
    single-frame group (SYNC, dlen 0, no EOS). The sender then PAUSES for a reply window and
    the receiver answers with typ BCSTAT (frames ok, lost, SNR,
    desired rung); the sender logs it and RE-RUNGS the next groups --
    legal because every group re-announces its geometry. Invariants
    from the first live runs, both measured: the receiver's desired
    rung comes from the STREAM'S OWN SNR mapped through
    ladder_sens_db + 2.5 (ctl_tx_rung is the decayed chat memory and
    answered "rung 0" into a +22 dB stream), and a receiver whose
    reply would not FIT the window stays silent (r < BURST_MIN_RUNG:
    the first run keyed a 22-second EXTREME stats frame into a
    5-second window, the sender resumed mid-reply, and the collision
    cost the receiver the rest of the stream -- 497 bytes stored of
    8192). No record or no bit = classic silent broadcast, untouched.
    The FADING harness (`make bcfade`, the host twin of the whole
    block/stats machinery over an SNR profile the wire stand cannot
    produce) proved two control laws now in the firmware: a LOSSY
    block anchors its ask on the receiver's own last ask, never the
    SNR (survivorship bias: +22 dB measured inside a -5 dB fade),
    severe loss (>40%) goes straight to the floor; and NO REPLY where
    one was promised steps the sender down 2 rungs and shortens the
    next block to 20 s (silence is feedback). Measured: deep-fade
    delivery +32% over fixed-rung, mild +39%.
  * The stats EXCHANGE took five board-side fixes, each measured on
    the stand: (1) the SENDER must listen on the mode it broadcasts in
    (follow_rung knew nothing about broadcast; the mask read
    EXTREME-only mid-NORMAL-broadcast); (2) the reply window arms when
    the EOB's CARRIER DROPS, sized for the real chain (~9.4 s: peer
    commit + keying + reply air + our commit), not at group build; (3)
    the reply TRANSPORT is pinned to the NORMAL floor (BPSK 1/2
    decodes at any SNR the stream survives; the desired rung rides
    inside) and B logs "stats keyed"; (4) after EVERY own transmission
    toggle each active rxs instance off/on -- the capture stream
    stitches pre-tx to post-tx samples, detectors false-lock on the
    seam, and the rearm skip blinds them for the 1-4 s in which the
    reply arrives (chat never noticed; two of three replies lost); (5)
    the station must NOT key into a stats window the broadcast opened
    (g_bc_stat_wait holds poll_tx) -- a leftover chat frame defeated
    every FIRST exchange while later ones worked, which is why it
    masqueraded as a timing race.
  * A lost group is lost WHOLE: the loss is a missed preamble
    acquisition, and every frame behind it goes with it. Measured at
    rung 4 (4-frame groups, 9.2 s each): 24/24 groups over a
    12-broadcast run, 38/39 across the campaign; and a `-r 0` beacon
    reaches a board that has never exchanged a frame (EXTREME-only
    listening) byte-exact at +16.2 dB. ARQ hides this failure rate by
    retransmitting and broadcast cannot, which is exactly what
    `frames_ok`/`frames_lost` in the EOS event are for. The host twin
    of the SAME build-and-walk path is `make bcrepro` (in
    `make robust`) -- it decodes 6/6, so a group loss is an on-air
    acquisition miss, not a code path.
- The board LED is on **PA1**, and the pin was found by measurement,
  not by reading a schematic for a different board: these are
  STM32H743VI in **LQFP100** (`SYSCFG_PKGR` @0x58000524 reads PKG=0 on
  both), where port H is bonded out as PH0/PH1 only -- both taken by
  the 25 MHz crystal -- so PH2..PH15 do not exist and writing their
  MODER/ODR bits drives nothing. PA0, the obvious first guess, floats
  (input probe: follows an internal pull both ways); PA1 reads HIGH
  against an internal pull-down, which is the LED's own pull to VDD --
  it is ACTIVE-LOW (`LED_ACTIVE_LOW 1`; the solid state came out dark
  on the stand with active-high, and that is the one thing the beacon
  cannot see, so ask the eye). The
  finder is `make run-led` (`bench/led_test.c`, RAM-resident so flash
  is untouched; `LED_PIN=` / `LED_DEFS=-DLED_PORT_BASE=` to try
  another pin), and it blinks a four-phase pattern rather than a plain
  blink because a plain blink cannot be told from a power LED.
  `src/led.h` is the shared one-pin driver. Firmware states, highest
  priority first: 10 Hz transmitting, 2 Hz receiving (a walk is live,
  carrier sense reads busy, or a frame decoded within 500 ms), solid
  when a host program has attached (a COMMAND from the host, not the
  cable being plugged in), dark otherwise. `led_tick()` reads the
  carrier-sense verdict the transmit gate already computed
  (`g_cs_busy_seen`) -- do NOT add a second `cs_busy()` caller: that
  function carries the floor tracker, whose climb is defined per 40 ms
  window and per CALL SITE (see the 40x-too-fast climb above).
- PTT is **PB14**, active-high (`src/ptt.h`), keyed for EVERY
  transmission -- measured on the stand: board1 = JTAG `stmA` drives a
  Baofeng's PTT driver, heard by the HackRF only while high
  (`tools/baofeng/ptt_carrier_check.py`). PB14 is free only because USB
  is OTG_FS (PA11/12); a `USB_RHPORT=1` build would hand it to OTG_HS.
  Invariants: every key-up goes `tx_begin()` -> `tx_fill(0)` ->
  `tx_key_up()` and the drain site calls `ptt_key_down()` -- a site
  that sets `g_tx_on` by hand puts a frame into a radio that is not
  transmitting, and the beacon's `ptt_keyups != tx_frames` verdict is
  the check. `ptt_arm()` (the tail) lives in `tx_begin`, BEFORE the
  pre-fill, because a short frame exhausts its generator inside it
  (`test_ptt` pins this; arming at key-up drops the tail). The lead is
  served by the ISR as mid-rail WITHOUT consuming the FIFO -- the frame
  starts later, it is never cut -- and is not an underrun. `ptt_lead`/
  `ptt_tail` (UP_CFG 15/16) boot at 400 / 0 ms, the two-radio stand's
  values (`DEF_PTT_LEAD_MS`; the wire's 0 is `demoapp/wire.conf`, and
  the bench record was taken at 0). Two releases if
  the firmware stops: the ISR drops the pin after 1 s of starved DAC
  while keyed (`ptt_cuts`), and `startup_flash.c`'s Default_Handler
  calls the weak `fault_safe_state()`. Keep both: a keyed radio behind
  a dead firmware is on the air until the radio's own time-out.
  MEASURED on the Baofeng: the pin is held exactly lead + frame + tail
  (beacon `ptt_last_ticks`, zero drain latency) and the radio stays on
  the air 0.20-0.36 s past release. A TAIL is only safe if the PEER's
  lead covers it -- a station replies `turnaround/2` = 150 ms after
  decoding and we are deaf while keyed: tail 200 vs peer lead 0 lost
  every ack and walked the ladder to EXTREME; vs peer lead 300, 7/7
  first time. Two radios: ~400 ms lead on both, tail 0. The lead also
  has to cover the RECEIVER's squelch opening, because EXTREME needs
  nearly its whole preamble: a clean frame replayed through interf_rx
  reads 16.2 dB whole, 7.4 dB missing its first 0.4 s, -5.7 dB at
  0.6 s, no decode at 0.8 s. A late-starting recording looks exactly
  like a bad channel (it cost an evening of radio-path suspects).
- The receive input is SELECTABLE (`config rx_input`, UP_CFG 17): 1 =
  PA0 (ADC1_INP16, a radio's audio through `tools/baofeng/kicad`'s RC
  front end; the boot default since 2026-12-02), 0 = PA6 (the
  board-to-board wire, a DEBUGGING setup -- `demoapp/wire.conf`). The
  stand has had no wire since 2026-12-01, and a board booting on PA6
  heard nothing at all: a run without `radio.conf` read as a dead link.
  The boot values (`DEF_RX_INPUT`, `DEF_PTT_LEAD_MS`,
  `DEF_MIC_GAIN_DB` in `usb_radio_main.c`) are `radio.conf`'s, so a
  reset or flash leaves a board on the radio. PA0 because it is
  MEASURED free on these boards (the LED hunt found it following the
  internal pull both ways). Both channels are preselected (PCSEL) and
  timed (SMPR1/SMPR2) at init, and the tick switches SQR1 between
  conversions only with ADSTART clear, so a switch is one register
  write. `beacon_t` is append-only and `radio_beacon.py`'s FIELDS
  mirror it; the image and the reader come from one tree, so fields
  carry no version tags (the 0x52xx tags that told an older image's
  trailing memory from a field were removed 2026-12-09). Verified on board1: channel 16 / 3 applied, distinct noise on each.
- The radio MIC output is DAC channel 2 (PA5), written with channel 1
  in ONE DHR12RD store (`DAC_OUT`) at every DAC site -- tick, lead,
  underrun, init and the mid-rail park -- so the two pins never
  disagree; a new site that writes DHR12R1 alone would leave the radio
  holding a stale sample. PA3 is the AIOC network's attenuator leg:
  open-drain, driven LOW before it becomes an output (never a line-
  level glitch), `config mic_boost` (UP_CFG 18) releases it.
  `config mic_gain` (UP_CFG 19, whole dB -40..0, boot -6 for a Wide
  channel's limiter; 0 on the debug wire) scales channel 2
  ONLY, in the tick, by a Q15 factor the main loop computes (no libm)
  -- the sample site writes the two channels separately for that;
  every other site (lead, underrun, park) is mid-rail on both.
  `config chirp <ms>` (UP_CFG 20) is an ACTION: one linear 280-2700 Hz
  sweep at a frame's RMS through the SAME transmit path. It is a
  second transmit SOURCE beside the modem generator, and tx_fill reads
  only through tx_src_live/tx_src_pull/tx_src_close, so the FIFO
  arithmetic stays single. It keys PTT and counts in tx_frames/keyups,
  but `g_tx_is_test` keeps its end away from station_on_tx_end (which
  would arm a reply timer for a frame that never existed). PA2 is NOT
  a DAC pin on this part (only PA4/PA5) -- the first wiring put the
  network there. PA2/PA3/PA5 measured free on both boards (pull test,
  2026-11-17); verified on board1: EN1|EN2, DOR1 = DOR2 = 2048 idle,
  PA3 OD out, ODR follows mic_boost.
- Every carrier-sense TIME CONSTANT must exceed the longest frame the
  station can emit, and on the boards that used to be 224 s: frag_size
  is fixed at engage, so a burst engaged at rung 10 (203-byte frags)
  that collapsed to rung 0 sent 224-s EXTREME frames. Those violate the
  60-s rebase AND the floor climb (which crosses the 9x busy threshold
  after ~176 s of continuous signal) -- the peer then keys over the
  frame, and the link death-spirals with both boards healthy. Fixes,
  all three: CS_REBASE_S 300 on the boards; poll_tx DISENGAGES a burst
  whose next fragment would exceed BURST_FRAG_MAX_AIR_S (45 s) at the
  CURRENT rung (diag ST_EV_BURST_REFRAG; cur_bulk falls to the legacy
  air-capped path and burst re-engages when the ladder recovers); and
  burst_send_stream refuses a stream over BURST_WIN_MAX_AIR_S at the
  current rung.
- Carrier sense needs a WARM-UP GATE on both the producer and the
  consumer. Gating only the ISR feed leaves g_cs_mean at 0 through
  warm-up, and channel_busy() -- called every 1 ms from boot -- reads
  that zero and snaps the floor to its 25.0 clamp; the real quiet wire
  then reads busy forever. Measured to the millisecond, twice: both
  boards' first-ever key-ups at ms=300031/300029 = CS_REBASE_S exactly.
  channel_busy() returns idle and leaves the floor alone until
  g_ms >= 1000.
- The receive front end is DC-BLIND BY CONSTRUCTION: the firmware ISR
  runs every ADC sample through `src/dcblock.h` (one-pole blocker,
  7.5 Hz corner, integer-only) BEFORE the capture FIFO and carrier
  sense, so no input operating point -- parked peer DAC, AC-coupling
  bias network, ground offset -- can reach the busy logic. Verified:
  -0.02 dB at 300 Hz, a +12000 DC step settles in 117 ms, and the
  decode matrix passes 8/8 at DC +-18000.
- Carrier sense lives in `src/csense.c` (shared, host-testable), NOT in
  the firmware: `make cstest` replays every measured field failure as a
  scenario regression (boot latch, parked DC bare vs through dcblock,
  45-s busy hold, frame/gap cycling, DC-step transient). `make robust`
  is the receiver-reliability gate: cstest + the input-abuse decode
  matrix (DC/steps/clipping/hum/impulses/stuck-converter through
  burst_repro). The DEMODULATOR passes the whole matrix even bare --
  every field failure of the stress campaign lived in carrier sense,
  which is why CS gets the scenario suite.
- FM NOISE SQUELCH in carrier sense (`csense.c`; beacon `rx_colour`
  bits 3-4). An FM radio with its squelch OPEN is loudest with nothing
  on the air. The stand measured idle hiss at rms 13400 and a received
  frame 9 dB under it, which INVERTS the energy detector: each peer
  carrier's quieting pulled its floor down, and the returning hiss read
  busy for the 300-s rebase. Both boards held their transmitters (0/6
  messages).
  * Detection works like a radio's own noise squelch (the BK4819's
    "Ex-noise"): the discriminator noise above the voice band QUIETS
    when a carrier is present.
  * The feed (ISR, integer) runs a 6th-order elliptic high-pass, flat
    from 3.6 kHz and -56 dB below 2.9 kHz, into an 85-ms average.
  * A frame has nothing above 3.3 kHz. The hiss there is 23-34 dB over
    the converter's floor. The QUIETING is not always deep: 25 dB on A
    one morning, 8 dB (median) on A and 9.5 dB on B that evening --
    under a carrier the far radio's own transmit noise (its mic line,
    pre-emphasised) comes through above 3.6 kHz. Idle hiss is steady:
    the quietest 1 % of its 85-ms averages are 1.9-2.9 dB under the
    median.
  * The first try, a 4th-order 3.2 kHz filter, let the frame's 2-2.7
    kHz content leak in and saw only 10 dB.
  * Every 40 ms the module tracks two levels: the floor (drops at once,
    bounded below at 8, climbs only 2x per 6 h; it starts at the
    measured converter level ~64) and the hiss (from windows 18 dB over
    the floor -- and, after a 25-window acquisition, only from those
    within 3 dB of the current hiss level, CS_HF_LEARN).
  * The hiss must NOT learn from a carrier's windows. They sit 18+ dB
    over the floor too, so the first rule took them as hiss and the
    estimate sank to the frame's own level within ~2 s: the quieting of
    a long frame vanished. A hiss that really drops more than 3 dB is
    caught by the 90-s quiet rebase.
  * The floor is the CONVERTER's noise, a hardware constant; keep its
    climb multiplicative and SLOW. A linear climb rose to within 18 dB of
    300x louder hiss in 20 s. 2x per 10 min lost board B's weaker hiss
    (~38 dB vs A's ~50) after ~40 min of idle: the verdict released, and
    the inverted energy detector held B for its 300-s rebase (6 messages
    queued, none sent). `cstest` scenario 12 catches this (an hour of
    B-level hiss).
  * A squelched radio's frames can sit 18+ dB over the floor as well
    (their HF is the far radio's transmit noise), so they DO count as
    hiss. Only the time constant below keeps a squelched radio out of
    FM mode, and a long EXTREME train on a squelched radio can still
    flip it -- one reason the receive gate has a strong-preamble pass.
  * "Open-squelch FM" needs hiss most of the time: on after ~10 s, off
    only after ~3 min without it, so a 45-s frame cannot flip it.
  * Busy = quieted 5 dB under the hiss for 80 ms. Release at 3 dB under
    it for 80 ms. It was -8/-5 dB, set on the 26-dB morning; at 8 dB of
    quieting 39 % of A's carrier windows then read idle. A quieting held
    90 s is a closed squelch and gets rebased.
  * Otherwise the energy detector decides, unchanged.
  * Measured on the SQL-0 recording: busy exactly B's carrier (4.4 s,
    was 64 s). Busy comes 240 ms into the 0.4-s PTT lead; idle comes
    80 ms after the carrier ends.
  * `cstest` scenarios 7-14; the shipped verdict fails 8 and 9, the
    10-min floor climb fails 12, and either the old hiss learning or
    the old -8 dB threshold fails 13 (an 8-dB-quieting 45-s carrier).
- RECEIVE GATE (`rx_stream.c` "RECEIVE GATE", `rxs_set_gate` /
  `rxs_carrier`; firmware `config rx_gate`, UP_CFG 22, default ON;
  beacon `rx_gate`/`rx_gated`). An IDLE receiver commits nothing: a tone
  peak may start a frame (or preempt one) only if carrier sense saw a
  carrier when the peak's tone field began and still does. Why: an
  open-squelch FM radio's hiss made the receivers commit every ~3 s
  even with the coloured-noise mode, each a stretch of deafness and at
  EXTREME a data block of tens of seconds. Invariants:
  * TIME-ALIGNED, not "now". The receiver can run seconds behind the
    air after a commit, so the tick stamps one bit per 256 CAPTURED
    samples beside the FIFO (`g_car_bits`, `cs_carrier()` on each
    sample's own running averages) and the receive loop pushes each
    chunk with its bits (`rxs_carrier`). `cs_busy()` -- the transmit
    gate's verdict, not called during walks or TX, and only at 1 kHz
    from a main loop that blocks 2.3 s in a commit -- is NOT the source.
  * `cs_carrier()` judges only where it can: FM mode -> quieted 5 dB;
    a QUIET input (energy floor < CS_GATE_QUIET 1e6) -> 64x the floor
    (the verdict's 9x flickered on a squelched radio's idle, which
    wanders 10 dB); anything else (SSB-like loud noise, an FM radio
    before its hiss is learned, the first second) -> always 1, gate
    OPEN. Energy cannot see a frame under such noise.
  * The flag may rise up to GATE_LATE (0.3 s) into the tone field (the
    noise squelch's delay with no PTT lead) and may flicker up to
    GATE_HANG (0.5 s) inside one transmission.
  * A preamble >= GATE_STRONG_X (512) x thr^2 passes WITHOUT the flag
    (gate 1; gate 2 is strict, for tests): carrier sense can misjudge
    an input, and a gate that trusted it alone makes the board deaf.
    Measured over all six stand recordings: commits on noise scored
    1..105 x thr^2, every decoded frame >= 944 x (NORMAL >= 1953).
  * Only the search and the challenger are gated; a decode in progress
    and burst/broadcast walks never are. The library default is OFF
    (demoapp, host tools, every golden test unchanged).
  * Replay (`interf_rx -g`, the firmware's stamping over a recording
    with the own-TX gaps cut): the same frames decode with the gate on
    as off on all six recordings; every EXTREME false start on idle
    input is refused; the NORMAL attempts that remain are under real
    carriers (the peer's 27-s EXTREME frame).
  * On an SSB radio (white receiver noise) FM mode can engage falsely
    -- white noise has HF above 64x the floor -- and the gate then
    passes only strong preambles: set `rx_gate 0` there.
  * ON THE BOARDS (2026-11-27, SQL 0): steady idle hiss made 0 failed
    starts per ~4-min window with the gate on AND off -- the
    coloured-noise mode already suppresses those, so the gate's idle
    work is the first minutes after a reset (9 / 6 starts refused while
    the noise shape was learned) and the edges of traffic (25 / 40
    refused across a 20-message A->B run, which delivered 20/20, median
    3.1 s, both beacons clean). An idle A/B shows nothing; count
    `rx_gated` and failed events around traffic instead.
  * Regressions: `test_stream` "receive gate" (strict refusal, lead,
    late flag, stale carrier, strong pass), `cstest` 13-14.
- RECEIVE STATE (`usb_radio_main.c` `rx_state_tick`; beacon
  `rx_state`/`rx_dropped`; protocol §3.7). The radio board is IDLE --
  every receiver muted through `follow_rung`, transmitter held -- unless
  a host program is attached, and RECEIVING otherwise. Why: with no host
  the board still decoded and ACKED the peer's messages into a 4 kB USB
  queue nobody read (lost, while the sender believed them delivered),
  and noise could start frames and block the main loop for nobody.
  Invariants:
  * Attached = a command within RX_HOST_GONE_MS (10 s) and no goodbye
    since. NOT the LED's 3 s: the main loop blocks ~2.3 s in one commit
    and the pings queued behind it arrive together, and a liveness gap
    must not reset a board mid-frame. Every host program pings at 1 Hz
    (both consoles, board_bench, audio_tap, kiss_bridge, ip_tun,
    voice_bcast's keepalive thread; `OfdmModem.events()` pings on every
    call) -- a new host tool that goes quiet for 10 s loses its traffic.
  * Leaving RECEIVING RESETS the transfers (`station_drop_traffic`, plus
    the broadcast source/hold/stats state and the walks): queued and
    in-flight messages and every owed reply are dropped. The first
    version instead stayed RECEIVING until its own traffic finished, and
    on the stand a console that quit with a message unacked left the
    board keying it into the NEXT session ("send without any message").
    A frame on the air is CUT (generator closed; the 2048-sample DAC
    FIFO drains in 0.17 s, then the normal end path drops PTT; `g_tx_cut`
    keeps it out of `tx_short`) -- an EXTREME frame would otherwise key
    for up to 45 s after the host left. The link identity (seq,
    ladder, peer record) is kept on purpose -- a reset seq can land on
    the peer's last one and be taken for a duplicate -- and partials are
    abandoned by the give-up rules (seq jump, poisoned burst id).
    `test_link` "drop traffic" pins it; each removed clear fails it.
  * A broadcast cut off with groups on the air stays "incomplete", so
    the next `bcast` closes it with an EOS first (the superseded rule);
    one that never keyed is dropped silently.
  * A muted detector does not learn, so the noise shape restarts after
    each IDLE period; the receive gate covers that first minute.
  * Measuring an idle channel now needs a console attached; a board
    alone reads `listening none`.
- The IDLE DAC must be PARKED AT MID-RAIL explicitly (usb_radio_main
  tx-end path). The tick only writes the DAC while transmitting, so
  without the park the pin HOLDS the frame's last sample -- anywhere in
  +-0.9 V -- until the next transmission. Decoding never notices (bin 0
  unused, DC-blind) but the peer's carrier sense reads mean SQUARE: a
  park 0.83 V off mid-rail puts a constant 2.7e8 on the peer's cs, its
  floor glues to it, and the level changes with every frame's final
  sample. This manufactured every "flaky wire" symptom on the stand --
  wandering DC levels, heal-and-relapse, power-cycle "fixes" (fresh
  dac_init parks mid-rail until the first frame ends). The diagnostic
  signature is cs nearly CONSTANT (+-0.4%) across seconds while frames
  still DECODE fine; the raw capture ring (g_cap over JTAG) settles it
  in one read (stdev ~27 at a fixed mean = a parked/floating level,
  stdev ~11000 = signal). Suspect the park/bias before the wire.
- The CS floor's climb rate is defined PER 40 ms WINDOW (demoapp's
  cadence), not per call: `channel_busy()` runs at 1 kHz on the boards
  vs ~25 Hz in demoapp, and multiplying per call raised the floor 40x
  too fast. Climb only when 40 ms have elapsed.
- Which modes are active follows the NEGOTIATED rung (`follow_rung`),
  and two extras are kept alongside `ladder_mode(ctl.my_req)` for
  reasons that are not optional. EXTREME always: it is rung 0 (the
  bootstrap), it is where the ladder decays to after RX_STALE_S of
  silence, and it is what a peer that cannot hear us falls back to.
  And the mode we LAST DECODED on: my_req is a request, not an
  observation, so between raising it and the peer acting on it the peer
  is still transmitting at the old mode -- dropping that mode
  immediately would make us deaf for exactly the exchange that would
  have confirmed the change, and the link would oscillate. Measured on
  the wire: both boards idle on EXTREME alone (one detector), and after
  the ladder climbed to my_req 9/7 they listen on NORMAL+EXTREME, with
  cap_overruns 0 throughout. The other half of the contract is the
  SENDER's: the request a board listens on (`ctl.req_sent`, the one it
  last SENT) moves only when the station builds a frame, so a
  silent receiver keeps listening on its last request's mode while the
  sender's view of that request decays one rung per 90 s. Every rung
  the sender picks on its own -- that decay, the 2-loss drop, the cap
  from the peer's report, the class margin -- goes through `link.c`
  `hearable` (twin `link.py` `_hearable`): held at the lowest rung of
  the requested mode, EXTREME only when the controller says 0. Measured
  without it (radio stand, 2026-12-02): 15.4 min after the last
  exchange a rung-12 request had decayed to rung 2, ROBUST; the
  receiver on NORMAL+EXTREME logged 8 failed NORMAL headers on the
  frame, its own reply (request now decayed to 0) went out at ROBUST to
  a peer by then on EXTREME alone, and nothing got through until a
  4-loss drop reached EXTREME. demoapp opens all three modes and could
  not show it; the parity trace pins the rule in both twins.
- A RAM bench inherits the machine state of the firmware it displaces,
  and the M7 vector table lives in CACHED SRAM. `vectors_set`/
  `vectors_install` (`cport/target/vectors.c`) MUST clean by MVA
  (`vect_flush`): `DSB` orders accesses, it does not clean, and an
  exception vector fetch reads MEMORY, not the D-cache, so a new entry
  sits in a dirty line while the hardware still fetches the old one.
  Measured on the two-board stand (`make -C cport link-run`): the
  receiver took its first TIM6 interrupt into the STRAY handler, which
  masked IRQ 54 -- ISER1 0, ISPR1 pending forever, isr_count 0, run
  loop spinning. Reading the table over JTAG showed the CORRECT
  handler, because the line had been evicted by then; that is what
  makes this look impossible. The transmitter role never saw it --
  `build_frame()` runs between install and first interrupt and evicts
  the line in time, so the SAME binary on the SAME board failed only in
  one role. Same root cause is why `vectors_irq_enable` clears ICPR
  before ISER: ISER3 bit 5 (OTG_FS) is still set at image entry, so a
  stale pending interrupt would be taken first and get its source
  masked. `SCB_CCR` read 0x00070200 (DC set) on the stalled board.
- Comparing the two boards' TIM6 clocks CANNOT measure their
  sample-rate offset and will confidently report 0 ppm: each board
  measures TIM6 against its own DWT and both come off the SAME PLL, so
  the ratio is exact on each board and identical between them however
  far apart the crystals are. Measure it on the wire instead, from the
  spacing of consecutively decoded frames. With 2 frames in the
  54000-sample window that is a BOUND (+-56 ppm), not a figure.
- `link.py` (controller/ladder/LC word) and `station.py` (full station: QoS
  queues, ARQ, simplex channel access) are the link layer;
  `experiments/simplex_session.py` is their system test. Invariants: every seq
  value (2 bits, 0..3) is legitimate — "nothing received yet" is
  `last_rx_seq is None`, never a magic value; a reply timeout only counts as
  a loss when the channel is idle (a busy channel means the peer may be
  answering at a slower rung); stations reply only to frames that carried
  data (no ack-of-ack loops).
- SYSTEM BAND (`modes.SYSTEM_BAND_BINS` = bins 7..29, 656-2719 Hz;
  `make_modem(..., band_bins=)`). Every link mode, the fixed model, the C
  ROM (gen_vectors takes everything from `make_modem`) and the boards use
  it; `FullOFDMModem()`/`Transceiver()` keep the article's bins 3..25, so
  the reproduction is untouched. Why: measured end to end through the FM
  radios (`tools/baofeng/band_response.py`, the board's test chirp with
  `config chirp_lo/chirp_hi`), the article band's group-delay spread is
  47 ms (the 300 Hz sub-audio high-pass) against a 2.67 ms cyclic prefix
  -- ISI that failed rung-11 frames by CONTENT, the same message on every
  retry; bins 7..29 measure 1.1 ms. Invariants:
  * Shift by a MULTIPLE OF 4 bins only: the Newman combs sit at
    bin_center -6..+8 and need bin_center = 2 (mod 4) -- tone field A is
    stored as a 32-sample block in C (`gen_vectors` asserts the
    periodicity). Everything else (pilots, ZC, masks, reach band, search
    words) follows from the band.
  * The TX clip-and-filter low-pass follows the band
    (`OFDMModem.tx_lpf_hz` = top bin + 7 bins: 3000 Hz for the article's
    band exactly, 3375 Hz for the system's). A fixed 3 kHz cut a moved
    band's top carriers (the 33-tap fixed FIR is -1.4 dB at 2.72 kHz).
  * The gen_vectors rule `$(GEN): gen_vectors.py` does NOT see changes
    under ofdm_phy/: run `gen_vectors.py` by hand after any band change.
  * `test_stream` "dead carriers" moves its simulated radio high-pass up
    with the band (DEADCAR_SOS) so the interleaver check keeps its teeth,
    and checks that the REAL edge (RADIO_HP_SOS, 315 Hz) costs the system
    band nothing.
  * An SSB channel (sdr_driver, 300-2700 Hz filters) now cuts the top
    carriers: the system band is chosen for the FM stand.
  * MEASURED on the stand after the move (2026-11-28, same runs as on the
    article band): rung 11 delivered 4/4 messages in 4 transmissions each
    way (7 for 4 before, the same message failing every retry); per-carrier
    SNR 24-29 dB on every carrier (6-21 dB before, the lowest carrier
    6-11); post-flash warm-up 70 s with the handshake both ways (434 s,
    none); webvoice speech, 40 s each way at rung 12: 0.0 % lost, 68/68
    frames both ways (14-45 % lost before). `results/radio_captures/
    2026-11-28_band7_r11_NOTES.txt`, `results/board_bench_band7_speech.*`
    (repeated in `_speech2`: 0.0 % lost, 68/68 frames each way again).
- `modes.py` defines SNR-adaptive presets (NORMAL 4×/ROBUST 16×/EXTREME 64×
  tiling → ≈ −7/−13.5/−19 dB sensitivity). Constraints: `detect_fft_len` must
  divide the tone-field lengths (`newman_tile·fft_bins`); each mode's
  `zc_root` must stay distinct (the preamble root IS the mode signal for
  `demod_frame_auto`); modes with `sym_tile > 4` use the per-symbol
  frequency-search demodulator, whose `freq_range` must cover worst-case
  preamble CFO error (±25 Hz for EXTREME). Detection thresholds were tuned
  against noise-only false alarms (0/20) — don't lower them casually.
- QoS air-time payload caps must be judged on the **whole frame**, not on
  the payload's own transmission time: at EXTREME the fixed preamble+header
  is 16.8 s, above every QoS budget, so the rate-based cap alone fragmented
  a 22-byte message into six 5-byte frames (~4x the air time). `payload_cap`
  (`station.c`) / `_payload_cap` (`station.py`) return the full 27 bytes
  whenever `estimate_air_time(rung, 1) >= budget`; keep both twins in sync.
- Energy-based carrier sense (`demoapp/app.c`) cannot distinguish a long
  frame from a raised noise floor by level alone — the floor tracker drops
  instantly but climbs 0.05%/block, so a sharp SNR drop used to freeze
  carrier sense at BUSY for ~82 s (and a timeout on a busy channel is
  deliberately not a loss, so the ladder did not adapt either). The bound
  is `CS_REBASE_S` (60 s > the 38 s longest frame): sustained energy past
  it is re-baselined as the new floor.
- `demoapp/sdr_driver.py` presents the same socket devices as `driver.py`
  but over SSB on a real SDR; its `--selftest` and `--loopback` cover all
  the DSP without hardware. Two levels that are easy to get wrong: the TX
  drive (`--tx-ref`, the audio peak mapped to the DAC full scale — the C
  transmitter reaches int16 full scale, so anything lower clips against
  the int8 rail and nothing decodes) and the time scale (the SDR path is
  ~20x the virtual channel's cost, so ~2x is the ceiling, not 25x).
- Reading a board's SERIAL STRING must be retried, and the retry must
  clear pyusb's cache. Two separate failures, both measured with two
  boards attached: a control transfer issued while the device pushes
  bulk transiently fails (3 opens in 12 raised
  `ValueError: no langid`, which reads like a permission problem and is
  not), and pyusb caches a FAILED langid fetch as `()` so every later
  `get_string` on that device object raises instantly -- a retry that
  does not reset `dev._langids` is a no-op, which is why a first fix
  still failed the first open in twelve. The budget (10 x 300 ms in
  both hosts) is sized by the board's worst blocking decode, 2283 ms,
  the same figure that sizes the write timeout. `host/_read_serial` and
  `usb_host.c`'s loop are the two places; `host/test_modem.py` pins the
  behaviour without hardware.
- `stream_air_time` comes from `tx_burst_len`, the BUILDER, not from a
  model. The model it replaces was wrong three ways, all in the same
  direction: `estimate_air_time(rung, 0)` is not the fixed cost (a
  36-bit packet still fills data symbols, and those were subtracted from
  every block), callers pass the FRAGMENT size while a block carries
  `BURST_SUBHDR + fragment`, and the ZC resync symbols were not counted.
  A window it called 28.6 s was really 37.0 s, so
  `BURST_WIN_MAX_AIR_S` -- whose entire purpose is "a single
  transmission must never outlast a plausible fade" -- was enforced
  against a figure 23 % short. Rung 12 with 200-byte fragments and
  window 16 is 26.2 s and still passes; rung 10 at window 16 is 39.2 s
  and is now correctly cut down.
- The broadcast default rung goes through `station_tx_rung()`, never
  `ctl_tx_rung()` directly: the controller's answer still has to pass
  the operator's ceiling and the PEER'S DECLARED maximum. Calling the
  controller directly ignored both, so a peer that declared "nothing
  above rung 6" got a rung-10 QAM16 broadcast train it could not decode,
  with every counter healthy on both boards.
- SPREADING INTERLEAVER, header ver 3. Twins: `interleaver.py`
  `spread_interleave` (float/fixed `fec="cc2"`) and C
  `spread_interleave_u8` (`TX_FEC_CC2`). The C stations build EVERY
  link, broadcast and BCSTAT frame with it; the article's transpose
  stays the Python default, the only interleaver the article checks
  see, and the callsign beacon's (the article's own packet).
  * Why: the transpose turns a dead subcarrier into a CONTIGUOUS
    128-coded-bit hole whenever R = n_syms*mu is a multiple of 64 (a
    50 %-dense window at R % 64 == 32). Over an FM radio's sub-audio
    high-pass, decode success went by frame LENGTH, all-or-nothing:
    57-byte QAM16 R1/2 failed, 77 B passed, and R2/3 the reverse.
    Measured over the real radios.
  * The map: coded i goes to (617*i) mod n. 617 is prime (a permutation
    below 617 symbols) and 41 mod 64 (consecutive bits >= 4 carriers
    apart). It came out best of the candidates at the FEC level, with
    PER about halved under fading and dead carriers.
  * Cost: 491, and transpose-then-LCG, were worse. At most ~0.1 dB on
    the article's synthetic channel at QPSK R1/2 (pooled p ~0.01; the
    fresh replication alone was n.s.).
  * Signalling: `fec` = ver - 1 everywhere in C (1 = LDPC). Every C
    receiver still decodes ver 1-3 -- the golden vectors and the
    article's frames are ver 1 -- and refuses any other ver.
  * When it is used: always, by the build callbacks (`usb_radio_main.c`
    `phy_build`/`phy_build_burst`, `demoapp/app.c` the same), and by
    the broadcast group and BCSTAT builds. It was negotiated through a
    record bit (`CAP_IL2`, bit 6, RETIRED -- never reuse it) with CAPS
    frames, broadcasts and BCSTAT held at ver 1 for older builds, until
    2026-12-09. The broadcast harnesses (`bcrepro`, `bcsoak`, `bcfade`,
    `burstrepro`) build ver 3 as the firmware does: 6/6, 720/720,
    adaptive 5316 vs fixed 4107 B (4865 / 4012 at ver 1, one seed).
  * Regressions: `test_stream` "dead carriers" (cheby1 SOS from
    gen_vectors; ver 1 must FAIL as the control, ver 3 must decode);
    `test_rx`/`test_bits` goldens; `test_link` "ver 3 link" (the whole
    exchange, records included, through the real builder).
- ACK RUNG CAP (`station.h` `ST_ACK_RUNG_MAX` = 7, Python
  `ACK_RUNG_MAX`). No-data acks, bitmap acks and CAPS records go at
  min(control rung, 7). Data frames are not capped.
  * Why: on the radio stand, the high-pass made rungs 9, 11 and 12 fail
    by frame CONTENT, at every length and at any SNR (a distortion
    floor). An ack is resent identical, because a one-way transfer
    varies only its 2-bit id. Its sender never times out on it, so
    nothing adapted.
  * Measured: B->A stalls of 70-150 s every 3rd-4th message, ending
    only when B's ladder fell to EXTREME.
  * Rung 7 decodes every content under both interleavers. Rung 8 is
    clean only under ver 3 -- which every frame now uses, CAPS records
    included, so 8 is a candidate; it stays 7 until the stand measures
    it.
  * Do not raise the cap to "rung - 1 for margin": the control class
    already does that, and it is the wrong kind of margin.
  * The reply budget assumes the capped rung for an ack reply. An
    uncapped peer answers faster, so the budget stays conservative.
  * Regressions: `test_link.c` "ack cap" (fails with the cap removed)
    and `experiments/retry_limit.py`.
- RECEIVE AUDIO TAP (`src/audtap.c`, key 5 `audio_tap`, `EVT_AUDIO`;
  host `host/audio_tap.py`). It records a board's input over USB
  instead of dumping the 5.5 s `g_cap` ring over JTAG (200 s per board,
  halted). Invariants:
  * The tap reads `g_cap` through its OWN index and never moves
    `g_cap_r`. Do not feed it from the receive path: `rxs_push` blocks
    ~2.5 s at a commit and then catches up at ~20x real time, so a tap
    there sheds exactly around frames.
  * The FIFO index stands still during own TX and overruns, so the ISR
    counts every tick (`g_tick`) and records a SEAM (index,
    tick - index) wherever that offset changes (`audtap_note`). Frames
    carry the first sample's tick and never span a seam.
  * It stages a frame only while the 4 kB USB ring keeps room for a
    full `EVT_MESSAGE` plus a status. `usb_modem_tick` does NOT retry a
    message that finds no room; it is lost after the station acked it.
    The static assert on `TAP_ROOM` holds that line.
  * `test_tap` simulates ISR, transmissions, overruns and a lagging
    host, and checks every sample against its tick.
  * HOST reads need long timeouts and one reader thread per board. A
    pyusb bulk read that times out mid-transfer throws away the bytes
    it had received. Measured with one loop polling both boards: 5 ms
    lost 45 of 391 tap frames in 6 s (10103 parser resyncs); 50 ms
    still lost about 1 in 1300, because a 4096-byte read outlasted its
    timeout. `audio_tap.py` uses 1 s per board thread.
- RETRANSMISSION LIMIT (`station.h` `ST_MAX_TRIES` = 8, config key 21
  `max_tries`, 0 = unlimited; Python twin `station.py` `MAX_TRIES`).
  There used to be none: on the radio stand a board whose peer had gone
  (radios off) re-keyed one 44-s EXTREME fragment every ~70 s for two
  hours, and only a reset stopped it. Invariants:
  * Count TRANSMISSIONS, not timeouts. A peer frame that acks nothing
    still clears `await_until`, so a one-way link retransmits without
    ever timing out (`test_retry_limit_one_way`). The count is per
    stop-and-wait fragment (`pending.tries`), or per ack-requesting
    window or probe (`btx.tries`, reset by ANY bitmap). CAPS keeps
    `CAPS_TRIES`. `enforce_limit` runs in the timeout path (so the drop
    is reported at once, not after the hold-off) AND before every
    transmission.
  * A drop sets `peer_lost`, which gives every later message
    `ST_LOST_TRIES` (2) until any frame of the peer's is decoded.
  * Hold-off: from the 2nd consecutive timeout, `not_before` adds 1x,
    2x, then 3x the station's own last frame's air time (`last_air_s`,
    set in the `station_poll_tx` wrapper). It does NOT draw from the
    rng, so seeded runs keep their backoff sequence. Separate from
    `rto_backoff`, which stretches the listen window.
  * A mid-message give-up SKIPS a sequence number (`seq_jump`), and the
    receiver discards BOTH partial reassemblies on any new seq other
    than last + 1 (`rx_seq_check`, `stats.rx_discards`). Without it the
    next message is appended to the dead one's head and delivered as
    one. This only works because everything else keeps "+1" true. CAPS
    frames take a seq, so none goes out while `legacy_partial()`; an
    owed reply waits, and a kick is not cleared then. `seq_jump`
    rewinds every legacy message in flight to byte 0, because the peer
    drops both streams. A burst that takes over a legacy-started
    message (the ladder climbed mid-message) resends from byte 0 into
    `assembly[0]`, the legacy bulk buffer, so it takes the jump too, and
    the receiver drops a legacy bulk partial when a new transfer's first
    block lands. Do NOT "fix" that takeover by refusing to burst a
    started message: a file part begun at the EXTREME bootstrap would
    then finish in 32-byte stop-and-wait fragments.
  * An abandoned burst id (give-up, REFRAG, `station_abort_bulk`) goes
    into `btx_poison` and is skipped at engage until a bitmap proves the
    peer's `brx` moved on. Otherwise the 2-bit id wraps after four
    transfers into a stale partial with the same n and fragment size,
    which is exactly what equal-size file parts look like.
  * Hosts: an `EVT_LOG` "message dropped: ..." line is sent even with
    `diag_stream` off, and the status frame carries `dropped` (u16 at
    44). "Queues empty, nothing pending"
    no longer implies "delivered". Check `dropped`.
- `rto_backoff` is reset by any CLEAN exchange, not only by one that
  produces a usable timing sample. `rto_sample` was its only reset and
  it is skipped for streamed windows, so one timed-out window ratcheted
  the backoff to the 8x ceiling and left it there for the rest of the
  transfer -- ~30 s of dead air per lost ack instead of ~2.
- A new `bcast` CLEARS `g_bc_waiting`. The hold belongs to the command
  that armed it, and its branch only runs when no rung was given -- so
  the operator following the board's own advice ("held ... use -r")
  takes the explicit-rung path, the broadcast announces itself, and the
  transmit gate silently refuses to key it because the flag is still
  set. The first command's 180 s deadline then wipes the SECOND
  broadcast's payload when it expires. Same class as the caps_kick
  bug: one consumer, and a legitimate path around it.
- EVERY frame carries an ack, so `station_on_decoded` retires the
  pending fragment BEFORE its dispatch. The CAPS, BURST_ACK and
  BURST_DATA branches all return early, so an ack riding on one of them
  used to be discarded -- while the peer's transmit path had already
  cleared its own `reply_due` and believed it had answered. Under
  bidirectional traffic (chat during a file transfer) that cost one
  retransmission per frame the peer sent, and an invisible one:
  `first_try` is only cleared in the timeout path, so
  `stats.retransmissions` did not count them.
- LONG INTERACTIVE MESSAGES RIDE THE BURST ENGINE (`burst_try_engage`,
  `btx.prio`; docs/link.md QoS). An interactive message longer than one
  stop-and-wait frame (27 B) is burst when the engine is free: measured
  on the radio stand, a 1000-byte chat line was 38 data frames + 38
  acks, 138.5 s, stop-and-wait, against one streamed window + one bitmap,
  9.1 s, as bulk. Invariants:
  * Every burst path reads, releases, gives up and COUNTS the burst's
    message through `btx_msg()` (cur_prio when `btx.prio`, else
    cur_bulk); the final bitmap counts `msgs_acked[its qos]` -- take the
    message BEFORE `burst_disengage`, which clears `prio`.
  * While `btx.prio` the burst OWNS cur_prio: `take_fragment` returns
    nothing (queued control/interactive and bulk wait), and
    `prio_ahead()` -- not "cur_prio active" -- decides what may go past
    an engaged burst; with the old test the unanswered-window probe
    could never fire for an interactive burst.
  * Engage only with no fragment pending and nothing queued in the
    control class. A legacy-started message (interactive, or a bulk
    one part-sent while an interactive burst engages) is taken over
    behind `seq_jump`: a burst reassembles in the peer's `assembly[0]`,
    whose legacy bulk partial its first block discards, and the jump
    makes the peer drop the stale interactive partial too.
  * A bulk burst on the air is NOT interrupted (its next window follows
    each bitmap -- pre-existing): a chat waits for that message and then
    goes ahead of the next bulk one. `station_abort_bulk` leaves an
    interactive burst alone.
  * `test_link` "interactive burst" (after the pin): with the branch
    disabled, three checks fail (250 B: 10 data + 10 acks instead of
    2 + 1; the takeover; the give-up counted as interactive); the
    unaddressed-suites hash is the same with it on or off.
  * Cost +112 B of the radio image: 131296 B (text 130864 + data 432),
    224 B into sector 1 (see CALLSIGN BEACON for the history).
- An engaged burst OWNS `cur_bulk`, and `poll_tx` will not fall through
  to the legacy path for it. Once `window_left` hits 0 (the
  ack-requesting fragment is out) any decoded frame clears
  `await_until`, and the legacy path then re-sent the same message from
  the start -- into the same `assembly[0]` the burst was filling, and if
  it completed the message nothing cleared `btx.active`, so the station
  reported traffic forever and never bursted or probed again. Control
  and interactive traffic and an owed ack still go out; the bulk
  message waits for its bitmap or its timeout probe -- and, because the
  decoded frame that cleared `await_until` also killed that timeout,
  for the UNANSWERED-WINDOW PROBE: `btx.active && window_left == 0 &&
  await_until < 0` (no priority traffic waiting) means a peer frame that
  was not the bitmap answered the window, and a peer that heard the ack
  request sends the bitmap first (`brx.ack_due` is its first duty), so
  the station probes at once (diag BURST_PROBE b=1, a try, not charged
  to the ladder). Without it the sender waited for ever: on the radio
  stand (2026-11-29) a lost B->A window plus one frame from A held three
  file parts 40 min, never resent, never dropped -- the deadlock was
  ASSERTED by the old `test_burst_owns_its_message` ("n == 0"). Pinned
  by `test_burst_unanswered_window` (recovery, and the one-way case
  bounded at 1 + ST_MAX_TRIES frames).
- The inbound-silence decay (`ctl_rx_request`, `link.py rx_request`) is
  charged against `req_decay_t`, NOT recomputed from `last_rx_time` on
  every call. It used to subtract the whole silence each time it was
  asked while leaving `last_rx_time` alone -- and `station_poll_tx`
  asks TWICE per frame (the request that goes on the wire, then
  `reply_rung_guess`), so three calls at one instant walked a request
  12 -> 11 -> 10 -> 9. A handful of retransmissions inside a fade
  collapsed the request to rung 0, the peer was asked for EXTREME, and
  the two values that went out disagreed: the wire carried one rung and
  the reply budget was sized for another. Both twins fixed together and
  the parity trace pins it (three asks at one instant, one answer).
  Any state a getter mutates must be idempotent -- prefer charging
  against a marker over recomputing from an event timestamp.
  * A DECODE RE-EVALUATES THE REQUEST (`ctl_on_rx_frame` /
    `on_rx_frame` call it; the silence there is zero, so the decay
    cannot fire). The decay is still charged only at build, but it now
    starts from what the latest frame supports. Evaluated only at
    build, a measurement taken between two of our frames was thrown
    away with the stale history whenever the next build came > 45 s
    later, so a one-sided exchange (A sends a message a minute, B only
    acks) walked A's request down a rung per message. Measured on the
    stand (2026-12-09): `my_req` 11 after one 64.6-s pause, B's ack read
    at +22.9 dB. A pause still costs one rung -- that is the decay --
    but never two. Pinned by the parity trace (the one-sided case: 11,
    not 10) and `test_link` "request as sent" (12, 11, 11; the old
    controller gives 12, 11, 10).
  * So `my_req` can now say what the peer has NOT been told. The peer
    transmits at `ctl.req_sent` (set in `st_rx_request`, the only path
    a request takes to the wire, ceiling applied), and that is what
    `follow_rung` listens for, for the active peer and the table's.
    Following `my_req` would switch a detector on for a request still
    unsent, for up to `RX_MODE_STALE_S` in the one-sided case -- a
    third detector, which the part cannot afford. The beacon's
    `my_req` field reports `req_sent`. +40 B of the radio image
    (131696 B); `g_st` is unchanged (the int fills padding).
- `make sanitize-ship` runs the suites at the SHIPPING geometries
  (3328 radio, 4096 demoapp) as well as the default 256. UBSan catches
  an out-of-bounds index at any size, but ASan only sees an underflow
  that LEAVES the object: at the default, `pool[-1]` lands inside the
  neighbouring controller struct. Note what actually hid the burst
  read for so long, though -- not the geometry but the absence of a
  test that released a message under an engaged burst. A sanitizer
  only sees the path a test walks.
- BURST STATE MUST NOT OUTLIVE ITS MESSAGE. `msg_data()` returned
  `st->pool[m->slot]` unguarded, and `slot` is -1 after `msg_release`:
  the burst transmit paths then memcpy'd `pool[-1]` into a packet and
  TRANSMITTED it. At the default `ST_MSG_MAX` 256 the underflow lands
  inside `link_ctl_t` (contained UB, invisible to ASan); at the
  shipping 3328/4096 it is ~3 kB outside the object. Reproduced under
  ASan from ordinary wire traffic. Three routes in, all now closed:
  clearing only `btx.active` left `window_left`/`stream_ok`/bitmaps
  behind (`burst_stream_ready()` does not test `.active`), so
  `station_abort_bulk` and the REFRAG path both go through
  `burst_disengage()`, which drops the struct as a unit and keeps only
  the transfer id; `msg_data` returns NULL for a released slot and both
  readers check it. `station_abort_bulk` also clears `pending`, which
  pointed at the message it frees. The engaged window is now recorded
  in `stats.last_burst_win` -- a test asserting on `btx.win` after a
  transfer was reading state that only survived because it leaked.
- `poll_tx`'s early-out gate and the paths behind it must AGREE. A flag
  that gets past `if (!owes_ack && !station_has_traffic && !caps_kick
  && !caps_reply_due) return 0;` but that no later block acts on leaves
  the function falling through to the message path, where an empty
  fragment queue produces a NO-DATA frame -- and the station then keys
  that frame every air time, forever. Measured on the stand with
  nothing attached: 117 frames in 108 s, the peer decoding every one
  and correctly answering none (a no-data frame is never replied to).
  The instance was `caps_kick`: `caps_probe_wanted()` returns 0 on its
  FIRST line for a peer already known, so a kick set by the broadcast
  hold-and-probe while that peer was a stranger became permanent. The
  kick is now cleared when the CAPS block declines it, and the message
  path refuses to transmit at all when nothing is owed --
  `test_caps_kick_orphan` pins both. Add the same clear for any future
  flag added to that gate.
- KISS (`host/kiss_bridge.py`) is a HOST program and stays one: the
  board's own protocol already carries rung, SNR, capabilities,
  temperature and broadcast pacing, none of which a KISS TNC can
  express, so putting KISS in the firmware would duplicate the
  transport and hide the adaptation. Its air-time table is GENERATED
  from `ofdm_phy.station.estimate_air_time` and asserted never
  optimistic by `host/test_kiss.py` -- do not import the model in the
  bridge: it must start wherever pyusb is, and the first version pulled
  in NumPy and SciPy and would not start at all. `pyusb` is in
  requirements.txt precisely so ONE venv serves the model and the host
  tools. Frames are admitted by AIR TIME, not length
  (256 B is 2.6 s at rung 12 and 278.6 s at rung 0), and connected-mode
  AX.25 over the station's ARQ is deliberately unsupported.
- The link-control word's 4-bit SNR field: **code 0 means "no
  measurement", not -24 dB** (`LC_SNR_NONE`, both twins). Real reports
  clamp into codes 1..15 = -22..+6 dB, so a genuine bad-channel report
  stays distinguishable from an absent one; `ctl_tx_rung` applies the
  peer-report CAP only when the peer actually reported. Why it matters:
  `lc.snr_db` is `ctl_filtered_snr()` at BUILD time, which returns the
  -99 sentinel once every sample has aged past SNR_MAX_AGE_S (60 s) --
  and the old pack clamped that into the wire's low rail, where the
  peer read it as a real -24 dB and capped ITS transmit rung to 0.
  Measured on the stand: 3 of 4 replies to a 75-s-spaced chat went out
  as 19-second EXTREME acks on a +20 dB wire. A peer that has really
  gone away is still caught by the request's staleness decay (1 rung
  per 90 s), which is the mechanism that was doing the real work all
  along.
- The DIE TEMPERATURE (`src/temp.h`, in the status frame) is read on
  **ADC3**, not the audio converter: on this part VSENSE is bonded to
  ADC3_INP18 (VBAT/4 on INP17, VREFINT on INP19) and ADC1/2 cannot
  reach it. ADC3 is in D3 behind its own AHB4 gate, so it costs the
  12 kHz capture nothing, but the kernel-clock select (D3CCIPR ADCSEL)
  is COMMON to all three converters and `adc_init()` owns it -- call
  `temp_init()` after it. The conversion runs once a second from the
  MAIN LOOP (~200 us for the sensor + VREFINT pair at 810.5 cycles
  each); the ISR's budget is 83 us. The calibration words were read
  off these boards over JTAG rather than assumed -- TS_CAL1 12420 (30
  C) at 0x1FF1E820, TS_CAL2 16374 (110 C) at 0x1FF1E840, VREFINT_CAL
  24275 at 0x1FF1E860, i.e. 49.4 LSB/C at 16 bits -- and `temp_init`
  refuses a pair that is not ordered and plausible, because a wrong
  address otherwise yields a confident wrong number. The raw count is
  referred back to the calibration's 3.3 V through VREFINT, not
  assumed. Measured idle on the stand: 44.4 C and 46.4 C, +0.3-0.4 C
  under a transfer, i.e. sensor accuracy (+-2 C) dominates, so treat
  it as a die temperature and not as a load meter.
- Every buffer holding a status frame is sized from `UP_STATUS_LEN`,
  never a literal. Appending `temp_q8` left one caller at
  `UP_HDR_LEN + 40`, `up_encode` refused the frame, and the boards
  stopped pushing STATUS ALTOGETHER while INFO, commands and
  enumeration still worked -- it looks like a wedged firmware and is
  arithmetic. `test_usb.c` pins the exact fit and the one-byte-short
  refusal on BOTH sides: the encoder's buffer, and the decoders, which
  refuse a status shorter than `UP_STATUS_LEN` (69) and read a longer
  one as far as they know. `UP_TEMP_NONE` stays: the emulator has no
  sensor.
- CHANNEL DEBUG MODE (`cport/src/chanimp.c`, keys `chan_snr` /
  `chan_fade` / `chan_delay`, UP_CFG 12-14): the board impairs its OWN
  transmit samples on the way into the DAC FIFO -- AWGN at a set SNR
  re the clean signal's EWMA power, Rayleigh via one or two complex
  AR(1) taps (one-pole Doppler, updated at 100 Hz and interpolated,
  mean gain 1) on the analytic signal. Integer and SATURATING: int64
  intermediates, int16 clamp at the output, `sat` counts the clamps.
  Fading costs the Hilbert group delay plus the path delay, so tx_fill
  FLUSHES that tail after the generator runs dry (not counted in
  g_tx_pulled: tx_short judges the generator). `chanimp_start` at
  every key-up (three sites). Off by default; not station state; the
  emulator has `chan == NULL` and ignores the keys. Verified on the
  stand: A's counters count and clamp, B's loudest-heard power doubles
  at chan_snr 0, a 46 s EXTREME frame crosses CCIR "moderate" fading at
  20 dB; a QAM16 group does not, and with both boards impaired the ARQ
  ladder (driven by an SNR estimate that reads ~9 dB high on the wire)
  sits on QAM16 rungs until consecutive losses drop it. Drive the
  scripted console runs with the C console or the fixed Python one:
  `board_console.py` used to readline() a buffered stdin and ran every
  scripted command one line late.
- `CMD_DISCONNECT` (0x07, no payload) is the host's goodbye: the board
  drops its "host attached" indication at once instead of `HOST_ALIVE_MS`
  (3 s) after the last ping, and changes NOTHING else. Both consoles
  send it on quit / EOF / Ctrl-C (`app.c` catches SIGINT in USB mode so
  the normal teardown runs) and `OfdmModem.close()` sends it unless the
  last write timed out. It is counted as a command AND then overrides
  the liveness that implies -- the firmware checks disconnects after
  commands, in that order. `host_disconnects` in the beacon counts them.
- The USB protocol's sizes live in TWO languages and both must move
  together: `UP_MAX_PAYLOAD` (`cport/src/usb_proto.h`, 3336) and
  `MAX_PAYLOAD` (`host/ofdm_modem.py`). The Python copy was left at the
  protocol's original 1024 when messages grew to 3328, and the failure
  is SILENT in the direction that matters: `Parser` treats a frame
  declaring more than its cap as garbage and resyncs past it, so the
  board acked a file part it had received perfectly while the Python
  console never saw the `EVT_MESSAGE` (`encode()` refused to send one
  too). The C console shares the header and was unaffected, which is
  what made it look like a board-side problem. Same rule for
  `USB_MSG_CAP` in `demoapp/app.c` vs `ST_MSG_MAX`.
- The host must NEVER CANCEL A BULK IN TRANSFER THAT MAY HOLD DATA
  (`demoapp/usb_host.c`, modem-protocol.md §4.2). The first framing had
  no checksum, so lost bytes did not drop a frame, they CORRUPTED one:
  the parser filled the hole from the following frames. The framing
  (`bInterfaceProtocol` = INFO `proto_ver` = `UP_PROTO_VER` = 2) appends
  a CRC-16/CCITT-FALSE
  (`up_crc16`, Python `crc16` = `binascii.crc_hqx(.., 0xFFFF)`) over type,
  len and payload. Invariants:
  * A bad CRC slips ONE byte, never the declared length. The header may
    be false, and a real frame inside the span must still be found.
    `crc_errors` counts the refusals.
  * Size every frame buffer with `UP_FRAME_LEN(n)`. `UP_HDR_LEN + n` is
    two bytes short (the status-frame lesson again).
  * The hosts open only an interface whose protocol is 2 (that is also
    the guard against other 1209:0001 devices); there is no v1 path
    left on either side (removed 2026-12-09 -- the boards reported
    framing v2 since 2026-12-01).
  * Both suites pin the goodbye `A5 5A 07 00 00 0C 49` and re-enact the
    field failure: the holed part is dropped and every status frame
    arrives.
  * Cost: +64 B of the radio image (130304 of the 131072-B sector 0).
- BULK DELIVERY REPORT (status frame bytes 49-60, `UP_STATUS_LEN` 61, 69 since the chat marks;
  `station.stats.msgs_acked[3]` / `msgs_dropped[3]`,
  `station_tx_progress` / `station_rx_progress`; console "transfer
  view" in `demoapp/app.c`). `q_bulk` drops when a message STARTS
  transmitting, so the sender's console could not tell a part in flight
  from one delivered: its last word on a file was "all parts handed to
  the board". Invariants:
  * `bulk_acked` counts a message once, when the peer holds ALL of it,
    on both paths (the legacy last-fragment ack, the burst's final
    bitmap); `bulk_dropped` counts every give-up. Both WRAP at 2^16;
    hosts take differences, and a step backwards means the station
    restarted.
  * The host maps them FIFO onto what it submitted: each QoS class is
    sent in queue order, one message at a time. A new place that
    retires a bulk message without counting it (or counts one twice)
    misattributes every later part -- `test_link` "delivery" pins both
    paths and the drop.
  * The receiver's length is an upper bound (n x fragment) until a
    burst's last fragment arrives, and 0 for stop-and-wait.
  * Always present (a status shorter than `UP_STATUS_LEN` is refused);
    the console's transfer view says "no report yet" only until the
    first status frame.
  * Cost: +512 B of the radio image, 130816 of the 131072-B sector 0:
    256 B left.
  * The frame hash pin is unchanged.
  * CHAT DELIVERY MARKS (2026-12-03): the same report for the other two
    classes -- `ctl_acked`/`ctl_dropped`/`inter_acked`/`inter_dropped`
    at status bytes 61-68 (Python `"msgs"`), and
    the console's full-screen view marks every sent chat line `◷` queued
    / `↑` on the air / `✓` delivered / `✗` failed (`tui_msg(..., mark)`
    returns an id, `tui_msg_state` moves it; `app.c` `mq_*`). Queued ->
    on the air reads the interactive queue depth, gated 1 s after the
    submit because a status frame can predate the submit; a refusal is
    the board's `submit refused` log line, taken as our newest submit
    when the last submit was interactive. Plain mode prints nothing new.
    Measured over the virtual channel in a pty (pyte): `◷` -> `↑` 1.0 s
    -> `✓` 6 s; peer killed: `↑` -> `✗` at the retransmission limit,
    status `dropped 1`. Cost +144 B of the radio image (130984 B: 88 B
    left in sector 0).
  * ON THE BOARDS (flashed 2026-12-01, both report `framing v2`): the
    audio tap at 5 ms reads gave 0 resyncs and 0 CRC errors on both new
    readers. The OLD readers' losses now arrive as REFUSED frames:
    C 510 resyncs and 1 CRC error (2 frames gone, none corrupted),
    Python 45386 and 124. End to end on v2: a 30 kB B->A file through
    the C consoles arrived byte-identical (0 resyncs, 0 CRC errors on
    both consoles), and `board_bench.py --quick` passed every scenario
    but speech, which needs the webvoice server.
  * Measured: a 4-part file arrived as "corrupt compressed stream" with
    `usb resyncs 43`. Inflating the original with exactly 128 bytes (two
    64-byte packets) removed at frame offset 64 of part 4 reproduces all
    85884 received bytes byte for byte.
  * Mechanism: the old reader was one 512-byte transfer with the
    caller's 50 ms timeout. The board stalls up to 2.3 s mid-frame in a
    decode, the read timed out holding packets, and on the cancel the
    xHCI reported 0 for them.
  * The reader now keeps 16 one-packet transfers queued with no timeout;
    only the wait for events is timed. `make -C demoapp` builds
    `usb_soak SERIAL SECONDS [DECIM] [TIMEOUT_MS]`. Under the audio tap
    with 5 ms reads it measured 6708 resyncs and 29 frames lost with the
    old reader (`OFDM_USB_SYNC_READ=1` brings it back for the A/B), and
    0 with the new one.
  * The loss is rare per stall at the console's 50 ms. A 30 kB B->A
    file (10 parts, rung 12) arrived byte-identical with 0 resyncs on
    BOTH readers (2026-12-01). So a clean transfer does not clear a
    reader; `usb_soak` at 5 ms does.
  * The PYTHON transport (`host/ofdm_modem.py`) had it worse: pyusb
    discards a timed-out read's data outright, and its callers read
    4096 B at 0.05-0.2 s. A thread now reads one packet per transfer at
    `READER_TIMEOUT_MS` 3000 (no healthy board is silent that long: status
    every 0.5 s, stalls up to 2.3 s), and `read(timeout)` waits on its
    queue. Past `RX_QUEUE_MAX` the thread stops reading -- backpressure
    into the device, never a drop. `host/usb_soak.py` at 5 ms measured
    44991 resyncs and 204/1956 frames lost with the old reader, and 0 with
    the thread. `test_modem.py` pins one-packet reads at the long timeout,
    order across timeouts, error after data, and backpressure.
- Host WRITE timeouts must exceed the device's worst blocking receive
  burst (2283 ms measured, the end-of-frame commit that sizes the
  capture FIFO): a healthy board mid-decode simply is not reading its
  OUT endpoint. Both hosts sat under it (Python 1000 ms, C 2000 ms) and
  the Python one died out of its 1 Hz heartbeat with a traceback. Both
  are 5000 ms now; only the C side retries, and only a timeout that
  moved ZERO bytes -- repeating a partial frame would desync the
  device's parser, and pyusb cannot report a partial count at all.
- `Header.PACKET_SIZE`-style sizes count CRC bits; `Header.len` is the size of
  the *data packet bits including its CRC* (e.g. 90 for a Beacon). C-port
  exception: `PKT_TYP_EXT_DATA` (typ=5, `cport/` only) reinterprets `len` as
  payload *bytes* (≤255-byte payloads, conv-FEC only) — use
  `PKT_BITS_FROM_HDR(typ, len)` whenever turning a decoded header into a bit
  count; burst-ARQ fragment size rides these frames and scales with rung.

- The firmware's third-party trees (TinyUSB, ST cmsis_device_h7, ARM
  CMSIS_5) are git SUBMODULES pinned by commit under
  `cport/third_party/`, NOT clones in `/tmp` -- an image whose
  dependency is a scratch directory cannot be rebuilt from the
  repository, and the trees it was built against are unknowable once
  `/tmp` is cleared. They stay OUT of a plain `git clone` (`make -C
  cport deps` = `git submodule update --init --depth 1` on those three
  paths): ~150 MB should not be the price of reading the Python model,
  and `shallow = true` keeps it to one commit each because GitHub
  serves an exact SHA at depth 1. Every firmware target depends on
  `check-deps`, which tests for a real HEADER in each tree, not the
  directory -- an uninitialised submodule is an empty directory that
  exists, and the resulting failure lands deep inside TinyUSB looking
  like a broken port. Verified at the switch: the three images
  (`radiofw`, `usbflash`, `usbfw`) are BYTE-IDENTICAL built from the
  submodules and from the old `/tmp` trees. The two stub-PHY bring-up
  images (`usbflash`, `usbfw`, with `make flash-usb*` and `make beacons`)
  were removed on 2026-12-01. They had not linked since the channel
  debug mode, and `radiofw` is the only firmware the stand runs.

Known intentional deviations from the article (normalized ZC detection metric,
tone-contrast Newman metric, preamble gain, Wiener estimator model) are listed
in docs/design-notes.md "Known deviations" — keep that list updated (the
root README carries a four-line summary of it).
