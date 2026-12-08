# PHY layer

## Numerology

| Parameter | Value |
|---|---|
| Sample rate | 12 kHz (audio into an SSB transceiver, AGC off) |
| FFT | 128 bins → 93.75 Hz spacing |
| Band | **system**: bins 7..29 = 656–2719 Hz, 23 subcarriers (`modes.SYSTEM_BAND_BINS`, every link mode, the C port and the boards); **article** (`FullOFDMModem()`, `Transceiver()`): 300–2400 Hz → bins 3..25 |
| Pilots | 7, Zadoff-Chu root 3, at the band's local positions 0 3 7 11 14 18 22 (system bins 7 10 14 18 21 25 29; article bins 3 6 10 14 17 21 25) |
| TX clip-and-filter low-pass | the band's top bin + 7 bins: 3375 Hz system, 3000 Hz article (`OFDMModem.tx_lpf_hz`) |
| Data carriers | 16 |
| Cyclic prefix | 32 samples (25%) |
| Symbol tiling | 4× / 16× / 64× by link mode (+6 dB per 4×, coherent) |
| CFO tolerance | ±375 Hz design, ±300 Hz spec |

## Frame structure

```mermaid
flowchart LR
    A["Newman tone comb A<br/>bins 12,16,20,24<br/>(article 8,12,16,20)<br/>2T × 128 smp"] -->
    B["Newman tone comb B<br/>bins 14,18,22,26<br/>(article 10,14,18,22)<br/>T × 128 smp"] -->
    C["CP + Zadoff-Chu × L<br/>root 17/19/21 by mode<br/>32 + L × 128 smp"] -->
    H["header<br/>6 symbols, always<br/>BPSK + conv 1/3"] -->
    D["data block<br/>N symbols<br/>mod/FEC from header"]
```

**Why the system band is not the article's.** The article's 300–2400 Hz
fits an SSB channel. Through the stand's FM radios it sits on their
sub-audio high-pass. The end-to-end path, measured with the board's test
chirp (`tools/baofeng/band_response.py`;
`results/radio_captures/2026-11-28_chirp_*`, both directions, two levels),
is flat to ±1 dB from 0.4 to 1.5 kHz and cut at ~300 Hz and ~3.15 kHz.
What decides the placement is its GROUP DELAY:

| Band (bins) | Hz | group-delay spread | worst carrier SNR (A→B / B→A) |
|---|---|---|---|
| 3..25 (article) | 281–2344 | 47 ms | 26 / 21 dB |
| 5..27 | 469–2531 | 2.9 ms | 45 / 34 dB |
| **7..29 (system)** | **656–2719** | **1.1 ms** | **44 / 36 dB** |
| 11..33 | 1031–3094 | 4.3 ms | 39 / 38 dB |

A spread past the 2.67 ms cyclic prefix is inter-symbol interference: on
the article's band, rung-11 frames failed the same message on every retry
in both directions (per-symbol errors repeating exactly with the content,
`results/radio_captures/2026-11-28_r11_NOTES.txt`). The shift is exactly
four bins so the Newman combs stay on their 4-bin grid (tone field A is
a 32-sample block), and the preamble moves with the band unchanged.

Measured after the move, on the same stand and the same runs: rung-11
messages went through on the first transmission each way (4 for 4,
against 7 for 4 with the same message failing every retry); every
carrier read 24–29 dB (6–21 dB before); webvoice speech, 40 s each way
at rung 12, lost nothing (68/68 frames each way, against 14–45 % of the
bytes before).

Header (25 bits): `ver(2) | typ(3) | mod(2) | spd(2) | len(8) | CRC-8`.
`ver=2` marks an LDPC-coded data block, `ver=3` a convolutional block
behind the **spreading interleaver** (below); `len` is the data-packet bit
count (≤255). Receivers refuse any other `ver`. Preamble tone and ZC bins carry gain (×√5.75 and ×2) so the whole
frame has uniform per-sample power — detection sensitivity depends on it.

The header CRC-8 is seeded with `0xFF ^ net_key` (`packets.Header`,
`Transceiver(net_key=)`, C `packets_set_net_key`, board config key 10).
Key 0 is the article's CRC. A link frame from another net fails at the
header, 0.27 s in at NORMAL, before its data block costs the receiver
anything and before its link-control word (which carries no identity)
reaches the station; BEACON and BCAST frames are public and a keyed
receiver still accepts them under key 0. A BEACON is also **built**
under key 0 whatever the sender's key, so it reaches stations on every
net; a BCAST carries the sender's key.

**Packet types** (`typ`): 0 BEACON, 4 DATA, and the C stack's 5
EXT_DATA, 6 BCAST and 7 BCSTAT. The **Beacon** is the article's
station-identification packet, 90 bits MSB first:

```
callsign(53) | qth(25) | mode(4) | CRC-8(8)
```

- **callsign**: 10 characters of the Base38 alphabet
  `" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/"`, left-aligned and
  space-padded, as one base-38 number (38^10 < 2^53).
- **qth**: a 6-character Maidenhead locator in mixed radix (field 18,
  field 18, square 10, square 10, subsquare 24, subsquare 24).
- **mode**: 15 (`BeaconMode.BEACON`), the only value the article
  defines; a receiver refuses any other.
- **CRC-8**: `crc8_lte` (poly 0x07, init 0xFF) over the 82 bits before
  it -- not the header's keyed seed.

Every other type is Data-shaped and ends in a CRC-16, so the receiver
chooses the data block's check by the HEADER's type (`pkt_check_crc` in
`cport/src/packets.c`; `PACKET_CLASSES` in the model), and a typ-0
header announcing any `len` but 90 is refused. The worked example is
the article's own station, `R9FEU` / `LO88CA` (`experiments/
verify_article.py`; `BCN_BITS_WANT` in the C goldens). On the boards
and in the demo it is the callsign beacon
([link.md](link.md#identifying-the-station-the-callsign-beacon)).

With station addressing on, the same seed also carries the DESTINATION
of the addressed types (DATA, EXT_DATA, BCSTAT): `0xFF ^ net_key ^
h(dst)`, `h(d) = (d * 0x9D) & 0xFF`, id 0 hashing to 0. The CRC is
linear in its seed, so a frame for another station always fails here
-- the receive side of addressing costs no air bits
([link.md](link.md#addressing-several-stations-on-one-channel)). In the
Python model the destination is `build_frame(..., addr=)` /
`build_stream(..., addr=)` (float and fixed) and the receiving station's
own id is `Transceiver(addr=)` / `FixedReceiver(addr=)`; `FixedPHY`
takes both per call.

## Streaming bursts

`Transceiver.build_stream` / `demod_stream` pay the fixed cost once for a
whole burst instead of once per packet:

```mermaid
flowchart LR
    P["preamble<br/>tones + ZC"] --> H["header"] --> B0["blk 0"] -->
    Z["ZC resync<br/>every 4 blocks"] --> B1["blk 1"] --> B2["…"]
```

Every block shares the packet type, size, modulation and code rate — that is
what lets one header describe all of them. Measured fixed cost per frame:

| | tones | ZC | header | fixed total |
|---|---|---|---|---|
| NORMAL | 0.320 s | 0.045 s | 0.272 s | 0.637 s |
| ROBUST | 1.280 s | 0.173 s | 1.040 s | 2.49 s |
| EXTREME | 5.120 s | 0.685 s | 4.112 s | 9.92 s |

For 20 × 27-byte NORMAL packets that is **1.73× the throughput for 0.08 dB**
of sensitivity (`experiments/stream_mode.py`, 6000 blocks per SNR point).
The cost is carrying one preamble-derived CFO estimate across the burst
instead of re-estimating per frame; it grows with burst length, measuring
≈0.35 dB for a 5-block EXTREME burst (on 200 blocks/point, so a wider error
bar), where 1.21× is a poor trade for dB that expensive.

Three things worth knowing:

- **The ZC resync is not what holds the stream together.** An open-loop
  24 s stream (`--resync 0`) decodes at the same PER: the per-symbol
  frequency search and the pilot channel estimate do all the tracking. The
  ZC is there for sample-clock offset (a 32-sample CP slips in ~133 s at
  20 ppm — irrelevant for a 13 s NORMAL burst, mandatory for EXTREME) and so
  a receiver that missed the opening preamble can re-enter mid-burst.
- **Resync uses `max_cfo=0`**, like the composite detector and for the same
  reason: a stream already knows its CFO, and widening the ZC scan
  re-introduces the time-frequency ambiguity (~1 dB). A lock outside the
  plausibility window is discarded so a spurious correlation cannot walk the
  stream off its grid.
- **Failures do not cascade.** Block offsets are deterministic, so a block
  that fails CRC costs exactly that block; its raw LLRs are kept in
  `BlockStats.llrs` for chase combining on the retransmission.

The block *count* is not in the waveform — the link layer signals it, or
`demod_stream(n_blocks=None)` decodes until the samples run out. Rate is
frozen for the burst (no per-block header), which is the real price on a
fading channel and the reason to keep bursts bounded.

All three layers carry it: float (`Transceiver.build_stream` /
`demod_stream`), fixed (`FixedTransmitter.build_stream` /
`FixedReceiver.receive_stream`) and C (`tx_build_burst` /
`rxd_receive_burst`, bit-exact against the fixed model via the `TX_BURST_*`
golden vectors). Conv FEC only. One invariant that bites: the clip
threshold is a **whole-waveform** RMS, so a burst is not the concatenation
of separately built frames — a 1-block burst with no resync is bit-identical
to a frame, which both suites assert.

## Broadcast (non-ARQ)

`ofdm_phy/broadcast.py`. Speech and telemetry cannot wait for a
retransmission, so broadcast is streaming with the acknowledgment
machinery subtracted — no ack request, no window, no selective repeat,
no reply timer — plus the one thing a burst does not need: a way for a
listener who was not there at the start to join.

```
[preamble][header][f0 SYNC][f1][f2][f3]   <- one group
[preamble][header][f0 SYNC][f1][f2][f3]   <- the next
```

Every group re-sends the preamble and a SYNC frame carrying the payload
descriptor, so a receiver acquires at the next group boundary instead of
waiting for the broadcast to end. Framing is **two bytes**:

| field | bits | why |
|---|---|---|
| SYNC | 1 | opens a group; descriptor follows |
| EOS | 1 | last frame of the broadcast |
| seq | 6 | loss statistics only — never retransmission |
| length | 8 | valid payload bytes in *this* frame |

Deliberately not RTP, whose 12-byte header would be 91 ms of air time at
the top rung. No timestamp (delay here is deterministic, so a frame's
position in the stream *is* its timestamp), no SSRC, no per-packet
payload type. The per-frame length costs ~4% and buys a property that
matters when nothing is repeated: every frame is self-delimiting, so
losing the EOS frame does not mis-size the payload.

Measured (`experiments/broadcast_demo.py`, 200 B, group 4):

| | 100% delivered | 90%+ | falls apart |
|---|---|---|---|
| speech, rung 12 (QAM16 3/4) | +9.5 dB | +5 dB | +2 dB |
| telemetry, rung 7 (QPSK 1/2) | +1.5 dB | −3 dB | −6 dB |

A receiver tuning in half-way through the first group of seven recovers
**90% of the remainder** — it cannot get back what it never heard.

Two things worth knowing before touching this:

- **The detector needs a slice bounded on BOTH sides**, holding exactly
  one preamble. `detect_preamble` takes a global argmax, so given
  several groups it locks the strongest, not the first, and every group
  before it is silently lost — 300 samples of lead-in was enough to skip
  one. Starting the slice on a preamble is not sufficient; searching
  forward for the next preamble to find the far edge does not work
  either, because from inside a group the detector false-locks on data.
  The bound is geometry: `preamble + header + blocks`. The first decode
  necessarily runs unbounded, so the receiver learns the extent from it
  and then **restarts the walk** with the bound in place.
- **LLR recalibration is on by default** and matters more here than in
  ARQ, because an unrecoverable frame is simply gone: telemetry at
  −4.5 dB went from 30.6% to 69.8% of payload recovered. Gated to
  MU≤2, so 16-QAM speech is untouched.

Broadcast runs on all three chains (`chain="float"` / `"fixed"`, and
`cport/src/broadcast.c`). Building it exposed a defect in the integer
detector worth ~8% of *all* acquisitions — a lag-N residual that wraps
at exactly one coarse bin — which ARQ had been hiding by
retransmitting; see the technical report §10.7. After the fix the
integer chain matches float on delivery and is ahead at the lowest
SNRs.

### On the boards

The firmware is a fourth path, and it had to be: `bc_receive` scans a
whole recording and a board never holds one. `cport/usb/usb_radio_main.c`
builds **one group per keying** and walks the received group with
`bc_advance()` over the *streaming* receiver — the same
`rxs_continue_burst()` stepping burst ARQ uses, with the acknowledgment
machinery absent rather than subtracted. The host drives it over the
[USB modem protocol](usb-protocol.md): `UP_CMD_BCAST` out — chunk-fed
(bits 7/6 of the payload-type byte), so a file of any size streams
through the board's 8 kB source buffer, paced against `bc_free` in the
status stream; `UP_EVT_BCAST` back, streaming the payload *as it
decodes* — one start marker per stream, then data chunks, then an EOS
frame with `frames_ok`, `frames_lost` (head loss included) and the mean
SNR. In the console that is `bcast [-r <rung>] <text>` and
`bcastfile [-r <rung>] <path>`.

Three things the firmware has to get right that no host model faced:

- **BCAST frames are Data-shaped but carry no link-control word**, so
  the broadcast walk runs *before* the station's reassembler — one
  reaching it would be read as an ARQ fragment.
- **A walk in progress holds the transmitter and pins its mode active**
  (a muted receiver instance stops detecting, and the walk is not
  running the detector anyway), which means it needs a deadline. Without
  one, a peer that stops mid-group leaves the board mute for good: the
  walk only advances on events, and a peer that stopped sends none.
- **One group is one keying**, so its air time is bound like everything
  else the station emits. The group halves — `log2(group)` is what goes
  on the wire in the SYNC descriptor — until it fits 30 s: four 26-byte
  frames are 9.2 s at rung 4, and at EXTREME a single frame is already
  42 s.

The rung decides whether the peer is listening at all: active modes
follow the negotiated rung and decay to EXTREME-only after a couple of
minutes of silence. The default is therefore `ctl_tx_rung()` — the rung
this station would send the peer a frame at, which *is* the peer's own
request and so the one rung it is certainly receiving on — and the
board logs which rung that was, because "nothing arrived" looks the
same from the host whatever the cause. An explicit `-r` is honoured as
given: EXTREME is the only mode an idle station is guaranteed to still
be listening on, so a beacon meant for strangers belongs there. Measured on the two-board stand, a `-r 0`
broadcast to a board that had never exchanged a frame with the sender
(listening EXTREME only) arrived byte-exact at +16.2 dB — 2 groups of
one 42-s frame each. At rung 4 (122-byte payload, four-frame groups):
**24 of 24 groups** across a 12-broadcast run, 38 of 39 across every
run of the campaign. The one loss went **whole** — a missed acquisition
takes the frames behind it with it, which is the shape of every non-ARQ
loss and the reason the EOS event reports what arrived. The host twin
of the same build-and-walk path is `make bcrepro` (part of
`make robust`).

## Interleaver: transpose (ver 1) and spreading (ver 3)

The article's interleaver writes the padded coded block into a grid of
16 columns (one per data carrier) and R rows, R = symbols × bits per
carrier, and reads it out by column. That spreads consecutive coded bits
across carriers, but a **dead subcarrier** lands on a pattern that
depends on R mod 64 (16-QAM; R mod 16 for BPSK):

| R mod 64 | two dead carriers, after deinterleaving |
|---|---|
| 0 | a contiguous 128-coded-bit hole every 1024 bits |
| 32 | a 128-bit window, every second bit lost |
| other | isolated losses, at most 25 % in any 64-bit window |

So decode success depended on frame LENGTH, all-or-nothing and
independent of SNR. Measured on the two-Baofeng stand, where each radio's
sub-audio high-pass kills 281–469 Hz:
- QAM16 R1/2 failed at 57 and 120 B, R2/3 at 77, 120 and 203 B, R3/4 at
  40 B.
- On a clean channel with just carriers 4–5 erased, the same table appears.
- Over the real radios (HackRF → board), 57 B gave R1/2 0/5 and R2/3 5/5;
  77 B the reverse.

Any notch does this, including the receiver's own CW-carrier excision.

**Spreading interleaver** (`interleaver.py` `spread_interleave`, C
`bits.c` `spread_interleave_u8`): coded bit i goes to position
(617 · i) mod n.
- A dead carrier's positions form a lattice, and so do their preimages:
  its losses arrive evenly spaced for every block size.
- Over 1–3 adjacent dead carriers, 1–280 symbols and BPSK/QPSK/16-QAM, the
  worst 64-bit window equals the average loss, and no lost run exceeds
  1 bit.
- 617 is prime, so the map is a permutation for every block shorter than
  617 symbols. 617 ≡ 41 (mod 64), which keeps consecutive coded bits at
  least 4 carriers apart at every modulation.
- In C it is one add and compare per bit, with no tables.

| measured | transpose | spreading |
|---|---|---|
| FEC level, 2–3 dead carriers anywhere, 31 lengths × 3 rates | 12–19 % of cases fail | none |
| FEC level, per-carrier Rayleigh fading (PER at a fixed SNR, n = 600) | 19–34 % | 8–21 % |
| FEC level, one unmarked garbage symbol (n = 800) | 22–70 % | 19–68 % |
| C streaming RX, cheby1-10 @315 Hz high-pass, 25 dB: R1/2, R2/3 at 40–255 B | 5 of 12 lengths fail | all decode |
| same, R3/4 | 40, 203, 255 B fail | 203 B 3/5, 255 B 0/5 |
| article channel (float, paired), QPSK R1/2 at −4 dB, 4000 + 2000 trials | 5.10 % / 4.35 % | 5.75 % / 5.95 % |
| article channel, the other 6 points (n = 400) | — | equal or better |

The rest of R3/4 is a capacity limit, not structure: the high-pass also
damages carriers 7–8, and R3/4 has the least redundancy.

The QPSK point costs at most ~0.1 dB on the synthetic channel. A fresh
4000-trial replication was not significant (McNemar p 0.16); pooled with
the first run, p ≈ 0.01. 491 has less of that cost but gives back much of
the dead-carrier and fading gain. Reproduce with
`experiments/interleaver_ab.py`.

Who uses which:
- the float and fixed models build ver 3 with `fec="cc2"`, C with
  `TX_FEC_CC2`;
- the C stations (boards and demo app) build EVERY link, record,
  broadcast and stats frame as ver 3; only the callsign beacon, the
  article's own packet, stays ver 1 (until 2026-12-09 ver 3 was
  negotiated per link through a record bit, `CAP_IL2`, now retired);
- every C receiver decodes ver 1-3;
- the article reproduction and its checks still see only the transpose.

## Transmit chain

```mermaid
flowchart TD
    P["packet bits + CRC"] --> F{"FEC"}
    F -->|"conv K=7, R 1/3<br/>punctured 1/2 · 2/3 · 3/4"| I
    F -->|"LDPC IRA 768/256<br/>shortened (ver=2)"| I
    I["pad to whole symbols →<br/>interleave: 16-column transpose (ver 1)<br/>or spreading, 617·i mod n (ver 3)"] --> S["scramble<br/>15-bit LFSR, seed 0x5A"]
    S --> M["map: BPSK / QPSK /<br/>16-QAM Gray"]
    M --> O["OFDM symbol:<br/>data + ZC pilots +<br/>Hermitian mirror → IFFT"]
    O --> T["tile × sym_tile → add CP"]
    T --> W["prepend preamble"]
    W --> CF["clip and filter<br/>RMS+6 dB, LPF 3 kHz"]
    CF --> OUT["12 kHz audio"]
```

## Receive chain

```mermaid
flowchart TD
    IN["audio"] --> EX["stationary-carrier excision:<br/>bins in excess (>4× block mean)<br/>in ≥85% of blocks → 30 Hz notch"]
    EX --> HB["Hilbert → analytic signal"]
    HB --> NM["tone detection:<br/>block spectrogram, in-mask vs<br/>out-of-mask power contrast,<br/>CFO shift grid ±4 bins"]
    NM --> RC["residual CFO:<br/>full-block FFT peak +<br/>lag-N phase (unambiguous)"]
    RC --> ZC["ZC matched filter, m=0 locked:<br/>normalized correlation argmax<br/>→ sample-exact timing"]
    ZC --> FS["freq_shift by total CFO"]
    FS --> SY["per-symbol demod"]
    subgraph SY["per symbol"]
        direction TB
        T1["remove CP, accumulate tiles<br/>(polyfit tracker ≤4×,<br/>freq-search tracker above)"] -->
        T2["FFT → pilots → ZF estimate<br/>→ Wiener refine → MMSE eq"] -->
        T3["LLRs = f(Re/Im, EsN0/carrier)<br/>clip ±20"]
    end
    SY --> IW["interference weighting:<br/>per-carrier × per-symbol<br/>min(1, (median/residual)²)"]
    IW --> CAL["optional: header-fitted α ×<br/>reliability map (llr_recal)"]
    CAL --> DEC["descramble → deinterleave →<br/>Viterbi / LDPC min-sum"]
    DEC --> CRC{"CRC ok?"}
    CRC -->|yes| PKT["packet"]
    CRC -->|no + stored LLRs| HQ["chase combine<br/>with prev attempt"] --> DEC
    CRC -->|no| ERR["DemodError<br/>(carries LLRs for HARQ)"]
```

### Synchronization details worth knowing

- **Tone metric** is a contrast ratio (mean in-mask bin power / mean
  out-of-mask), floor-regularized by 1% of the median block power — an
  absolute energy fraction is SNR-dependent and noise-free signals divide by
  zero.
- **ZC stage is locked to the zero-CFO hypothesis.** Scanning m=±1 lets the
  ZC time-frequency ambiguity (a frequency-shifted replica correlates at a
  shifted time) win at low SNR: ±1 bin CFO error + ~30-sample timing error,
  ≈1 dB of sensitivity. Low-SNR modes use a group-coherent kernel with a
  small ±15 Hz fractional grid instead.
- **The `STFOFDMModem` variant** places tones every 8 bins (period-16 comb),
  replacing the FFT-peak residual estimator with 802.11-style
  delay-and-correlate (lag-16 → lag-128), equal performance over ±300 Hz.
- **Coloured-noise mode** (C streaming receiver only, `rx_stream.c`
  `RXS_WHITEN`; the boards' detector). The tone contrast is right for
  white noise and wrong for coloured noise. An FM radio with its squelch
  open delivers hiss about 30 dB stronger at 300–1000 Hz than at
  3–5 kHz, so the frequency search finds "contrast" with no tone
  present: on the radio stand's own hiss about one NORMAL tone commit a
  second.
  - **When it engages.** Each receiver learns a log-domain noise shape
    from noise-only search blocks and measures its tilt (median of the
    lowest third of the comb's reach minus median of the highest). Above
    1 octave the mode engages; below 0.6 it releases. FM hiss reads about
    4.4 octaves.
  - **What it changes.** The bins are whitened by the learned shape, and
    the reference band shrinks to the bins the comb can reach (230–2580 Hz
    at NORMAL), scaled to keep the white-noise baseline.
  - **On white input** it never engages and is the shipped detector, bit
    for bit. It is conditional because each change alone costs sensitivity
    in white noise: about 1 dB at the EXTREME knee.
  - **Results.** In noise coloured to the stand's hiss, the shipped
    receiver decoded 0 of 200 frames at any SNR tried. The new one
    decodes 196/200 at NORMAL −4 dB and 191/200 at EXTREME −9 dB.
  - **Regression:** `test_stream` "coloured noise". Full measurements are
    in the `RXS_WHITEN` comment.
- **Receive gate** (C streaming receiver, `rxs_set_gate`/`rxs_carrier`;
  on in the radio firmware, `config rx_gate`, off in the library). An
  idle receiver starts nothing: a tone peak may begin a frame only if
  carrier sense saw a carrier when its tone field began and still does.
  The detector keeps running while idle (noise learning, notches and
  history stay current), and a frame loses nothing, because its commit
  comes at the end of the tone field, long after the carrier rose.
  - **Why.** On an open-squelch radio the receivers still committed on
    hiss every ~3 s with the coloured-noise mode, each one a stretch of
    deafness, and at EXTREME a data block of tens of seconds.
  - **Time-aligned flag.** The receiver can run seconds behind the air,
    so the firmware's converter tick stamps a carrier bit per 256
    captured samples and the receive loop pushes each chunk with its
    bit.
  - **Fail-safe.** A preamble 512x over the threshold starts a frame
    without the flag. On the stand's recordings, commits on noise scored
    at most 105x and every decoded frame 944x or more, so carrier sense
    misjudging an input cannot make the board deaf.
  - **Result** (`interf_rx -g` over six stand recordings): the same
    frames decode with the gate on as off; every EXTREME false start on
    idle input is refused.
  - **Regression:** `test_stream` "receive gate".

### Interference handling

Measured in `experiments/interference.py`
([design-notes.md](design-notes.md#co-channel-interference-measured));
three mechanisms, each in the float model, the fixed model and the C port (the integer twins bit-exact with each other):

- **Stationary-carrier excision** (`FullOFDMModem.excise`, fixed
  `_find_tones`/`dsp.Notch`, C `rx_find_tones`/`notch_bank_t`, streaming
  `carrier_track` + one global bank in front of the shared ring). Per
  block every in-band bin above 1.5× the block's MEAN power is on (the
  mean, not the median, because a carrier alone on a quiet channel has
  a median of zero). A bin on in ≥85 % of the blocks (the whole
  recording frame-at-once; the last EXTREME tone field streaming) with
  an averaged bin/mean ratio ≥2.5 is a carrier candidate: our own comb
  is on for one tone field, a stranger's preamble train lights each bin
  2/3 of the time, noise never repeats. Streaming, a block that IS a
  preamble's (half its band in one comb mask at some shift, and the
  mask's second strongest tone holding at least 1/8 of it -- a carrier
  fills one tone, a comb several) is left out of that history
  altogether. Two inputs crossed 85 % without it, and the finder notched
  our own comb mid preamble and lost the frame: a board whose idle
  noise is humped where the comb sits (27 of 60 EXTREME beacons on the
  stand), and a peer's frame keyed 0.58 s after its previous one, whose
  data had kept a comb bin on (over the radios; the message went
  through on the retransmission). The tone test is a count because the
  radios tilt the comb: one tone carries 0.35 of the band, so the
  earlier "no bin holds a third" test counted every preamble block. A
  candidate whose neighbour one
  subcarrier away is on half the time at ≥1/8 of its power is a
  modulated comb (our own subcarriers, a peer's EXTREME frame) and is
  left alone. Its frequency inside the bin is the phase advance of that
  bin between consecutive blocks (unambiguous over ±half a bin; the
  strongest bin of an adjacent group is the closest), and a second-order
  IIR notch 30 Hz wide (r = 0.9921, Q14) removes it from the samples
  before the Hilbert. The streaming bank
  releases a notch once its rejected power stays under 1/32 of the
  input (or under 4 LSB rms) for four 4096-sample ticks, and TRACKS the
  carrier while it is present: the rejected component (input minus
  output) is the carrier, so each notch mixes it down with an NCO at its
  own frequency, unwraps the phase of 256-sample sums (±23 Hz pull-in,
  a full bin) and applies half the measured per-sample error at every
  tick by retuning the coefficients with the filter states kept. A 3 Hz
  mis-estimate converges to 0.01 Hz in 3 s (`test_primitives`). When a
  notch is added the search also drops its pending tone region: it was
  built on the raw carrier, and at EXTREME its late stability commit
  used to hold the receiver through the frame that followed.
- **Interference weighting** (`Transceiver.block_weights`, fixed
  `WeightAcc`, C `rxd_wacc_t`). Each symbol's decision-directed residual
  per data carrier, divided by |H| (the noise-plus-interference
  amplitude in received units; for BPSK the imaginary part is pure
  noise), is summed per carrier and per symbol over the block; every
  LLR is scaled by min(1, (median/sum)²) of its carrier and of its
  symbol, floored at 1/64. Only ever down-weights: the LLR scale already
  carries the channel gain. The header goes through it too.
- **Net key** on the header CRC (above).

## Link modes

```mermaid
flowchart LR
    E["EXTREME<br/>64× tiles, ZC root 21<br/>7.8 bit/s · −17.9 dB"] ---
    R["ROBUST<br/>16× tiles, ZC root 19<br/>31–62 bit/s · −11.8 dB"] ---
    N["NORMAL<br/>4× tiles, ZC root 17<br/>118–1059 bit/s · −7.6…+4.7 dB"]
```

Long-symbol modes replace per-tile phase tracking (pure noise at −19 dB) with
a **per-symbol residual-CFO hypothesis search**: derotate the whole symbol
over a frequency grid, accumulate tiles, keep the hypothesis with maximum
in-band energy — spending the symbol's full energy (~19 dB E/N0 even at
−20 dB SNR) on the frequency decision. A slew-limited tracker (full grid on
the first symbol, ±2 steps after) suppresses per-symbol argmax noise.

EXTREME sits at 78% of Shannon capacity at −20 dB (22.3 vs 30 bit/s in
2100 Hz), so its −17.9 dB measured floor is ~3 dB from the theoretical wall.

## LLR quality and recalibration

The raw LLRs (`4·re·EsN0`, clipped ±20) are *shape*-miscalibrated: weak LLRs
are ~4× more reliable than they claim (decision-directed noise estimation +
per-carrier weighting), the clipped top overstates. A measured monotone
reliability map (each |L| bin → log-odds of its empirical error rate) fixes
it and is worth **1.5–2 dB** at the BPSK/QPSK sensitivity edge. Gated to
MU≤2 (trained on BPSK statistics); off by default, on in the link layer.
