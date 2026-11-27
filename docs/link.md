# Link layer

Two half-duplex stations form **two directed links**, each governed by its
*receiver* — only the receiver knows its own noise floor. There is no shared
"link mode" to negotiate; each side requests what it can hear.

## The rate ladder

13 operating points spanning **7.8 → 1059 bit/s** over **−17.9 → +4.7 dB**
(sensitivities measured with the recalibrated receiver; dominated rungs
removed). Requests and grants are ladder indices in the LC word.

| # | mode / mod / FEC | bit/s | sens dB | # | mode / mod / FEC | bit/s | sens dB |
|---|---|---|---|---|---|---|---|
| 0 | EXTREME BPSK ⅓ | 7.8 | −17.9 | 7 | NORMAL QPSK ½ | 353 | −5.3 |
| 1 | ROBUST BPSK ⅓ | 31 | −11.7 | 8 | NORMAL QPSK ⅔ | 471 | −3.8 |
| 2 | ROBUST BPSK ½ | 46 | −11.8 | 9 | NORMAL QPSK ¾ | 529 | −2.2 |
| 3 | ROBUST QPSK ⅓ | 62 | −11.3 | 10 | NORMAL QAM16 ½ | 706 | +0.7 |
| 4 | NORMAL BPSK ⅓ | 118 | −7.6 | 11 | NORMAL QAM16 ⅔ | 941 | +2.6 |
| 5 | NORMAL BPSK ½ | 176 | −7.3 | 12 | NORMAL QAM16 ¾ | 1059 | +4.7 |
| 6 | NORMAL QPSK ⅓ | 235 | −7.0 | | | | |

## The link-control word (20 bits, in `Data.reserved`)

```mermaid
flowchart LR
    S["seq<br/>2b"] --- A["ack<br/>2b"] --- R["req_rung<br/>4b"] --- N["snr report<br/>4b · 2 dB steps"] --- F["freq corr<br/>5b · ±120 Hz"] --- G["flags<br/>3b"]
```

Flags: bit0 = last fragment, bit1 = no-data (ack-only), bit2 = priority
stream. Every frame piggybacks the full word — data, ACKs, everything.

The SNR field's **code 0 means "no measurement to report"**, not
−24 dB; genuine reports use codes 1–15 = −22…+6 dB. The distinction is
load-bearing, because the receiver caps its transmit rung on this
number: a station that has simply been quiet for 60 s (its own SNR
filter aged out) used to report the low rail, and its peer answered a
1-byte ack with a 19-second EXTREME frame on a +20 dB link — measured
on the stand, 3 replies in 4. A real report below the field's floor
clamps to code 1, so "I hear you badly" stays distinguishable from "I
have not heard you". Old peers pack their absent measurement into the
same code 0, so a patched receiver is fixed even against an unpatched
sender.

## Adaptation: three feedback paths, three latencies

```mermaid
flowchart TD
    subgraph RXside["receiver side (per inbound link)"]
        M["per-frame SNR"] --> FLT["fade-aware filter:<br/>2nd-lowest, age ≤60 s"]
        FLT --> REQ["rung request<br/>up: sens+2.5 dB held<br/>down: margin < 1 dB<br/>silence: decay + purge history"]
    end
    subgraph TXside["transmitter side (per outbound link)"]
        PR["peer request"] --> MIN
        CAP["peer's SNR report of MY signal<br/>(applies only when the peer HAS one;<br/>absence is not a bad channel)"] --> MIN
        OFF["learned per-rung offsets<br/>loss +0.7 dB / success −0.15 dB"] --> CAP
        MIN["min(...)"] --> LOSS["loss fallback<br/>2 losses → −2 rungs<br/>4 losses → rung 0"] --> RUNG["TX rung"]
        STALE["request age > 90 s<br/>→ decay"] --> LOSS
    end
    REQ -. "in LC word" .-> PR
```

Bootstrap: both sides start at rung 0 (EXTREME) — it works whenever anything
works — and one decoded exchange is enough measurement to jump to the
SNR-indicated rung (fast start).

## ARQ and HARQ

Stop-and-wait with piggybacked ACKs (2-bit seq is sufficient). On CRC
failure the PHY exports the data-block LLRs; a retransmission is first tried
alone, then **chase-combined** (LLR sum) with the stored attempt — blind,
because the seq lives inside the undecodable payload, and safe, because the
CRC arbitrates. Worth ~3 dB on a same-rung retransmission in the
noise-limited regime.

```mermaid
sequenceDiagram
    participant A as station A
    participant B as station B
    A->>B: DATA seq=1 (fades mid-frame)
    Note over B: CRC fails → store LLRs
    B-->>A: (no ack → timeout, backoff)
    A->>B: DATA seq=1 retransmit
    Note over B: alone: fail →<br/>fresh+stored: CRC OK
    B->>A: ACK 1 (+ SNR report, rung request)
```

### Retransmission limit

A frame that expects an answer is sent at most `max_tries` times without
one (default 8, `ST_MAX_TRIES`; config key 21, 0 = unlimited). Then the
message it carries is **dropped**: the host gets an `EVT_LOG` line and
the status frame's `dropped` counter goes up. Until this existed there
was no limit at all. On the radio stand a board whose peer had gone
quiet re-keyed the same 44-second EXTREME fragment every ~70 s for two
hours, and only a reset could stop it.

- **Counted per transmission, not per timeout.** A peer that keeps
  talking but never acks clears the reply timer without a timeout. A
  one-way link would otherwise retransmit forever on that path.
- **Per fragment, per burst window.** Stop-and-wait fragments count
  their own sends. A burst counts its ack-requesting windows and probes,
  and any bitmap resets the count. CAPS probes keep their own limit
  (`CAPS_TRIES`).
- **Peer presumed gone.** After a drop, every later message gets 2 tries
  (`ST_LOST_TRIES`) until any frame of the peer's is decoded. Ten queued
  messages to a dead peer then cost 8 + 18 transmissions instead of 80.
- **Air-time hold-off.** From the second consecutive timeout on, the
  retry also waits 1×, 2×, then 3× its own last frame's air time, on top
  of the 1–6 s collision backoff. A NORMAL frame of a second or two
  barely notices. Any ack resets it.

Measured against a dead peer, three 85-byte messages at EXTREME
(27-byte fragments, ~44 s frames):

| | frames | keyed | first drop | outcome |
|---|---|---|---|---|
| before | 264 in 6 h | 53 % | never | still sending |
| `max_tries` 8 | 12 (8 + 2 + 2) | 25 % | 21 min | silent after 35 min |

This is separate from `rto_backoff`, which stretches the *listen* window.

A message dropped **mid-way** needs one more step. The peer still holds
the fragments it got, and stop-and-wait reassembly has no boundary but
the LAST flag, so the next message would be appended to the dead one.
To prevent that, a give-up skips one sequence number:

```mermaid
sequenceDiagram
    participant A as station A
    participant B as station B
    A->>B: DATA seq=1 (frag 1 of 3)
    B->>A: ACK 1
    A-xB: DATA seq=2 (frag 2) ×8, never acked
    Note over A: drop message,<br/>skip seq 3
    A->>B: DATA seq=0 (new message)
    Note over B: last seq 1 (or 2): 0 is not +1<br/>→ discard partial, then append
```

Every new data or CAPS frame from a peer otherwise carries
`last_rx_seq + 1`, because stop-and-wait never advances past an
unacknowledged frame. After the skip the receiver reads +2 (it had the
dropped fragment) or +3 (it had not). Anything but +1 makes it discard
both partial reassemblies (`rx_discards`). Three rules keep that from
misfiring:

- **No CAPS mid-message.** A CAPS frame takes a sequence number, so one
  is never sent while a multi-fragment message is in flight. A lost one
  would read as the jump. An owed CAPS reply waits for the message's last
  fragment.
- **Both streams restart.** The receiver discards both streams, so the
  sender restarts the other stream's in-flight message from byte 0.
- **Burst takeover.** A burst that takes over a message the legacy path
  started resends it from byte 0, into the same buffer the legacy bulk
  stream uses. It takes the jump too, and the receiver drops a legacy
  bulk partial when a new transfer's first block lands.

Bursts need no jump. A new transfer id already resets the receiver. An
abandoned transfer's id is *poisoned* and not reused until a bitmap
proves the peer moved on. Without that, the 2-bit id would wrap after
four transfers, and equal-size file parts could merge with a stale
partial.

Both twins implement the limit, the hold-off and the jump.
`ofdm_phy/station.py` has no bursts or CAPS, so only the legacy half
applies there. Regressions: `cport/tests/test_link.c` ("retry limit",
"hold-off", "seq jump", "takeover") and `experiments/retry_limit.py`.

### Dropping everything: the host goes away

On the radio firmware a station works for a host program
([modem-protocol.md](modem-protocol.md) §3.7). When the host leaves --
its goodbye, or 10 s without a command -- the board goes IDLE and
`station_drop_traffic()` resets the transfers: every queued and
in-flight message is dropped (counted in `dropped`), every reply owed to
the peer (acknowledgment, burst bitmap, capability record) is
abandoned, and the firmware cuts a frame already on the air. A first
version kept the board transmitting until its own traffic finished; on
the stand that keyed a quit console's leftover message into the NEXT
session, which had sent nothing.

The reset reuses the give-up machinery above, because the peer still
holds whatever it received: a partly sent legacy message takes the
sequence jump, a burst in flight has its id poisoned. What survives is
the link's identity -- sequence numbers, ladder, peer record. Restarting
the sequence numbers instead could land on the peer's last one and be
taken for a duplicate. `test_link.c` "drop traffic" checks all of it:
nothing keyed afterwards, storage returned, and the next session's
message delivered alone; removing any part of the reset fails it.

## QoS

Three classes as *policy*, not machinery: strict priority
control > interactive > bulk; per-class air-time caps size fragments
(latency budgeting — a 27-byte EXTREME frame is 43 s); control/ACK traffic
rides one rung below bulk (extra margin). The priority stream **preempts**
an in-progress bulk message at fragment boundaries (LC flag bit2 selects one
of two reassembly buffers) — no head-of-line blocking behind a long
transfer.

**Ack rung cap.** A frame that carries no user data never goes above
rung 7 (`ST_ACK_RUNG_MAX`, QPSK R1/2; Python `ACK_RUNG_MAX`). That covers
no-data acks, bitmap acks and CAPS records. The cap is a min() with the
control rung, so a ladder already below rung 7 is unchanged, and every
capped frame stays in NORMAL mode.

The control class's one-rung margin is a margin against noise. The radio
stand failed on distortion instead. The radios' sub-audio high-pass makes
the punctured rates (rungs 9, 11 and 12) fail by frame *content*, at any
payload length and any SNR. A failing ack fails on every retry, because
its content does not change: in a one-way transfer only the 2-bit
transfer id varies. Nothing on the ack sender's side adapts either,
because an ack expects no reply and so never times out.

Measured, B→A chats stalled 70–150 s every 3rd–4th message. A's 1-byte
rung-11 bitmap acks decoded at B's header and failed the data CRC 5–6
times in a row, until B's ladder collapsed to EXTREME. In simulation
(C TX → cheby1-10 @315 Hz → C streaming RX), rung 7 decodes every content
under both interleavers. Rung 8 does so only under ver 3, and CAPS records
are always ver 1. The cap costs 0.09 s per ack against rung 11–12.

Data frames are not capped: their failures time out at the sender, and its
ladder learns from that. The reply-timer budget assumes the capped rung for
a reply that is an ack. A peer without the cap answers faster, so that
budget stays conservative. Regressions: `test_link.c` "ack cap" and
`experiments/retry_limit.py`.

## Simplex channel access

```mermaid
stateDiagram-v2
    [*] --> Listening
    Listening --> Transmitting: traffic or ack owed,<br/>channel idle, backoff expired
    Transmitting --> AwaitReply: frame sent,<br/>expects reply
    Transmitting --> Listening: ack-only sent
    AwaitReply --> Listening: frame decoded
    AwaitReply --> AwaitReply: timeout but channel BUSY<br/>(peer may answer at a slower rung)
    AwaitReply --> Backoff: timeout, channel idle<br/>→ count loss
    Backoff --> Listening: random 1–6 s<br/>+ hold-off (0/1/2/3× air) elapsed
    Listening --> Listening: frame sent max_tries times<br/>→ drop its message
```

Key rules: carrier sense before keying; the listen window is sized from the
*expected reply's* air time; **a timeout on a busy channel is not a loss**;
random backoff breaks the symmetry of two stations keying together; a
station replies only to frames that carried data — no ack-of-ack loops;
nothing is retransmitted forever (see *Retransmission limit*).

**Carrier sense on the boards** (`cport/src/csense.c`, tested by
`make cstest`) has two detectors.
- **Energy.** Busy above 9× a tracked floor. This is right for a wire or
  a squelched radio, where an idle channel is quiet.
- **FM noise squelch.** An FM radio with its squelch open is *loudest*
  when nothing is on the air: its hiss is 9 dB over a received frame, so
  the energy detector is inverted. The board therefore watches the hiss
  above 3.6 kHz, where frames carry nothing, and reads busy while a
  carrier quiets it (−5 dB for 80 ms, released at −3 dB). This is the
  same principle as a radio's own noise squelch. The quieting can be
  shallow: 25 dB one morning, 8–9.5 dB that evening, when the far
  radio's own transmit noise came through. The hiss level is therefore
  learned only from windows within 3 dB of it, never from a carrier's.
- **Which one decides.** The noise squelch takes over once the input has
  been recognised as open-squelch FM: sustained hiss, 18 dB over the
  converter's floor above 3.6 kHz.
- **The receive gate uses it too.** The same detectors give a carrier
  flag for every captured sample (`cs_carrier`), which keeps an idle
  receiver from starting frames on noise (`config rx_gate`, on by
  default; [phy.md](phy.md), "Receive gate"). The gate's energy test is
  64× the floor rather than 9×, because a squelched radio's idle output
  wanders by 10 dB. On a loud input that is not recognised FM hiss, the
  flag is always up and the gate stays open.

## Capability handshake

`station.c` (`FLAG_CAPS`). Before this, what the peer could do was
discovered by failing at it: streaming was learned from a window that
came back one-eighth acked (`ST_SOFF_NOACK`, then re-probed every
`PEER_STREAM_RETRY` transfers), the fragment size was sized from *our*
limits, and `sendfile` fired a bare `LINK` frame just to wake the ladder.
The record makes it explicit, and it rides on the third impossible
flag combination — `NO_DATA|LAST|PRIO` = 7 — the same trick that gave
the burst frames their types, so an older peer reads it as a no-data
frame and simply does not answer.

```
A -> B   CAPS             A has bulk to send and knows nothing about B
B -> A   CAPS | CAP_ACK   B stores A's record and answers with its own
A -> B   (any frame)      its ack of B's seq is the third leg: B now
                          knows A holds B's record
```

Ten bytes: version, capability bits (`stream ext ldpc burst bcast bcstats il2`),
`msg_max`, `win_max`, pool slots, firmware version, max fragments. It
goes out at the control rung, and only when there is bulk to carry — a
chat message gains nothing from the peer's window size. Three things
the record decides:

- **streaming is declared, not inferred**: a peer that says no is never
  streamed to (`peer_stream_retry = -1`, which no clean exchange can
  overturn); a peer that says yes keeps the `NOACK` fallback, because a
  fade can still forge that signature;
- **the window is capped by the peer's `win_max`** at engage;
- **the message size is the peer's**: the boards report their own
  `ST_MSG_MAX` in the USB INFO reply and the peer's in STATUS, and the
  consoles split files against the smaller;
- **two operator knobs travel in the record**: `config win_max` (the
  streamed-window ceiling this station accepts and sends) and
  `config rung_ceiling` (the fastest rung it transmits at or asks
  for). Both are enforced at every rung decision and at window engage,
  against our own setting and against whatever the peer declared — and
  changing either while the peer is known pushes a refreshed record
  immediately.

An unanswered probe is *forgiven* by the rate controller — silence
from an older firmware is a fact about the peer, not the channel — and
after `CAPS_TRIES` the peer is marked legacy and today's defaults
apply, re-asked after `CAPS_RETRY_S`. A record older than
`CAPS_STALE_S` is re-asked too. The declared streaming bit comes from
the operator's `burst_stream` knob, **not** from the PHY hooks: a
streaming receiver leaves `receive_burst` NULL by design.

Why it mattered on the boards: at `ST_MSG_MAX` 256 a console part was
two fragments, so a transfer paid one acknowledgment per 260 bytes —
~50 B/s at rung 12 against a raw ~1 kbit/s, and every ack one more
exposure to the acquisition-miss rate. The boards now hold 3328-byte
messages (the station struct lives in SRAM4 — the slowest RAM on the
part, exactly right for a frame-cadence structure the ISR never
touches), and the streamed window ceiling is 16: a window-aligned part
is one acknowledgment per ~3.2 kB, measured at 114 B/s on the wire
against 87 before — 87 % of the raw channel rate.

## AFC frequency netting

The receiver measures the peer's carrier offset on every frame and requests
a correction in the LC word (±120 Hz/frame, 8 Hz steps, ±12 Hz deadband).
The peer trims its shared reference at **half gain** — both sides act on
stale measurements, and full-gain corrections would swap offsets each turn.

```mermaid
sequenceDiagram
    participant A as A (+284 Hz off)
    participant B as B
    A->>B: CQ (EXTREME) — B measures +284 Hz
    B->>A: ACK, freq_corr −120 (field max)
    Note over A: trim −60 (half gain)
    A->>B: DATA — B measures +224
    B->>A: ACK, freq_corr −120
    Note over A,B: … 3 more exchanges …
    Note over A,B: netted: residual < 12 Hz,<br/>drift tracked thereafter
```

Guard rails (the loop only sees the *differential* offset, so the common
frequency would otherwise random-walk): `afc_max_trim_hz` (±150 Hz default)
hard-clamps each station's cumulative trim — un-correctable residue is left
to the modem's ±300 Hz tolerance; `afc_anchor=True` designates a station
that never trims, pinning the absolute frequency.
