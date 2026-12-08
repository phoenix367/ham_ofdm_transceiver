# Link layer

Two half-duplex stations form **two directed links**, each governed by its
*receiver* — only the receiver knows its own noise floor. There is no shared
"link mode" to negotiate; each side requests what it can hear.

## Bringing a link up

There is no connection to open: no call, no SYN, no session id. A
direction of the link is "up" once its receiver has heard the sender and
the sender has its request back. Both stations start as strangers at
rung 0 (EXTREME), the rung that works whenever anything works. On the
boards the first contact is the
[capability exchange](#capability-handshake), and the two frames that
carry the records also bootstrap the [rate ladder](#the-rate-ladder):

```mermaid
sequenceDiagram
    participant HA as host A
    participant A as board A
    participant B as board B
    participant HB as host B
    HA->>A: CMD_INFO, then CMD_PING every second
    HB->>B: CMD_INFO, then CMD_PING every second
    Note over A,B: a host is attached, so each board is RECEIVING<br/>(with none it mutes its receivers and holds its transmitter)<br/>strangers: each listens on EXTREME only and asks for rung 0
    HA->>A: CMD_SUBMIT, bulk (a file part, or the bench's 8-byte primer)
    Note over A: bulk waiting, peer unknown → the capability probe goes first
    A->>B: CAPS with A's record · rung 0 (EXTREME) · LC: req 0, no SNR report
    Note over B: measures A → asks for the rung it supports at once,<br/>say rung 12 (fast start: one measurement is enough)<br/>holds A's record (peer_state 2), adds NORMAL to its receivers
    B->>A: CAPS + CAP_ACK with B's record · rung 0, all A asked for · LC: ack, req 12, SNR report
    Note over A: measures B → asks for rung 12 too<br/>holds B's record and knows B holds A's (peer_state 3)<br/>A→B rung = min(B's request, the cap from B's report) = 12
    A->>B: the bulk message · rung 12 · LC: ack of B's CAPS (the third leg), req 12
    Note over B: peer_state 3, and B→A will run at A's request, 12
    B->>HB: EVT_MESSAGE
    B->>A: acknowledgment · rung 7 (acks are capped at 7)
    Note over A,B: both directions run at the measured rung from here
```

Measured on the radio stand (2026-11-29, warm-up of
`results/board_bench_quick_ids12_fix.md`, both boards fresh from a
flash):

- From cold, A→B delivered in 63.9 s. Nearly all of that is the two
  EXTREME frames, about 28 s of air each by the air-time model. A sent 2
  frames and B 2, with no timeouts, and both ended at rung 12.
- B's first message back then took 1.4 s, because A's data frame had
  already carried A's request.

What changes the picture:

- **A chat message first.** There is no capability exchange for
  interactive traffic. The message itself goes at EXTREME, and B's no-data
  acknowledgment, also at EXTREME, carries B's request, so A→B climbs.
  But a no-data frame is never answered, so A's request reaches B only
  when A next sends something: B's first message to A still goes at
  EXTREME. The bulk-first exchange above brings up both directions at
  once, which is why the bench primes each direction with a small bulk
  item. The Python station (`station.py`) has no capability exchange, so
  this is always its first contact.
- **No answer to the probe** (the record or its reply lost): the probe's
  timeout counts against the ladder like any frame's, and after
  `CAPS_TRIES` (2) the defaults apply until `CAPS_RETRY_S`; see
  [Capability handshake](#capability-handshake).
- **Station ids set** ([Addressing](#addressing-several-stations-on-one-channel)):
  - The same exchange runs inside one conversation. A switches its
    active peer to B before the probe, and the destination seeds the
    header CRC, so no third station decodes it. B, if quiet, switches
    to A on the first frame.
  - A peer the table remembers resumes from its stored ladder state and
    record. Nothing is re-bootstrapped unless it has gone stale: the
    record is re-asked after 15 min, and the requests decay as below.
- **There is nothing to close.** A silent link decays instead.
  - The receiver's own request falls one rung per 45 s without a frame.
    The decay is charged when the station next builds a frame. Every
    DECODE re-evaluates the request from the fresh measurement, so the
    decay starts from what the latest frame supports: a pause costs one
    rung, and the next pause one rung again. Evaluated only at build, a
    measurement taken between two of our frames was thrown away with
    the stale history. A one-sided exchange (A sends every minute, B only
    acks) then walked A's request down a rung per message: the radio
    stand read rung 11 at +22.9 dB after one 64.6-s pause (2026-12-09).
  - The sender discounts the peer's last request one rung per 90 s.
  - What the sender picks on its own stays HEARABLE. A board listens on
    EXTREME plus the mode of the request it last SENT (`ctl.req_sent`,
    not the re-evaluated `my_req`, which may say what the peer has not
    been told; the part has the CPU for two detectors, not three). So the decay, the loss fallback,
    the report cap and the class margin are held at the lowest rung of
    the requested mode, and go to EXTREME only when the controller itself
    says rung 0. A rung-12 request is NORMAL rung 4 from 12 min of
    silence and EXTREME from 18 min. Before this rule the decay reached
    ROBUST at 13.5 min, and the radio stand lost a message to it: the
    receiver, still on NORMAL+EXTREME, logged 8 failed headers on the
    frame (`link.c` `hearable`, both twins, pinned by the parity trace).
  - A link quiet for long enough is back at EXTREME, and its next frame
    re-runs the bootstrap.
  - A host that goes away drops the transfers but keeps this link
    identity; see
    [Dropping everything](#dropping-everything-the-host-goes-away).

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
        MIN["min(...)"] --> LOSS["loss fallback<br/>2 losses → −2 rungs<br/>4 losses → rung 0"] --> HEAR["hearable: never below the floor<br/>of the requested mode, except rung 0"] --> RUNG["TX rung"]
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
- **An unanswered window is probed at once.** Any decoded peer frame
  clears the reply timer, so a window answered by something other than
  its bitmap would never time out. A peer that heard the ack request
  sends the bitmap before anything else, so such a frame means it did
  not, and the sender probes immediately (one fragment, counted as a
  try, not charged to the ladder). Without this a lost window followed
  by one ordinary frame from the peer held the message for good: three
  file parts on the radio stand, 40 minutes, never resent or dropped.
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
rides one rung below bulk (extra margin), but never below the floor of the
peer's requested mode (rung 4 stays 4: rung 3 is ROBUST, which a board
listening on NORMAL cannot hear). The priority stream **preempts**
an in-progress bulk message at fragment boundaries (LC flag bit2 selects one
of two reassembly buffers) — no head-of-line blocking behind a long
transfer.

**Long interactive messages use the burst engine** (C station,
`burst_try_engage`).
- **What qualifies:** an interactive message that needs more than one
  stop-and-wait frame (27 B). It is burst like bulk: fragments sized by
  the rung, a streamed window, one bitmap acknowledgment per window.
- **Why:** stop-and-wait costs one acknowledgment per 27 bytes, whatever
  the rung. Measured on the radio stand, a 1000-byte chat line took 38
  data frames and 38 acks, 138.5 s. The same bytes as bulk took one
  streamed window and one bitmap, 9.1 s.
- **Priority still holds:**
  - The chat engages before any queued bulk.
  - A waiting control message keeps it on the stop-and-wait path.
  - Behind a bulk burst already on the air it waits for that message,
    as all priority traffic does (the next window follows each bitmap),
    then goes ahead of the next bulk message.
- **Started on the stop-and-wait path** (below `BURST_MIN_RUNG`, at
  the EXTREME bootstrap): the burst takes it over from byte 0 behind a
  sequence jump, as it does for bulk. A bulk message part-sent on that
  path restarts too, because a burst reassembles in the peer's bulk
  buffer.
- **Counting:** delivery and give-up count under the message's own
  class (`msgs_acked[QOS_INTERACTIVE]`), so a host's chat delivery
  marks keep working. The receiver delivers it like any message (the
  host already sees every delivery tagged bulk).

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
under both interleavers. Rung 8 does so only under ver 3, which every
station frame now uses, so 8 is a candidate the stand has not measured
yet. The cap costs 0.09 s per ack against rung 11–12.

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

**The reply timer** (C station, `station.c` `rto_*`) waits for the
expected reply's air time, computed exactly, plus an OVERHEAD it learns
RFC 6298-style: smoothed mean + 4× deviation, Karn's rule (no sample
from an exchange that involved a retransmission), doubling backoff on a
timeout, 0.5-30 s. The overhead is learned **per mode**, under the
slower of the exchange's two frames. It is mostly the two decode
latencies: about 0.5 s for a NORMAL exchange, several seconds at EXTREME.
One shared estimate let an EXTREME session leave the NORMAL timeout at
the 30-s cap: on the radio stand a lost chat frame was retried 37 s
later, and 16 clean NORMAL exchanges afterwards still budgeted 14-19 s
for a reply that comes in about 1 s.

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
came back one-eighth acked (`ST_SOFF_NOACK`), the fragment size was
sized from *our* limits, and `sendfile` fired a bare `LINK` frame just
to wake the ladder. The record makes it explicit, and it rides on the
third impossible flag combination — `NO_DATA|LAST|PRIO` = 7 — the same
trick that gave the burst frames their types.

```
A -> B   CAPS             A has bulk to send and knows nothing about B
B -> A   CAPS | CAP_ACK   B stores A's record and answers with its own
A -> B   (any frame)      its ack of B's seq is the third leg: B now
                          knows A holds B's record
```

Eleven bytes: version, capability bits (`stream ext ldpc burst bcast bcstats`),
`msg_max`, `win_max`, pool slots, firmware version, max fragments, the
rung ceiling and the voice codecs it decodes -- plus, only while the
station has a callsign set, ten more: its callsign and locator
(below). A record shorter than eleven bytes is refused; a longer one
is read as far as the receiver knows. It goes out at the control rung,
and only when there is bulk to carry — a chat message gains nothing
from the peer's window size. What the record decides:

- **streaming is declared, not inferred**: a peer that says no is never
  streamed to; a peer that says yes keeps the per-transfer `NOACK`
  fallback, because a fade can still forge that signature (the next
  transfer streams again);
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
  immediately;
- **who the peer is**: its callsign and locator (`CAPS_ID_LEN`, the
  beacon's 78 bits of callsign and locator values in 10 bytes, under
  the frame's CRC-16). A beacon carries no station id, so on a channel
  with several stations nothing else can say which callsign sent a
  message; the record arrives with the sender's id (the source byte)
  or, unaddressed, from the one peer. Each peer's is kept with that
  peer's link, setting or clearing the callsign while the peer is
  known pushes the record, and the boards report it with every
  delivered message (`EVT_MSG_FROM`, modem-protocol.md §7.9). A record
  without it is byte-identical to before (the `test_link` frame-hash
  pin), and it costs air time only while set: +0.23 s at rung 7, +10 s
  at EXTREME, where the record is 38 s instead of 28. Since records
  only go before bulk, a stranger's first chat messages show no
  callsign; a file or `bulk 8` exchanges the records.

An unanswered probe is a timeout like any other frame's and counts
against the rate controller: every station answers a record, so the
silence is the channel's. After `CAPS_TRIES` the peer is marked
`unanswered` (status `peer_state` 1) and the defaults apply until it is
re-asked after `CAPS_RETRY_S` — the bound that ends a probe loop on a
dead link. A probe unanswered while OTHER stations held the channel
(addressing on, the reply timer's busy rule) is not counted at all,
neither as a try nor as a loss: the peer could not have answered, and
counting it marked a stranger busy with a third station `unanswered`
for five minutes, its capabilities and callsign with it (measured in
the three-station harness). Until 2026-12-09 the probe was forgiven
and the verdict was "legacy peer", for builds that predate the
handshake; there are none now. A record older than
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

## Addressing: several stations on one channel

The link layer was built for exactly two stations: the LC word carries
no identity, and the station holds one peer's ladder, sequence numbers,
capability record and burst state. A third station on the channel
would feed its acks and rung requests into that state. The net key keeps
out other *nets*, not other stations of the same one.

Station addressing (`config station_id N`, 1..254) gives every station
an id. The C station and its Python twin (`ofdm_phy/station.py`,
`LinkStation(station_id=, peer=)`, tested by
`experiments/station_addressing.py`) both implement it; the Python
station has no bursts or capability handshake, so it carries the
stop-and-wait half of the rules below. **Id 0 is
off**: every frame is byte-identical to an unaddressed station's, and
`test_link` prints a hash of every frame its unaddressed suites build to
keep it so.

### On the air: no new bits

```mermaid
flowchart LR
    H["header<br/>CRC-8 seed = 0xFF ^ net_key ^ h(dst)"] --- L["LC word<br/>20 bits, unchanged"] --- S["src<br/>1 byte"] --- P["payload"] --- C["CRC-16"]
```

- **The destination rides in the header CRC seed**, beside the net key,
  for the addressed types (DATA, EXT_DATA, BCSTAT):
  `h(d) = (d * 0x9D) & 0xFF`, a bijection with `h(0) = 0`. The CRC is
  linear in its seed and its polynomial has a constant term, so on a
  fixed header two seeds never give the same CRC. An error-free frame
  for another station therefore **always** fails at the header, 0.27 s
  in at NORMAL. It never reaches a data block, a burst walk, the ladder
  or rung following. `test_tx` checks all 256 ids for each type. The
  same number of CRC tries is made per header as before.
- **The source is a 1-byte prefix** of every station link frame's
  payload. It goes in the place of a no-data frame's dummy byte, so an
  ack costs nothing. Chat fragments shrink from 27 to 26 bytes, and
  burst blocks lose 1 of up to 203.
- An addressed station and an unaddressed one ignore each other's link
  frames. Beacons and broadcasts stay public.
- Known alias: (key K, id d) is (key K ^ h(d), id 0) on the air.

### One conversation at a time, with remembered peers

The station talks to one **active** peer, whose link state is in the
same fields as before. Every other peer it knows keeps its link memory
in a table of 8 (`st_link_t`). That memory is the ladder, sequence
numbers, capability record and its bookkeeping, the burst ids (and the
inbound burst's `done`, which prevents a duplicate delivery), the reply
timer's estimates, and `peer_lost`/`streak`. So going back to a peer
resumes at its rung instead of re-bootstrapping at EXTREME.

Concurrent sessions would need a reassembly buffer per peer (8 kB each);
the board's station RAM (SRAM4) has 2.5 kB left as it is.

The station switches only when **quiet**: nothing pending, no message
in flight, no burst engaged, no unfinished inbound burst, no owed
ack/bitmap/capability leg or kick, no reply awaited, empty reassembly
buffers. `test_link` checks that each term alone blocks a switch.

- **Transmit**: queues are FIFO per QoS class. The head of a queue goes
  only to the active peer. When nothing is owed to or queued for the
  active peer, the station switches to the destination of the
  highest-QoS queue head (or to a peer whose capability probe was
  kicked).
- **Receive**: a frame from the active peer proceeds. A frame from
  another station proceeds only if the station is quiet, after a
  switch; otherwise it is dropped before it touches anything
  (`rx_busy_drops`), and its sender's ARQ tries again.

The rules that keep this safe:

- **Stale partial** (`ST_PARTIAL_STALE_S`, 300 s, above the worst
  EXTREME retry gap). The active peer may go silent with a message half
  received. That partial is expired only when *another* station wants
  the channel, never otherwise.
  - A burst partial is dropped. The sender can never complete it, so it
    gives up: the message is lost, never corrupted.
  - A stop-and-wait partial **poisons** that peer. Its next fragment
    carries last + 1 and would otherwise be delivered headless. Its +1
    frames go unanswered until it gives up and its sequence jumps, or
    until a CAPS frame.
- **Forget** (`ST_PEER_FORGET_S`, 1800 s). A peer not heard from that
  long may have forgotten us. Its `last_rx_seq` is reset on its next
  frame, so a restarted sequence is never taken for a duplicate.
  - Table entries are evicted only after that long with neither a frame
    heard nor one sent, so the other side has forgotten too.
  - A full table of fresher peers refuses a new one.
- **Retry limit**: with addressing on, `max_tries 0` (unlimited) is
  treated as 8, because one dead peer would otherwise hold the station,
  and so every other peer, forever.
- **Busy channel is not a loss**: a reply timeout during which the
  channel was busy for longer than the reply's air time + 2 s is not
  charged to the ladder (`ST_BUSY_FORGIVE_S`). Without this, other
  stations' traffic walks the ladder to EXTREME, and EXTREME retries
  then hold the channel for everyone.
- **AFC**: only the anchor asks for frequency corrections. Two
  non-anchors netting against each other would walk off together.

### Broadcast and the board

- A broadcast stays public. Its reserved field (unused before) carries
  the sender's id and the one station named to answer the block
  statistics: the default destination, if it declared `CAP_BC_STATS`.
  Without the naming, several receivers answer into one window and
  collide.
- The stats reply is addressed to the broadcaster, which accepts it only
  from the station it named.
- A broadcast with no explicit rung negotiates with the default
  destination. If none is set, it goes at EXTREME.
- The firmware also listens on the modes of other recently heard peers,
  as long as no more than two detectors run outside a walk (three cost
  the part its real-time margin).

### Limits

- A station busy in a file transfer cannot be reached until it finishes.
  A caller's message may hit its retry limit meanwhile, and "dropped"
  then includes some messages that arrived but whose ack was lost.
- Other stations' frames in the same net still cost the header attempts
  a stranger's do.
- No hidden-terminal handling: the stations must hear each other.
- In a mixed net, unaddressed receivers still answer every
  end-of-block marker.

Host side: `CMD_SUBMIT_TO`, `CMD_PEERS` / `EVT_PEERS` and `EVT_MSG_FROM`
(`docs/modem-protocol.md` §6.8–6.9, §7.9–7.10). In the consoles, `to N`
sets where `send`/`sendfile` go and `peers` lists the table. In the demo,
`demoapp/driver.py --stations N` puts N stations on one simulated
channel (`ofdm_console sK.sock name --id K`).

## Identifying the station: the callsign beacon

The station id above is a short local address. The identity a radio
amateur's transmissions must carry is the CALLSIGN, and for that the
stations send the article's **Beacon** packet (typ 0: a Base38 callsign
and a 6-character Maidenhead locator, CRC-8; layout in
[phy.md](phy.md#frame-structure)). It is a frame of its own, keyed by
the board, not station traffic: no link-control word, never
acknowledged, never handed to the ARQ or the ladder.

**Public on both ends.** Its header is built under net key 0 whatever
the sender's key, and every receiver accepts typ 0 under key 0, so
stations on any net, addressed or not, hear it. A heard beacon goes to
the host as `EVT_BEACON` (the console prints `<< heard R9FEU LO88CA snr
+16.2 dB rung 0`) and nowhere else -- in particular it does not steer
which modes the receiver keeps active.

**Rung 0 by default.** EXTREME is the one mode every RECEIVING board
listens on (it is where the ladder decays to), so that is where a
beacon meant for strangers goes: about 23 s of air (22.3 s measured in
the demo, 22.9 s by the air-time model). `beacon -r N` or
`beacon_rung N` sends it faster, to boards that have that mode active.

**When it keys.** Only when the channel is idle **and the link is
between turns**: no reply owed to the peer (an ack, a bitmap, the second
CAPS leg) and none awaited from it (`station_owes_or_awaits`). An ID
then never delays an ack the peer is timing -- it would wait 23 s behind
an EXTREME beacon -- and never keys over a reply. In a transfer that puts
it right after a bitmap, before the next window, on the sender; right
after its own ack on the receiver, whose carrier the peer's carrier
sense then holds for. A broadcast gives it the yield between two groups.

**The timer** (`cport/src/ident.c`, shared by the firmware and the
demo app; `config beacon_auto`):

| mode | sends |
|---|---|
| 0, off (default) | only on `beacon` |
| 1, **while active** | if the station transmitted since its last ID: `beacon_every` (600) s after that activity began, or after 60 s with nothing of its own on the air -- the ID at the end of a contact. A silent station never IDs |
| 2, **interval** | every `beacon_every` s, traffic or not (the first at once) |

Every keying of the station but an ID counts as activity: link frames,
broadcast groups, stats replies, the test chirp. Measured in the demo
(two stations, 18 dB, 8x time scale): with S1 on mode 1, `beacon_every
60`, the 5000-byte file still crossed byte-exact with the same counters
as without (6 frames each way, 0 timeouts, 0 retransmissions); S1's
first ID went out after S2's bitmap and before its next frame, and its
second 60 s after its last frame. On mode 2, an idle S2 heard each of
the four beacons that ended before the run did, 60 s apart.

On the two boards (the wire, 2026-11-29): rung-0 beacons were heard at
+16.2 dB 22-23 s after keying, both ways, across different net keys
(A on 90, B on 60); a rung-4 beacon was not heard by a board listening
on EXTREME only and was heard (+24.7 dB) once the link had NORMAL
active; a 20 kB file crossed byte-exact with A identifying while active
(tx 11, 0 timeouts, 0 retransmissions, the ID between two parts and
one at the end). Recorded with the audio tap, 60 beacons each way: B
heard A 60/60, but A heard B only 33/60. Not the beacon: A's idle input
is noise humped at 1-2.5 kHz, and the receiver's carrier finder took
the EXTREME preamble's own comb tones for an interfering carrier and
notched them mid preamble ([phy.md](phy.md#interference-handling)).
With preamble blocks kept out of the finder, the same recording decodes
60/60. The same finder later cost a radio-stand message its first
transmission: B keyed a queued "hello!" 0.18 s after its own ack (the
station's turnaround/2 gap), the ack's data had kept a comb bin on, and
over the radios the tilted comb (one tone at 0.35 of the band) slipped
past the first version of that guard. A tone-count guard fixed both
(2026-12-02).

**What it is not.** The identity lives in the board's RAM like every
setting, so a host sets it at every attach (`--callsign`, or the
settings file's `callsign` line). An IDLE board (no host, §3.7 of the
protocol) keys nothing, and activity not yet identified when the host
leaves is forgotten rather than identified at the next attach. A
station sends ONE beacon packet per ID; nothing repeats it, and a
receiver that missed it waits for the next.

Host side: `CMD_BEACON` (set the identity, or key one now), `EVT_BEACON`,
keys 28-30 and `UP_CAP_BEACON` (`docs/modem-protocol.md` §6.10, §7.11,
§9). In the consoles: `callsign`, `beacon`, `heard`
([console.md](console.md#commands)).
