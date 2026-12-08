# `ofdm_console` — the station console

One binary (`demoapp/build/ofdm_console`, built by `make -C demoapp`)
with two modes that share the application layer but differ in where the
modem runs:

```bash
./ofdm_console /tmp/ofdmchan/s1.sock S1     # socket mode: DSP + station IN THIS PROCESS,
                                            # audio to a channel driver (drivers.md)
./ofdm_console /tmp/ofdmchan/s3.sock S3 --id 3
                                            # ... with station addressing (driver.py
                                            # --stations 3 puts three on one channel)
./ofdm_console --list                       # enumerate attached boards
./ofdm_console --usb [serial] [name]        # USB mode: a terminal onto a real board's
                                            # own station (usb-protocol.md)
./ofdm_console --usb [serial] [name] --config radio.conf
                                            # ... and apply a settings file at attach
./ofdm_console --check-config radio.conf    # check a settings file, no board needed
```

`board_console.py` is the Python equivalent of USB mode (same commands,
same envelopes; `--serial`, `--list`, `--msg-max` to override what INFO
reports). Serial may be omitted when exactly one board is attached; the
default console name is the serial's head (both boards of a wafer share
the tail).

## Full-screen mode

On a terminal the console takes the whole screen. Both modes get the
same layout:

```
 ofdm_console · S1 · socket /tmp/ofdmchan/s1.sock               18:12:43   title, clock
 station S1   callsign R9FEU LO88CA   audio clock 142.6 s   debug on     status: live,
 channel idle   level +1.2 dB over the floor   last frame SNR +22.5 dB     redrawn as it
 link    rung 12 (1059 bit/s)  peer asks 12  we ask 12  cap 12  losses 0   changes
 peer    UB1ABC KP50AA  1504 km, bearing 290°  beacon 26 s ago  unaddressed
 ...
── events ───────────────────────────────────────────── F2/Ctrl-T: size ─
18:12:41 >> frame at rung 7 (0.8 s air time)                               frames keyed,
18:12:41 dbg t=136.1 RX_FAIL      mode=1 (header CRC)                      board log, debug
── chat ──────────────────── PgUp/PgDn scroll  Up/Down history  Tab completes ─
18:12:10 S1: hello from S1, привет!                                        sent: cyan
18:12:33 UB1ABC: Привет от S2: the link works both ways                    received: green
── Enter sends  Ctrl-J or Alt-Enter: new line ──────────── 2104 / 4096 bytes ─  a message's size
> see the log: [Pasted text #1 +41 lines]                                  the input: it grows
  and tell me what you think_                                              upward, 10 rows at most
```

- **Status.** USB mode shows the board, link, peer, queues and frame
  counters from the status frame the board pushes every 0.5 s. Socket
  mode shows the same from this process's own station, plus carrier
  sense.
  - The first line carries THIS station's identity: callsign, locator
    and, with addressing on, its station id.
  - `channel` on the `link` line (USB mode) is the board's own view, from
    the status frame: `TRANSMITTING` (our radio keyed), `RECEIVING` (a
    frame is being decoded), `BUSY` (carrier sense hears something),
    else `idle`. A device with no channel to report (the emulator)
    shows `not reported`, never `idle`. The plain `status` line prints
    the same words.
  - `peer` is the far station:
    - its callsign and locator, from the newest callsign beacon heard
      (several heard: the newest, plus a count -- `heard` lists them);
    - distance and great-circle bearing, once both locators are known;
    - when its beacon arrived and at what SNR;
    - its station id: the destination, and the station actually being
      talked to when that differs; `unaddressed` when addressing is
      off;
    - on a board, when its last frame arrived.

    When the peer's capability record declared a callsign, the line
    shows that one, marked `declared` -- it IS the station the link
    talks to. Otherwise: a beacon carries no station id, so on a
    channel with several stations the callsign is the newest one heard,
    not proven to be the station the link talks to. Until a beacon arrives the line says
    "unknown": the far station IDs when its operator types `/beacon`,
    or by itself every `beacon_every` (600 s) only if its `beacon_auto`
    is on (default off), and it cannot ID at all without a callsign of
    its own. The first line says "not
    set" for a station without one -- a board forgets its callsign at
    every reset, so put a `callsign` line in the settings file.
  - `caps` is the peer's capability record.
  - A board reports its own callsign only in its config line, so the
    console asks for it once at attach and reads the reply without
    printing it (piped output is unchanged). A `callsign` SET
    updates it. A file in transit gets a line per direction, for as long as it
  lasts: `send` / `receive`, the part in flight, a progress bar (a
  fifth of the screen's width, 10 to 40 cells), bytes, B/s and, on the
  sending side, the time left.

  ```
  send    baofeng_rx_frontend.kicad_sch  part 2/4  █████▍░░░░░░░░░░░░░░ 27%  3.2/11.8 kB  70 B/s  2:02 left
  receive baofeng_rx_frontend.kicad_sch  part 2/4  ███████▊░░░░░░░░░░░░ 39%  5.0/~12.8 kB  121 B/s
  ```

  A long file name is shortened around an ellipsis, keeping its head and
  its extension: `baofeng_rx_front…stand.kicad_sch`. On these lines it
  gets a third of the screen's width (16 to 48 columns, following a
  resize), and on the event and chat lines 32 columns. The line that
  starts a transfer (`queued file ...`, `receiving file ...`) and the
  `stored as` path keep the full name, so the scrollback and `--log`
  still say exactly which file it was. Plain mode prints every name
  whole.

  The sending side counts what the PEER has acknowledged -- the board's
  delivery report (modem-protocol.md §8.2), not the queue depth, which
  drops as soon as a part starts transmitting. A firmware without that
  report gets "handed N/M parts to the board" and a note that delivery
  cannot be seen. The receiving side estimates the total from the first
  part (`~`).
- **Events.** The link chatter and the debug stream go here, never into
  the chat. That covers every keyed frame, the board's log lines, file
  part progress and `debug on` output. Timeouts, failures and drops show
  in yellow. A file logs every part on both ends, the last one included:
  `part k/N delivered` as the peer acknowledges it, `part k/N` as it is
  stored.
- **Chat.** Sent messages are cyan and received ones green. A sent
  message is labelled with this station's callsign once one is set (the
  board's, as its config reports it; the console's own in socket mode),
  else with the console's name (the serial's first four characters for
  a board). A received
  message is labelled with the callsign its sender DECLARED in its
  capability record (`R9FEU #2`, or `R9FEU` unaddressed); else `#2`
  when addressing names the sender; else the callsign heard on the
  channel when it is the only one heard since the console started; else
  `peer`. A beacon carries no station id, so with two or more callsigns
  heard only the record can say which one sent a message -- and records
  are exchanged before bulk traffic only, so a stranger's first chat
  lines show no callsign until a file or `bulk 8` has gone. Plain output
  is unchanged. When a second callsign is heard with addressing off,
  the chat warns in red: several unaddressed stations mix up and lose
  each other's messages without an error (measured: one of two messages
  acked and dropped, each sender delivering the other's). Other text is coloured too: files,
  broadcasts and beacons that arrived are green, transfers queued are
  cyan, errors red, and command replies stay plain. A file is a start and
  a verdict in the chat: `queued file ...` then `file ... delivered: ...
  (B/s)` -- or `NOT delivered`, naming the part given up on -- on the
  sending side; `receiving file ...: N parts` then `stored as ...` on the
  receiving one. One file at a time: `sendfile` refuses a second while
  the first is in flight.
  - Every message you send carries a **delivery mark** after its time,
    like a messenger's ticks: `◷` queued (waiting in the station's
    queue), `↑` on the air (sent, awaiting the peer's acknowledgment),
    `✓` delivered (the peer holds all of it), `✗` failed (given up on at
    the retransmission limit, refused by the board, or lost with a board
    that restarted). On a terminal that is not UTF-8: `.` `^` `+` `x`.
    The marks come from the station's own counters, the same way file
    parts do (the 69-byte status frame). `--log`
    writes each change as its own line (`delivered S1: ...`). Plain mode
    prints nothing new.
  - Text from the peer is sanitised: no control character reaches the
    terminal.
  - A binary payload (a `bulk` pattern) shows as its size.
- **Input.** Text you type is a message: Enter sends it (`send`).
  - A command starts with `/`: `/status`, `/sendfile notes.txt`,
    `/to 3`, `/quit`. The command tables below apply unchanged, with
    the `/` added.
  - `/help` lists the keys first.
  - **Several lines.** Ctrl-J, Alt-Enter, or `\` then Enter starts a new
    line. Shift-Enter does too where the terminal tells it from Enter
    (xterm's modifyOtherKeys, the CSI-u protocol); most send a plain
    Enter for it. The field wraps to the screen and grows upward to 10
    rows, then scrolls, with an arrow at the edge that hides lines. The
    newlines travel in the message, and the far console shows them as
    line breaks. A trailing new line is dropped.
  - **Pastes.** A paste is text, never Enter: its new lines stay inside
    the message. The console turns on the terminal's bracketed paste;
    without it, keys that arrive in one burst with a CR inside are taken
    as a paste, so twenty pasted lines cannot become twenty
    transmissions. A paste over 800 characters or 5 lines shows as one
    token, `[Pasted text #1 +41 lines]`. The cursor steps over it,
    Backspace deletes it whole, and Enter sends the full text in its
    place. History keeps it collapsed.
  - **The size limit.** A message is held to what the station carries
    in one message: the board's limit and its peer's, whichever is
    smaller (3328 bytes between two radio boards), or 4096 in socket
    mode. The rule above the input counts the bytes, yellow from 90 %
    and red over the limit. At the limit typing stops. A longer paste
    is cut to fit, and a note gives the size it had. The limit can
    shrink under text already typed, when a board learns a smaller
    peer; Enter then refuses the line and keeps it. A `/command` is
    held only to the field's own 8192 bytes. For anything longer, use
    `/sendfile`.

| key | does |
|---|---|
| Enter | sends; after a `\` it starts a new line instead |
| Ctrl-J, Alt-Enter | a new line in the message |
| Up / Down | move between the input's lines; past the first or last one, history (with text typed, only the lines that start with it) |
| Tab | completes a `/command` (lists the candidates when ambiguous) |
| PgUp / PgDn | scroll the chat; Home / End on an empty line: top / bottom |
| F2 or Ctrl-T | events pane: small, large, hidden |
| Ctrl-A / E, Ctrl-U / K / W | start / end of the line, delete to its start / end (at the edge: join lines) / the previous word |
| Ctrl-C | clears the input; on an empty one it quits, as does Ctrl-D |

- **History** is kept in `~/.ofdm_console_history` (`OFDM_CONSOLE_HISTORY`
  overrides it), the last 1000 entries. One entry is one line of the
  file: a new line inside it is stored as 0x1F, and a collapsed paste
  sits between two 0x1D bytes.
- **On quitting** the terminal is restored and the last 40 chat lines
  are printed, so the conversation stays in the scrollback.
- **`--log FILE`** appends a full transcript of both panes.
- **Resizing.** The layout follows the window as it is resized; nothing
  waits for the next status tick.
  - **Status.** A line too wide for the screen wraps between its fields
    (the groups separated by two or more spaces), and its next rows start
    under the first value:

    ```
    link    rung 12 (1059 bit/s)  peer asks 12  we ask 12  cap 12
            losses 0  SNR peer +6.0 dB ours +22.9 dB  heard 25s ago
    ```

    A field wider than a whole row breaks at a space inside it.
  - **Short of rows.** The chat keeps a quarter of the screen and the
    events three rows, and the panel takes at most half. Every status
    line then gets its first row, and the lines that need the fewest
    more rows are completed first: as many whole lines as fit, which
    keeps the counters and a transfer's progress over the wordier
    lines. A line cut short fills its last row and ends in `…`.
  - **Events.** In its small size the pane is a sixth of the height (3
    to 12 rows). A long event wraps to at most three rows, and one
    longer still ends in `…` (the `--log` file has it whole).
  - **Chat.** It re-wraps to the new width. Scrolled back, it keeps the
    same text at the bottom of the window across a width change.
  - **Title and rules.** The title shortens the socket path or board
    serial from the left. The rules' key hints shorten, then go.
  - **File names** in the transfer lines are re-shortened to the new
    width (see above).
- **When it is used.** Only when stdin and stdout are both terminals.
  Piped or redirected, or with `--plain`, the console is the line
  console it always was, with byte-identical output (scripts, the
  benchmark and `smoke_test.sh` parse it). A build without ncursesw is
  line-only.

## Commands

Delivered transfers (ARQ: tracked and retransmitted until acknowledged,
or until the retransmission limit drops them -- 8 unanswered sends by
default, `config max_tries`; the board then logs `message dropped: ...`
and `stats` counts it):

| command | what it does |
|---|---|
| `send <text>` | interactive message; jumps ahead of bulk traffic |
| `load <file>` | apply a settings file (see "Settings file") |
| `sendfile <path>` | file over burst ARQ, DEFLATEd whole first (magic 0x04/0x03; received as `rx_<name>`) |
| `bulk <n>` | queue an n-byte test pattern |

Non-ARQ transfers (nothing is ever repeated; losses stay lost):

| command | what it does |
|---|---|
| `bcast [-r <rung>] <text>` | text broadcast (`broadcast` in socket mode) |
| `bcastfile [-r <rung>] <path>` | file broadcast, raw bytes, received as `rx_broadcast.bin`; no size cap — the console reads the file sequentially as the board drains |

Configuration and diagnostics:

| command | what it does |
|---|---|
| `config` | ask the board for its current settings (the settings live there) |
| `config <key> <val>` | set one, e.g. `rung_ceiling`, `burst_window`, `win_max`, `max_tries` (sends before a message is dropped; 0 = never); every key is in [modem-protocol.md §9](modem-protocol.md) |
| `debug [on\|off]` | the board's diagnostic event stream + printing (one command does both) |
| `status` | rung (the next frame's; `last tx N` when it differs), SNR, die temperature, queues, peer capabilities, broadcastfile feed progress |
| `stats` | frame counters: tx, rx, timeouts, retransmissions, messages dropped at the limit; the USB link's `resyncs` and `crc errors` (both 0 when healthy) |

Station addressing (several stations on one channel; [link.md
"Addressing"](link.md#addressing-several-stations-on-one-channel)):

| command | what it does |
|---|---|
| `config station_id <1..254>` | turn addressing on with this id (`--id N` in socket mode); 0 = off. Starts the link over: queued messages are dropped, peers forgotten |
| `to <id>` | where `send`, `bulk` and `sendfile` go from now on (`config peer <id>` on a board). A file keeps the destination it started with |
| `peers` | the stations this one knows: who it is talking to now (`*`), when each was last heard, its SNR, the rung asked for and sent at, frame counts |

Received messages then print their sender (`<< message from 3`), and
`status` adds a line: this station's id, where it sends, and who it is
talking to.

Identification -- the **callsign beacon**, the article's Beacon packet
(callsign + Maidenhead locator; [link.md "Identifying the
station"](link.md#identifying-the-station-the-callsign-beacon)):

| command | what it does |
|---|---|
| `callsign <CALL> <QTH>` | set the identity: 1-10 of `A-Z 0-9 /` and a 6-character locator (`callsign R9FEU LO88CA`); `callsign -` clears it. A board keeps it in RAM only: `--callsign CALL QTH` (socket mode, `board_console.py` takes `--callsign CALL --qth QTH`) or a `callsign` line in the settings file sets it at every attach |
| `beacon [-r <rung>]` | key one beacon now. Default rung: `beacon_rung`, 0 = EXTREME, the one mode every listening board has |
| `config beacon_auto 0\|1\|2` | the timer (`beacon_auto <n>` in socket mode, `--beacon-auto`): 0 off (default); 1 **while active**, every `beacon_every` s of this station's activity and once 60 s after it ends -- a silent station sends nothing; 2 **every** `beacon_every` s, traffic or not |
| `config beacon_every <s>` | the interval, 60..86400 s (default 600) |
| `config beacon_rung <r>` | the default rung |
| `heard` | the callsigns heard so far: locator, last time, SNR, rung, count, and the distance and bearing once our own locator is known |

A heard beacon prints `<< heard R9FEU LO88CA  snr +16.2 dB  rung 0`
(plus `(1504 km, bearing 87°)` once our own locator is known)
whatever the net key or station id: the packet is public. A beacon keys
only when the channel is idle and neither station owes the other a
reply, so it slots between a transfer's windows instead of colliding
with them; at rung 0 each one holds the channel ~23 s.

## Behaviors worth knowing

- **File parts are window-aligned.** A part is one station message,
  split at `peer_win_max × 200` minus the envelope head so every part is
  exactly one streamed window — one acknowledgment per part. The first
  bulk transfer to a stranger splits conservatively (window 8): the
  capability handshake is *triggered by* that transfer, so its record
  arrives too late to size it. Prime with any small bulk item when it
  matters.
- **Pacing is against the board, not a timer**: file parts against the
  bulk-queue depth in the status stream (`INFLIGHT` in flight),
  broadcastfile chunks against the `bc_free` field.
- **Broadcasts negotiate first** when no rung is given: an idle or
  stale link holds the payload while the board probes (the probe *is*
  the capability exchange), releasing at the negotiated rung — the
  board's log line states the rung, the group geometry and the total
  air-time estimate. An explicit `-r` bypasses the hold; `-r 0` is the
  beacon-to-strangers case (EXTREME is the only mode an idle station
  is guaranteed to be listening on).
- **`status` shows the peer's declared record** once the handshake has
  run: capabilities, message size, window, rung ceiling. `capabilities
  unknown` means no bulk exchange has happened yet.
- Socket mode adds channel-side knobs (`stream on|off`, `window <n>`,
  `tries <n>`, `compress on|off`, `tune <hz>`) — see `help` in the console.

## Scripted: the two-board benchmark

`host/board_bench.py` is two `board_console.py` consoles driven by a
script instead of a keyboard (the `Console` class, subclassed to record
instead of print, one thread per board owning its USB handle), plus the
webvoice server for speech. It runs the traffic an operator generates,
in both directions and in combination, and records what each cost:

| scenario | what is measured |
|---|---|
| `attach` | INFO, initial rung / SNR / peer state / die temperature |
| `warmup` | a bulk primer each way: seconds to delivery and to the capability handshake, rung and SNR after |
| `message` | interactive messages A→B then B→A, latency each |
| `chat` | messages queued on both boards at once: arrival times |
| `bulk` | bulk-queue test patterns each way: latency, B/s |
| `file` | a file each way: byte-exact, B/s, tx frames, timeouts, retransmissions |
| `file_bidir` | a file each way at the same time |
| `file_chat` | a file one way while the receiver chats back |
| `bcast` / `bcastfile` | text / file broadcast each way: frames ok / lost, bytes stored |
| `bcast_msg` | a reply queued at the receiver during a broadcast: when it arrives |
| `speech` | push-to-talk each way: warm-up, first audio out, bytes lost, frames ok / lost |
| `speech_file` | a file right after the speech |
| `stale` | idle past `RX_STALE_S`, then one message: rung decay and recovery |

Every scenario records ok/failed and its metrics; a failure does not
stop the run. Output: `results/board_bench.json` (metrics plus both
consoles' logs) and `results/board_bench.md` (one line per scenario);
`--quick` for small sizes, `--scenarios` for a subset, `--merge` to
re-run a subset into the existing record. Received files, logs and the
speech source live in `results/board_bench_work/` (ignored by git).

Two things the numbers mean: a message queued during a broadcast
arrives ~18 s after the broadcast ends (the receiver's transmitter is
held for `BC_RX_HOLD_S` past the last group), and a cold link (both
boards decayed to rung 0) takes ~55 s to warm because the primer and
its acknowledgement go out as EXTREME frames.

## Channel debug mode (boards only)

The board can impair its OWN transmit output so the peer sees a
channel instead of a cross-wire: `config chan_snr <dB>` adds white
Gaussian noise at that SNR relative to the clean signal's mean power
(999 = off), `config chan_fade <centi-Hz>` adds Rayleigh fading with
that Doppler spread (0 = off), and `config chan_delay <0.1 ms>` makes
it two equal taps with that delay (0 = one flat tap). CCIR 520 HF
presets: good 5/10, moderate 10/50, poor 20/100 (delay/fade). The
impairment is integer and saturating (clamped to int16, never wrapped)
and restarts at every key-up; fading's Hilbert delay is flushed at the
end of each transmission. `config` alone shows the settings; the
benchmark applies them to both boards with `--config`. `cport/src/chanimp.c`,
tested by `make test` (`test_chan`).

What it showed the first time it was switched on (2026-09-13, stand):
with A impaired and B clean, a 46 s EXTREME frame and BPSK groups
cross the CCIR "moderate" channel at 20 dB intact, while a QAM16 group
at rung 12 is not even acquired -- and a file transfer with BOTH boards
impaired never finishes, because the receiver's SNR estimate reads
15-19 dB for a set 10-20 dB, the ladder therefore sits on QAM16 rungs
that Rayleigh fades kill, and the acknowledgements die the same way
until consecutive losses walk it down to rung 0. Two calibrations the
mode exposes: the on-wire SNR estimate reads ~9 dB above the configured
AWGN level (10 dB set -> 19 dB read, 3 -> 15), and the rate ladder has
no notion of fading depth. Neither is the mode's business; both are now
measurable without a real channel.

## Settings file (USB mode)

A board's settings live in its RAM. A reset or power cycle puts it back
on its boot values, which are the RADIO link's (PA0, a 400-ms PTT lead,
`mic_gain -6`). A settings file carries the rest -- the callsign, a
different radio's levels -- and `wire.conf` moves a board onto the
board-to-board wire for debugging:

```bash
./ofdm_console --usb 3200...3436 A --config radio.conf   # callsign etc.
./ofdm_console --usb 3200...3436 A --config wire.conf    # debug: the wire
```

The file is applied right after attach. The console then asks the board
for its `config`, so the line printed is what the board actually holds.
`load <file>` at the prompt re-applies a file, and `--check-config
<file>` validates one without a board, printing what it would send.

The format is one setting per line:

```
# comment to the end of the line; blank lines are ignored
rx_input 1           # key value -- the keys of the config command
config ptt_lead 400  # a leading "config" is accepted too
```

- **Values** are whole integers (`0x` hex accepted).
- **Errors.** A file with any error (unknown key, missing or non-integer
  value, extra token) applies nothing, and each error is reported as
  `file:line`. A typo must not leave a radio half-configured.
- **`chirp`** is refused. It is an action that keys the radio, not a
  setting, and a file applied at every attach must never transmit.
- **`callsign <CALL> <QTH>`** is the one two-word line: the beacon's
  identity, checked like the command. It is where the identity
  belongs, since the board forgets it at every reset. (`beacon_auto` is
  a setting: it makes the board identify on its own later, as a radio
  station is required to, not at the moment the file is applied --
  except interval mode, whose first beacon is due at once.)
- **`demoapp/radio.conf`** holds the radio stand's settings (a Baofeng
  on each board).

The Python `board_console.py` does not read settings files; its
`--callsign CALL --qth QTH` sets the identity at attach.

## PTT for a radio (boards only)

The radio firmware keys **PB14** (active-high) for every transmission:
from key-up until the last sample has left the DAC. Wire a radio's PTT
driver to it and the radio transmits exactly when the board does. Two
settings add time around the frame for the radio, both 0 by default
(the cable stand has no radio, and its measured figures were taken
without them): `config ptt_lead <ms>` holds the DAC at mid-rail for
that long after keying, before the frame's first sample -- the radio's
TX attack time; the frame starts later, it is never cut -- and
`config ptt_tail <ms>` holds it after the last sample, before
releasing. Both clamp to 0..2000 and show in `config`.

Measured with a Baofeng on the pin (HackRF, 2026-11-15): the firmware
holds PB14 for exactly lead + frame + tail (the beacon's
`ptt_last_ticks`), and the radio stays on the air another 0.20-0.36 s
after release. A station replies 150 ms after decoding and nobody hears
while keyed, so a TAIL is only safe when the peer's lead covers it: tail
200 against a peer with lead 0 lost every acknowledgement and walked the
ladder down to EXTREME, while the same tail against a peer with lead 300
delivered every message first time. With radios at both ends, set
`ptt_lead` to ~400 ms on BOTH stations (it also has to cover the other
radio's release time) and leave `ptt_tail` at 0. The lead must also
cover the RECEIVING radio's squelch opening: the EXTREME receiver needs
nearly its whole preamble -- host replay of a clean frame (interf_rx,
2026-11-17) reads 16.2 dB whole, 7.4 dB with the first 0.4 s missing,
-5.7 dB at 0.6 s, and fails to decode at 0.8 s. That is how a HackRF
recording that started 0.6 s late read a clean Baofeng link as -7.5 dB.

The pin is released if the firmware stops: after 1 s with the DAC
starved while keyed (the beacon's `ptt_cuts`), and on any fault. The
beacon also carries `ptt_last_ticks` (the last keyed time, in 12 kHz
ticks) and `ptt_keyups`, which must equal `tx_frames` --
`bench/radio_beacon.py` says so when it does not. `cport/src/ptt.h`,
tested by `make test` (`test_ptt`).

### Receive input

The receiver samples **PA0** by default, where a radio's audio arrives
through an RC front end (`tools/baofeng/kicad/`: J2 pin 2 to PA0, pin 1
to 3.3 V, pin 3 to GND). `config rx_input 0` switches it to **PA6**,
the board-to-board wire, for debugging (`wire.conf` sets it with the
wire's other values), and `config rx_input 1` switches back. The switch
happens between two converter samples; the DC blocker and carrier sense
then settle (~0.1 s). It shows in `config`, and the beacon's
`rx_input` reports the input the converter is actually set to.

### Radio microphone output

Every transmitted sample goes out on **two** DAC pins: **PA4** (the
board-to-board wire) and **PA5** (DAC channel 2), for a radio's
microphone through the AIOC rev 1.2 mic network (PA5 -> 4.7 k -> node,
1.5 k node to GND, 4.7 uF node to MIC+; the 100 R || 100 nF attenuator
leg from the node to **PA3**). PA3 is an open-drain output held LOW
from boot -- mic level, ~24 mV peak at our frame peaks, the AIOC's own
default for these radios. `config mic_boost 1` releases it for line
level (~0.3 V peak, 22 dB hotter, which overdrives a Baofeng), and
`config mic_boost 0` pulls it low again. `config mic_gain <dB>`
(-40..0, default 0) scales PA5 alone, digitally, for finding the
level the radio's limiter leaves alone. `config chirp <ms>` keys one
linear 280-2700 Hz test sweep through the same path, at a modem
frame's RMS, for measuring a radio channel. Separate pins, so the
network never loads the wire. PA2, PA3 and PA5 were measured free on
both boards (each follows the internal pull both ways).

What these settings measured on a Baofeng -- linearity, the limiter,
the response, the noise floor, the recommended `mic_gain` -- is in
[radio.md](radio.md).

## Leaving

Both consoles say goodbye to the board (`CMD_DISCONNECT`) on `quit`,
on end of input and on Ctrl-C, so the board's "host attached" LED state
drops at once instead of 3 s after the last keepalive. The radio board
then goes IDLE: it decodes, acknowledges and transmits nothing, and the
peer's messages time out at their sender
([modem-protocol.md](modem-protocol.md) §3.7). Quitting also RESETS the
board's transfers: a message or file still queued or unacknowledged is
dropped, not sent later. Wait for `status` to show the queues empty and
nothing pending before you quit. A crash or a
pulled cable still relies on the timeout. The Python driver sends it
from `OfdmModem.close()`, so every Python host program that closes
cleanly (`board_console.py`, `board_bench.py`, the webvoice server, the
KISS bridge) gets it for free.

## Files produced

| file | source |
|---|---|
| `rx_<name>` | received `sendfile` (in the console's working directory) |
| `rx_broadcast.bin` | received `bcastfile`/`broadcastfile` (opaque broadcasts) |
