# OFDM Transceiver Prototype

An audio-band OFDM data modem for amateur radio. It started as a reproduction
of the PHY layer from the Habr article
[«Разработка цифрового радиолюбительского протокола на базе OFDM. PHY-уровень»](https://habr.com/ru/articles/1070804/)
and grew into a complete system: a link layer with an adaptive rate ladder
and ARQ, a bit-exact C port, and firmware that runs the whole station on an
STM32H743 board. Two such boards exchange messages, files and push-to-talk
speech through a pair of Baofeng UV-5R FM handhelds.

## What it does

- **Reproduces the article.** All 44 worked examples (CRCs, Base38,
  convolutional-code outputs, scrambler and interleaver sequences) match bit
  for bit. The BER/PER curves of Figures 23–24 give −7.2 dB sensitivity
  (BPSK ⅓, PER ≤ 10 %), against the article's −7.5 dB.
- **Adapts to the channel.** Three tiling modes (NORMAL, ROBUST, EXTREME),
  three modulations and four code rates form a 13-rung ladder, from
  7.8 bit/s at −17.9 dB SNR up to 1059 bit/s at +4.7 dB. Every frame names
  its own mode in its preamble, so a receiver never has to be told which
  mode is coming.
- **Delivers reliably.** Stop-and-wait and selective-repeat ARQ, streamed
  bursts behind a single preamble, QoS classes, a capability handshake, and
  a broadcast mode without acknowledgements for beacons and voice.
- **Runs on a microcontroller.** The C port is C99 with no malloc and no
  floating point on the signal path, checked bit-exactly against the Python
  fixed-point model. On a board the firmware is a USB modem: the host hands
  it messages and the board does everything else.
- **Works over real radios.** A 68 kB file crosses the board-to-board wire
  at 114 B/s. Over the two FM radios, 40 s of speech went each way at the
  top rung without losing a frame.

## How the pieces fit

```mermaid
flowchart TB
    PY["Python reference model<br/>ofdm_phy/<br/>float and fixed-point twins<br/>PHY · FEC · link · station"]
    GEN["gen_vectors.py<br/>tables + golden vectors"]
    C["C port<br/>cport/src/<br/>modem · FEC · station<br/>ARQ · ladder · broadcast"]
    DEMO["PC demo<br/>demoapp/<br/>two consoles over a<br/>simulated channel or SDR"]
    FW["board firmware<br/>cport/usb/<br/>STM32H743 · 12 kHz<br/>audio in and out · PTT"]
    HOST["host programs<br/>host/ · demoapp/<br/>consoles · benchmark<br/>KISS · IP tunnel · voice"]
    RADIO["Baofeng UV-5R<br/>or a wire"]
    PEER["the other board<br/>and its radio"]

    PY --> GEN -- "bit-exact tests" --> C
    C -- "same code" --> DEMO
    C -- "same code" --> FW
    HOST <-- "USB" --> FW
    FW <-- "audio · PTT" --> RADIO
    RADIO <-. "UHF FM" .-> PEER
```

The Python model is the reference. `gen_vectors.py` turns it into the C
port's tables and golden test vectors, and every C module must match them
bit for bit. The same C code runs in the PC demo and in the board firmware.
With a board attached, the PC only moves messages over USB.

## Quick start

### 1. The Python model (no hardware)

```bash
python3 -m venv venv
./venv/bin/pip install -r requirements.txt

./venv/bin/python experiments/verify_article.py      # 44 bit-exact checks
./venv/bin/python experiments/smoke_e2e.py           # end-to-end TX -> channel -> RX
./venv/bin/python experiments/ber_per_simulation.py  # article Figures 23-24 (~2 min, 8 cores)
```

### 2. The C port and a two-station chat on one PC

```bash
make -C cport                  # generate vectors, build, run every C test suite
make -C demoapp                # build ofdm_console

./venv/bin/python demoapp/driver.py --time-scale 8          # terminal 1: the channel
./demoapp/build/ofdm_console /tmp/ofdmchan/s1.sock Alice    # terminal 2
./demoapp/build/ofdm_console /tmp/ofdmchan/s2.sock Bob      # terminal 3
```

Type `send hello` in Alice's terminal. The first exchange runs at EXTREME,
the slowest rung, and the ladder climbs from there. `sendfile <path>`,
`status` and `stats` work too. `./venv/bin/python demoapp/chanctl.py
snr_db=-5 fading_hz=0.2` degrades the channel mid-session.

### 3. Two boards

Flashing goes through the ESP32 JTAG probe
([tools/esp32-probe/](tools/esp32-probe/README.md)); the wiring is in
[docs/stand.md](docs/stand.md).

```bash
make -C cport deps                          # fetch TinyUSB and the ST/ARM headers (submodules)
make -C cport bridge                        # start the probe bridge
make -C cport flash-radio-a flash-radio-b   # build and flash both boards

sudo cp host/99-ofdm-modem.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
./demoapp/build/ofdm_console --list                                     # serial numbers
./demoapp/build/ofdm_console --usb <serial> A --config demoapp/radio.conf

./venv/bin/python host/board_bench.py --quick   # both boards, ~5 min integration benchmark
```

`demoapp/radio.conf` holds the settings for a board on a Baofeng. Leave it
out on the wire. Push-to-talk voice is a browser app,
[host/webvoice/](host/webvoice/README.md).

## Repository layout

| Directory | What is in it |
|---|---|
| `ofdm_phy/` | Python reference: OFDM modem, FEC, packets, link layer, station, channel and RF simulators; `fixed/` is the integer twin |
| `experiments/` | reproduction and A/B scripts; each writes a JSON record beside its figure in `results/` |
| `results/` | figures, JSON records, benchmark records, radio captures |
| `cport/` | the C99 port, golden-vector tests, benches, and the STM32H743 firmware (`usb/`) |
| `demoapp/` | `ofdm_console`, the virtual channel, the SDR driver, `board_console.py` |
| `host/` | the Python USB driver and the host applications: benchmark, audio tap, KISS TNC, IP tunnel, push-to-talk voice |
| `voice/` | the speech side of push-to-talk: LSCodec at 250 bit/s, `voice_bcast.py`, speaker-adapter training |
| `tools/` | the ESP32 JTAG probe (`esp32-probe/`) and the radio-stand measurement tools (`baofeng/`) |
| `docs/` | architecture, protocol and stand documentation |
| `technical-report/` | LaTeX sources and the built PDF |

## Documentation

- **[Technical report (PDF)](technical-report/OFDM_Transceiver_Technical_Report.pdf)**:
  the whole story in 100+ pages, from the article reproduction to the radio
  stand. Rebuild with `make` in [technical-report/](technical-report/README.md).
- **[docs/](docs/README.md)**:
  [architecture](docs/architecture.md) ·
  [PHY](docs/phy.md) ·
  [link layer](docs/link.md) ·
  [RF](docs/rf.md) ·
  [fixed-point](docs/fixed-point.md) ·
  [design notes](docs/design-notes.md) ·
  [performance](docs/performance.md) ·
  [experiments](docs/experiments.md) ·
  [drivers](docs/drivers.md) ·
  [console](docs/console.md) ·
  [USB protocol](docs/usb-protocol.md) ·
  [modem protocol](docs/modem-protocol.md) ·
  [test stand](docs/stand.md) ·
  [radio stand](docs/radio.md) ·
  [C port plan](docs/c-port-plan.md)
- Component READMEs: [cport/](cport/README.md) ·
  [demoapp/](demoapp/README.md) · [host/](host/README.md) ·
  [voice/](voice/README.md)

## Where it differs from the article

The defaults stay faithful to the article, so its figures reproduce
unchanged. Where the article leaves a detail open, or where a measurement
forced a change, the choice is documented:

- Detection uses normalised metrics: a normalised Zadoff-Chu correlation,
  and a power-contrast ratio for the tone preamble.
- Preamble bins are scaled so the preamble has the same power per sample as
  the data symbols.
- The LLR sign is positive for a logical 1, as the article's own mapper does
  (its prose says the opposite).
- The link modes use bins 7..29 (656–2719 Hz) instead of the article's
  300–2400 Hz, because the FM radios' sub-audio high-pass smears the lower
  band far past the cyclic prefix.

The full list, with the reasons and measurements behind each one, is in
[docs/design-notes.md](docs/design-notes.md#known-deviations-from-the-article).

## License

MIT, see [LICENSE](LICENSE).
