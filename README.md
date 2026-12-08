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

### 0. Setting up

The build happens in a container, so it does not depend on the host OS;
all the host needs is Docker. `./bootstrap.sh` builds the image the first
time (Ubuntu 24.04, with the compilers the boards' firmware is built
with), builds the checkout in it, and opens a shell there:

```bash
./bootstrap.sh                 # a shell in the build container, the demo console built
./bootstrap.sh --firmware      # + the firmware's submodules and the radio image
./bootstrap.sh --check         # + every C suite and the article checks
./bootstrap.sh --hw            # all of the host's /dev and its network: the JTAG probe, flashing
./bootstrap.sh --report        # the image with LaTeX and mermaid-cli, + the report PDF
```

Run `./bootstrap.sh` again in another terminal for a second shell in the
SAME container; the two-station demo below needs three. The container
stops when its last shell exits. Files come out owned by you. Inside,
`python` is the image's own venv (`/opt/venv`): type `python
experiments/...` where these docs say `./venv/bin/python`. A host
`./venv` is never used or touched. Anything built on the host that cannot
run in the container is rebuilt there. On a Linux host the container
reaches the boards over USB without `--hw` (your udev permissions
apply); Docker Desktop on macOS and Windows passes no USB through. The
image is 2.5 GB (the ARM newlib is most of it); the report image adds
2.6 GB.

`docker/run.sh COMMAND` runs one command in a container of its own
(`docker/run.sh make -C cport radiofw`). `./bootstrap.sh --native` sets up
an Ubuntu/Debian machine itself instead: the missing apt packages (it
asks first), `./venv` at the versions pinned in `constraints.txt`, the
build and the checks.

### 1. The Python model (no hardware)

```bash
python3 -m venv venv
./venv/bin/pip install -r requirements.txt -c constraints.txt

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

## Applications

Everything you can run, grouped by what it needs. Python programs use
`./venv` (from `requirements.txt`) except the voice ones, which have
their own venv (`voice/requirements.txt`, built by `voice/setup.sh`).

### On one PC, no hardware

| Program | What it does | Docs |
|---|---|---|
| `experiments/*.py` | the article reproduction, the calibration figures and the A/B studies; each writes a JSON record beside its figure in `results/` | [experiments](docs/experiments.md) |
| `demoapp/build/ofdm_console` | the station console (C): chat, files, broadcasts, addressing, status; over the virtual channel, an SDR, or a board | [console](docs/console.md) · [demoapp](demoapp/README.md#usage) |
| `demoapp/driver.py` | the virtual channel between consoles (`--stations N`, `--audio` to hear it) | [drivers](docs/drivers.md#demoappdriverpy--the-virtual-channel) |
| `demoapp/chanctl.py` | changes that channel mid-session: `snr_db`, `fading_hz`, `delay_ms` | [demoapp](demoapp/README.md#usage) |
| `demoapp/sdr_driver.py` | the same channel as SSB through a real SDR (HackRF, any SoapySDR device); `--loopback` needs no radio | [drivers](docs/drivers.md#demoappsdr_driverpy--ssb-over-a-real-sdr) · [demoapp](demoapp/README.md#real-radio-sdr_driverpy-hackrf-one-and-other-soapysdr-devices) |
| `host/ofdm_modem.py --emulate` | the USB host driver against the device-side C, no board | [host](host/README.md#trying-it-without-hardware) |

### With the boards

| Program | What it does | Docs |
|---|---|---|
| radio firmware (`make -C cport radiofw`) | the USB modem with a radio: the whole station runs on the board | [cport/usb](cport/usb/README.md) · [modem protocol](docs/modem-protocol.md) · [USB binding](docs/usb-protocol.md) |
| `cport/bench/flash_boards.py` | builds and flashes the firmware, watched: proves the JTAG bridge first, kills a stalled flash, checks each board reset | [stand](docs/stand.md#flashing-the-firmware-flash_boardspy) · [probe](tools/esp32-probe/README.md) |
| `ofdm_console --usb <serial>` | the C console on a board | [demoapp](demoapp/README.md#ofdm_console---usb-the-c-console-on-a-real-board) · [console](docs/console.md#settings-file-usb-mode) |
| `demoapp/board_console.py` | the same console in Python, the board chosen by serial | [demoapp](demoapp/README.md#talking-to-a-specific-board-board_consolepy) |
| `host/ofdm_modem.py` | the Python host library, plus a small CLI | [drivers](docs/drivers.md#hostofdm_modempy--the-python-host-library) · [host](host/README.md#with-hardware) |
| `host/board_bench.py` | the two-board integration benchmark: messages, files, broadcasts, speech, recovery | [console](docs/console.md#scripted-the-two-board-benchmark) |
| `host/audio_tap.py` | records what each board hears, over USB, to time-aligned WAVs | [radio](docs/radio.md#tools-toolsbaofeng) |
| `host/measure_sendfile.sh` | file-transfer throughput between the boards | [performance](docs/performance.md) |
| `cport/bench/radio_beacon.py` | reads each board's firmware beacon over JTAG: counters, events, verdicts | [read-beacons](.claude/skills/read-beacons/SKILL.md) · [stand](docs/stand.md#host-connections) |

### Other software over the link

| Program | What it does | Docs |
|---|---|---|
| `host/kiss_bridge.py` | a KISS TNC (TCP or pty) for existing packet-radio software | [drivers](docs/drivers.md#hostkiss_bridgepy--kiss-for-existing-packet-software) · [host](host/README.md#the-applications) |
| `host/ip_tun.py` | IP over the link, with no AX.25 in the path | [drivers](docs/drivers.md#ip-over-the-link-without-ax25-hostip_tunpy) |
| `host/ax25_ip.sh`, `host/measure_ax25.sh` | IP over AX.25 through `kissattach`, and its throughput | [drivers](docs/drivers.md#ip-over-ax25-hostax25_ipsh--needs-two-machines) |

### Voice (the voice venv)

| Program | What it does | Docs |
|---|---|---|
| `host/webvoice/server.py` | push-to-talk in the browser: hold TRANSMIT, and the far board's speech plays as it arrives | [webvoice](host/webvoice/README.md) |
| `voice/voice_bcast.py` | measures speech latency from one board to the other, by broadcast | [voice](voice/README.md#latency-over-the-radio-voice_bcastpy) |
| `voice/roundtrip.py`, `voice/restore.py` | the codec alone: a WAV to 250 bit/s tokens and back | [voice](voice/README.md#run) |
| `voice/extract.py`, `train_adapter.py`, `eval_adapter.py` | trains the speaker adapter (FACodec timbre to LSCodec prompt) | [voice](voice/README.md) |

### Radio-stand measurement

| Program | What it does | Docs |
|---|---|---|
| `tools/baofeng/*.py` | chirp linearity, end-to-end band response, mic-level sweep, off-air decoding, HackRF tone transmitter, PTT carrier check, spectrograms, per-carrier SNR | [radio](docs/radio.md#tools-toolsbaofeng) |
| `demoapp/sdr_*.py`, `demoapp/tinysa.py` | SDR bring-up, drive-level sweep, receiver calibration against a tinySA | [demoapp](demoapp/README.md#real-radio-sdr_driverpy-hackrf-one-and-other-soapysdr-devices) |
| `tools/esp32-probe/rbb_bridge.py` | the JTAG probe's TCP-to-serial bridge (`make -C cport bridge` starts it) | [probe](tools/esp32-probe/README.md#running) |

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
