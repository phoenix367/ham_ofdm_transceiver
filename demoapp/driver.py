#!/usr/bin/env python3
"""Virtual channel driver: exposes the station "devices" (two by default,
--stations N for more) and a control device as Unix sockets, and moves
12 kHz int16 audio between the stations through a simulated HF channel in
(scaled) real time.

Devices (created under --dir, default /tmp/ofdmchan):
  s1.sock, s2.sock  full-duplex audio streams (raw int16 LE both ways),
  (... sN.sock)     one per station -- connect one app instance to each
  ctl.sock          channel configuration: newline-delimited JSON, e.g.
                    {"snr_db": 0, "fading_hz": 0.2, "delay_ms": 15}
                    {"get": true} returns the current config

Channel model per direction (independent fading realizations):
  propagation delay (delay_ms) -> Rayleigh fading (Doppler-band-limited
  complex gain, fading_hz; 0 disables) -> AWGN at snr_db relative to the
  running RMS of active signal -> half-duplex mute (a transmitting station
  hears only its own noise floor).

With more than two stations (station addressing, ofdm_console --id)
every receiver hears the SUM of the other stations it can hear, so two
keying at once collide. Fading and delay are per TRANSMITTER (one
realization heard by every receiver), not per pair.

TOPOLOGY (docs/mesh-design.md section 11). Who hears whom is a per-pair
link gain in dB, transmitter -> receiver, on top of snr_db (a link at
-10 dB is heard 10 dB below the nominal level), or OFF: not heard at
all. --topology full (the default: every pair at 0 dB, the driver's
output identical to before topologies existed), chain (each station
hears only its neighbours in s1..sN order, so s1 and s3 are HIDDEN from
each other behind s2), star (s1 is the hub; the others hear only s1),
ring (a chain closed sN-s1), or a JSON file:
    {"links": {"s1-s3": "off", "s1>s2": -6}, "channels": {"s3": 1}}
"a-b" sets both directions, "a>b" only a heard at b.

CHANNELS. Each station's radio sits on a channel (an integer, default
0); a receiver hears only transmitters on its own channel. Changing a
station's channel makes it deaf and silent for retune_ms (a radio's
synthesizer settling; 0 by default). A station's host retunes its
"radio" through ctl.sock, as a mesh daemon would through a CAT radio.

Control (ctl.sock), merged into the running config:
    {"topology": "chain"}                     reset the links to a preset
    {"links": {"s1-s3": "off", "s1>s2": -6}}  set links ("off"/null = off)
    {"channel": {"s2": 1}}                    retune stations
    {"retune_ms": 50}

Pacing: TICK samples every TICK/fs/time_scale wall seconds. time_scale > 1
accelerates the world uniformly; apps that clock the protocol from received
samples (as ofdm_console does) are unaffected by the scale.
"""

import argparse
import asyncio
import json
import time
from pathlib import Path

import numpy as np

FS = 12000
TICK = 120  # 10 ms of audio per tick


class Fader:
    """Streamed Rayleigh gain: one-pole-filtered complex Gaussian,
    normalized to unit mean power."""

    def __init__(self, rng):
        self.rng = rng
        self.state = complex(1.0, 0.0)

    def gains(self, n, doppler_hz):
        if doppler_hz <= 0.0:
            return np.ones(n)
        # one-pole IIR at the Doppler corner, per-sample
        a = float(np.exp(-2.0 * np.pi * doppler_hz / FS))
        g = np.empty(n, dtype=np.complex128)
        s = self.state
        # generate at tick rate then hold (Doppler << tick rate)
        w = (self.rng.standard_normal() + 1j * self.rng.standard_normal())
        s = a ** n * s + np.sqrt(max(1.0 - a ** (2 * n), 1e-12)) * w
        self.state = s
        g[:] = s
        # stationary |s|^2 averages 2 (unit variance per component)
        return np.abs(g) / np.sqrt(2.0)


class Station:
    def __init__(self, name):
        self.name = name
        self.channel = 0
        self.deaf_until = 0  # tick index: retuning until then
        self.writer = None
        self.txq = np.zeros(0, dtype=np.int16)  # queued TX audio
        self.delay = np.zeros(0, dtype=np.float64)  # propagation line
        self.sig_rms = 3000.0  # EWMA of active-signal RMS (noise sizing)


class Driver:
    def __init__(self, ddir, time_scale, audio=False, volume=0.3,
                 stations=2):
        self.dir = Path(ddir)
        self.scale = time_scale
        self.cfg = {"snr_db": 20.0, "fading_hz": 0.0, "delay_ms": 5.0,
                    "time_scale": time_scale, "retune_ms": 0.0}
        self.rng = np.random.default_rng(1234)
        self.st = [Station(f"s{i + 1}") for i in range(stations)]
        self.n_tick = 0
        # link_db[tx][rx]: gain of tx as heard at rx, dB; None = not heard
        self.topology = "full"
        self.link_db = None
        self.set_topology("full")
        # the first two seeds are the two-station driver's, unchanged
        seeds = [77, 99] + [100 + i for i in range(2, stations)]
        self.faders = [Fader(np.random.default_rng(s)) for s in seeds]
        self.volume = volume
        self.audio = None
        self.audio_up = 1
        if audio:
            self._open_audio()

    def _open_audio(self):
        """Monitor speaker: left = station 1's receiver, right = station
        2's. The blocking audio writes become the pacing clock (the sound
        card is the most honest real-time source there is)."""
        try:
            import sounddevice as sd
        except ImportError:
            raise SystemExit("--audio needs the sounddevice module: "
                             "pip install sounddevice")
        for rate, up in ((FS, 1), (4 * FS, 4)):
            try:
                s = sd.OutputStream(samplerate=rate, channels=2,
                                    dtype="int16", blocksize=TICK * up)
                s.start()
                self.audio = s
                self.audio_up = up
                print(f"[driver] audio monitor on at {rate} Hz "
                      f"(L = s1 RX, R = s2 RX, volume {self.volume})")
                return
            except Exception as exc:
                err = exc
        raise SystemExit(f"--audio: no usable output device ({err})")

    def _play(self, deliver):
        v = self.volume
        st = np.stack([deliver[0].astype(np.float64) * v,
                       deliver[1].astype(np.float64) * v], axis=1)
        if self.audio_up > 1:  # linear interpolation to 4x rate
            n = st.shape[0]
            xi = np.arange(n * self.audio_up) / self.audio_up
            st = np.stack([np.interp(xi, np.arange(n), st[:, 0]),
                           np.interp(xi, np.arange(n), st[:, 1])], axis=1)
        self.audio.write(np.clip(st, -32768, 32767).astype(np.int16))

    # --- topology and channels ----------------------------------------------

    def _idx(self, name):
        for i, s in enumerate(self.st):
            if s.name == name:
                return i
        raise ValueError(f"no station {name!r} (have "
                         f"{', '.join(s.name for s in self.st)})")

    def set_topology(self, name):
        n = len(self.st)
        if name == "full":
            link = lambda a, b: 0.0
        elif name == "chain":
            link = lambda a, b: 0.0 if abs(a - b) == 1 else None
        elif name == "ring":
            link = lambda a, b: 0.0 if (abs(a - b) == 1
                                        or abs(a - b) == n - 1) else None
        elif name == "star":
            link = lambda a, b: 0.0 if 0 in (a, b) else None
        else:
            raise ValueError(f"unknown topology {name!r} "
                             "(full, chain, star, ring, or a JSON file)")
        self.link_db = [[None if a == b else link(a, b) for b in range(n)]
                        for a in range(n)]
        self.topology = name

    def set_links(self, links):
        """{"s1-s3": "off", "s1>s2": -6}: a-b both ways, a>b one way."""
        for key, val in links.items():
            if val is None or (isinstance(val, str)
                               and val.lower() in ("off", "none", "null")):
                db = None
            else:
                db = float(val)
            if ">" in key:
                a, b = key.split(">", 1)
                pairs = [(self._idx(a), self._idx(b))]
            elif "-" in key:
                a, b = key.split("-", 1)
                ia, ib = self._idx(a), self._idx(b)
                pairs = [(ia, ib), (ib, ia)]
            else:
                raise ValueError(f"link {key!r}: use a-b or a>b")
            for ta, rb in pairs:
                if ta == rb:
                    raise ValueError(f"link {key!r}: a station to itself")
                self.link_db[ta][rb] = db
        self.topology = "custom"

    def set_channel(self, name, ch):
        s = self.st[self._idx(name)]
        ch = int(ch)
        if ch != s.channel:
            s.channel = ch
            s.deaf_until = self.n_tick + int(round(
                float(self.cfg["retune_ms"]) * FS / 1000.0 / TICK))

    def apply(self, req):
        """Merge one control request (ctl.sock or a --topology file)."""
        for k in ("snr_db", "fading_hz", "delay_ms", "retune_ms"):
            if k in req:
                self.cfg[k] = float(req[k])
        if "topology" in req:
            self.set_topology(str(req["topology"]))
        if "links" in req:
            self.set_links(req["links"])
        for key in ("channel", "channels"):
            for name, ch in (req.get(key) or {}).items():
                self.set_channel(name, ch)

    def state(self):
        names = [s.name for s in self.st]
        links = {}
        for a in range(len(names)):
            for b in range(len(names)):
                if a != b and self.link_db[a][b] != 0.0:
                    links[f"{names[a]}>{names[b]}"] = (
                        "off" if self.link_db[a][b] is None
                        else self.link_db[a][b])
        out = dict(self.cfg)
        out["topology"] = self.topology
        out["links"] = links            # every pair not at 0 dB
        out["channels"] = {s.name: s.channel for s in self.st}
        return out

    # --- per-tick channel ---------------------------------------------------

    def _channel(self, tx, fader):
        """One direction, one tick: fading + AWGN sized from signal RMS."""
        out = tx.astype(np.float64)
        out *= fader.gains(len(out), float(self.cfg["fading_hz"]))
        return out

    def tick(self):
        cfg_delay = int(float(self.cfg["delay_ms"]) * FS / 1000.0)
        snr = float(self.cfg["snr_db"])
        outs = []
        txing = []
        retuning = [self.n_tick < s.deaf_until for s in self.st]
        self.n_tick += 1
        for i, s in enumerate(self.st):
            if len(s.txq) >= 1:
                take = min(TICK, len(s.txq))
                tx = np.zeros(TICK, dtype=np.int16)
                tx[:take] = s.txq[:take]
                s.txq = s.txq[take:]
                txing.append(take > 0)
                if retuning[i]:   # off frequency: the audio goes nowhere
                    tx = np.zeros(TICK, dtype=np.int16)
            else:
                tx = np.zeros(TICK, dtype=np.int16)
                txing.append(False)
            # propagation delay line: keep a cfg_delay backlog, pop TICK
            # from the front once primed (constant delay thereafter)
            s.delay = np.concatenate([s.delay, self._channel(tx, self.faders[i])])
            outs.append(None)
            if len(s.delay) >= cfg_delay + TICK:
                outs[i] = s.delay[:TICK]
                s.delay = s.delay[TICK:]
                if len(s.delay) > cfg_delay + 4 * TICK:  # delay was reduced
                    s.delay = s.delay[len(s.delay) - cfg_delay - TICK:]
            else:
                outs[i] = np.zeros(TICK)
            # track active-signal RMS for noise sizing
            p = float(np.mean(outs[i] ** 2))
            if p > 1e4:
                s.sig_rms = 0.98 * s.sig_rms + 0.02 * float(np.sqrt(p))

        deliver = []
        for i, s in enumerate(self.st):
            others = [j for j in range(len(self.st)) if j != i]
            # half-duplex: a transmitting (or retuning) station hears only
            # noise; else the sum of every station it can hear on its
            # channel, each at its link gain (the default topology: every
            # other station at 0 dB, so two stations hear just the peer)
            heard = [j for j in others
                     if self.link_db[j][i] is not None
                     and self.st[j].channel == s.channel]
            if txing[i] or retuning[i]:
                sig = np.zeros(TICK)
            else:
                sig = sum(outs[j] if self.link_db[j][i] == 0.0
                          else outs[j] * 10.0 ** (self.link_db[j][i] / 20.0)
                          for j in heard)
            # the noise reference is the nominal level whoever is heard
            peer_rms = max(self.st[j].sig_rms for j in others)
            noise_rms = peer_rms * (10.0 ** (-snr / 20.0))
            noise_rms = max(noise_rms, 20.0)
            rx = sig + noise_rms * self.rng.standard_normal(TICK)
            deliver.append(np.clip(rx, -32768, 32767).astype(np.int16))
        return deliver

    # --- socket plumbing ----------------------------------------------------

    async def station_conn(self, idx, reader, writer):
        s = self.st[idx]
        s.writer = writer
        print(f"[driver] {s.name}: app connected")
        try:
            while True:
                data = await reader.read(65536)
                if not data:
                    break
                chunk = np.frombuffer(data[:len(data) & ~1], dtype="<i2")
                s.txq = np.concatenate([s.txq, chunk])
        except (ConnectionResetError, BrokenPipeError):
            pass
        s.writer = None
        s.txq = np.zeros(0, dtype=np.int16)
        print(f"[driver] {s.name}: app disconnected")

    async def ctl_conn(self, reader, writer):
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                try:
                    req = json.loads(line)
                except json.JSONDecodeError:
                    writer.write(b'{"error": "bad json"}\n')
                    continue
                if not req.get("get"):
                    try:
                        self.apply(req)
                    except (ValueError, TypeError, AttributeError) as e:
                        writer.write((json.dumps({"error": str(e)})
                                      + "\n").encode())
                        await writer.drain()
                        continue
                    print(f"[driver] config: {self.state()}")
                writer.write((json.dumps(self.state()) + "\n").encode())
                await writer.drain()
        except (ConnectionResetError, BrokenPipeError):
            pass

    async def pump(self):
        tick_s = TICK / FS / self.scale
        next_t = time.monotonic()
        loop = asyncio.get_running_loop()
        while True:
            deliver = self.tick()
            for i, s in enumerate(self.st):
                if s.writer is not None:
                    try:
                        s.writer.write(deliver[i].astype("<i2").tobytes())
                    except (ConnectionResetError, BrokenPipeError):
                        s.writer = None
            if self.audio is not None:
                # the blocking write paces the world at the card's clock
                await loop.run_in_executor(None, self._play, deliver)
                continue
            next_t += tick_s
            dt = next_t - time.monotonic()
            if dt > 0:
                await asyncio.sleep(dt)
            else:
                next_t = time.monotonic()  # fell behind; don't burst

    async def run(self):
        self.dir.mkdir(parents=True, exist_ok=True)
        self.servers = []  # keep references: unreferenced asyncio Servers
        for i in range(len(self.st)):   # get GC'd and stop listening
            path = self.dir / f"s{i + 1}.sock"
            path.unlink(missing_ok=True)
            self.servers.append(await asyncio.start_unix_server(
                lambda r, w, i=i: self.station_conn(i, r, w), path=str(path)))
        ctl = self.dir / "ctl.sock"
        ctl.unlink(missing_ok=True)
        self.servers.append(
            await asyncio.start_unix_server(self.ctl_conn, path=str(ctl)))
        socks = ", ".join(f"{s.name}.sock" for s in self.st)
        print(f"[driver] devices ready in {self.dir} "
              f"({socks}, ctl.sock), time_scale={self.scale}, "
              f"topology {self.topology}")
        await self.pump()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="/tmp/ofdmchan")
    ap.add_argument("--time-scale", type=float, default=1.0,
                    help="run the world N times faster than real time")
    ap.add_argument("--audio", action="store_true",
                    help="play the receivers on the speakers "
                         "(L = station 1 RX, R = station 2 RX); forces "
                         "real time -- the sound card paces the channel")
    ap.add_argument("--volume", type=float, default=0.3)
    ap.add_argument("--stations", type=int, default=2,
                    help="station devices (s1..sN); more than 2 needs "
                         "ofdm_console --id N")
    ap.add_argument("--topology", default="full",
                    help="who hears whom: full (default), chain, star, "
                         "ring, or a JSON file of links/channels (see the "
                         "module docstring)")
    args = ap.parse_args()
    if args.stations < 2:
        ap.error("--stations: at least 2")
    if args.audio and args.stations != 2:
        ap.error("--audio plays two receivers (L/R): --stations 2 only")
    if args.audio and args.time_scale != 1.0:
        print("[driver] --audio forces real time; ignoring --time-scale")
        args.time_scale = 1.0
    drv = Driver(args.dir, args.time_scale, audio=args.audio,
                 volume=args.volume, stations=args.stations)
    try:
        if args.topology.endswith(".json"):
            with open(args.topology) as f:
                drv.apply(json.load(f))
        else:
            drv.set_topology(args.topology)
    except (OSError, ValueError, json.JSONDecodeError) as e:
        ap.error(f"--topology: {e}")
    asyncio.run(drv.run())


if __name__ == "__main__":
    main()
