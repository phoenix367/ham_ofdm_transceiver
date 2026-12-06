#!/usr/bin/env python3
"""Host driver for the OFDM modem USB device.

Why this exists rather than a serial port: a USB-UART bridge enumerates
as one more /dev/ttyACM* or /dev/ttyUSB* among however many adapters are
plugged in, numbered by enumeration order, so the host has to guess which
one is the modem -- and guesses wrong after a reboot or a re-plug. This
opens the device by IDENTITY instead: vendor and product ID, and a serial
string derived from the STM32's 96-bit unique ID, so two modems on one
machine are always distinguishable.

    from ofdm_modem import OfdmModem
    with OfdmModem() as m:                    # or OfdmModem(serial="24...")
        print(m.info())
        m.submit(b"HELLO", qos=2)
        for ev in m.events(timeout=5):
            print(ev)

Two transports:
  usb    -- pyusb + libusb, the real device
  pipe   -- a subprocess speaking the same wire protocol, which is how
            this is tested without hardware (cport/bench/usb_modem_emu.c)

The framing is implemented once, here, and matches cport/src/usb_proto.c
byte for byte; the emulator runs the actual device-side C, so a passing
round trip exercises both ends of the real protocol.
"""

import argparse
import binascii
import errno
import os
import select
import struct
import subprocess
import sys
import threading
import time
from collections import deque

VID = 0x1209          # pid.codes
PID = 0x0001          # TEST pid -- see cport/src/usb_desc.h
EP_OUT, EP_IN = 0x01, 0x81
# bInterfaceProtocol = the framing version (usb_desc.h). 2: every frame
# ends with a CRC-16 trailer; 1: the firmware before it. Both are spoken
# (_UsbTransport.framing), so the tools work with boards not yet
# reflashed -- they just get no protection from those.
IF_PROTOCOLS = (1, 2)

SYNC = b"\xA5\x5A"
HDR = 5
# UP_MAX_PAYLOAD in cport/src/usb_proto.h -- sized so one whole station
# message (ST_MSG_MAX 3328) plus its qos byte crosses in a single frame.
# It MUST track that header: this constant was left at the protocol's
# original 1024 when the message size grew, and the parser drops any
# frame declaring more as garbage. The device stayed healthy and the
# Python console simply never saw a file part (3185-byte EVT_MESSAGE),
# while encode() refused to send one -- measured, both ends of a
# transfer the C console completed fine.
MAX_PAYLOAD = 3336
# Framing v2's trailer: CRC-16/CCITT-FALSE (binascii.crc_hqx, init 0xFFFF)
# over type, len and payload, little-endian -- the twin of up_crc16. A
# lost USB packet used to CORRUPT a frame (the parser filled the hole
# from the next frames); with it, such a frame is refused and counted.
CRC_LEN = 2

CMD_INFO, CMD_SUBMIT, CMD_CONFIG, CMD_PING, CMD_RESET = 1, 2, 3, 4, 5
CMD_DISCONNECT = 7     # the host program is closing; no payload
# station addressing (UP_CAP_ADDR): submit to a named station, list peers
CMD_SUBMIT_TO, CMD_PEERS = 8, 9
RSP_INFO, EVT_MESSAGE, EVT_STATUS, EVT_DIAG, RSP_PONG, EVT_LOG, EVT_AUDIO = (
    0x81, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87)
# EVT_MSG_FROM (src:u8) rides immediately before the EVT_MESSAGE it names;
# events() folds it into that message as "src"
EVT_MSG_FROM, EVT_PEERS = 0x89, 0x8A
UP_CAP_ADDR = 1 << 5
PEER_ENTRY_LEN = 12
# CALLSIGN BEACON (UP_CAP_BEACON): set the identity (op 0: call[10]
# qth[6], space-padded) or key one beacon now (op 1: rung, 0xFF = the
# beacon_rung key); a heard beacon arrives as EVT_BEACON
CMD_BEACON, EVT_BEACON = 0x0A, 0x8B
BEACON_SET, BEACON_SEND = 0, 1
UP_CAP_BEACON = 1 << 6
BEACON_EVT_LEN = 20

CFG = {"rung_ceiling": 1, "burst_window": 2, "burst_stream": 3,
       "freq_trim_mhz": 4, "audio_tap": 5, "anchor": 6,
       "diag_stream": 7, "win_max": 8, "codecs": 9, "net_key": 10,
       # channel debug mode: impair the board's own transmit output
       # (chanimp.h): AWGN in dB (999 = off), Rayleigh Doppler spread in
       # centi-Hz (0 = off), second-path delay in 0.1 ms (0 = one tap)
       "chan_snr": 12, "chan_fade": 13, "chan_delay": 14,
       # PTT on PB14 (ptt.h): ms of mid-rail after keying, before the
       # frame (the radio's TX attack) and after it; 0 by default
       "ptt_lead": 15, "ptt_tail": 16,
       # receive input: 0 = PA6 (the board-to-board wire, default),
       # 1 = PA0 (a radio's audio through an RC front end)
       "rx_input": 17,
       # radio mic output (DAC1_OUT2, PA5): 0 = mic level (PA3 holds
       # the attenuator in, default), 1 = line level
       "mic_boost": 18,
       # radio mic output digital gain, whole dB, -40..0 (PA5 only)
       "mic_gain": 19,
       # an ACTION: key one 280-2700 Hz test sweep lasting N ms
       "chirp": 20,
       # sends of an unanswered frame before its message is DROPPED
       # (announced by a log line, counted in status "dropped");
       # 0 = unlimited. Default 8.
       "max_tries": 21,
       # the RECEIVE GATE: 1 (default) = a frame starts only where
       # carrier sense saw a carrier, so an idle board ignores noise;
       # 0 = off (an FM carrier too weak to quiet the hiss 8 dB)
       "rx_gate": 22,
       # BROADCAST PTT HOLD: 1 (default) = a broadcast stream keeps the
       # transmitter keyed between its groups; 0 = key every group
       "bc_hold": 23,
       # the test chirp's sweep range, Hz (default 280 -> 2700), read
       # when a `chirp` starts
       "chirp_lo": 24, "chirp_hi": 25,
       # STATION ADDRESSING: this board's id (0 = off, 1..254; changing
       # it starts the link over) and the default destination of a
       # plain submit (0 = none: refused while addressing is on)
       "station_id": 26, "peer": 27,
       # CALLSIGN BEACON timer (cport/src/ident.h): 0 off (only on
       # command, default), 1 while active (every beacon_every s of
       # activity and at its end), 2 every beacon_every s regardless;
       # seconds clamped to 60..86400; the default rung, 0 = EXTREME
       "beacon_auto": 28, "beacon_every": 29, "beacon_rung": 30}

# Voice codecs, as declared in the capability record (station.h CODEC_*).
# The board has no codec of its own -- it moves bytes -- so the program
# on this side of USB is the only thing that can answer "what can you
# play?", and says so with config("codecs", ...). 0 means never said,
# which a sender must not read as "supports none".
CODEC_LSCODEC_25 = 1 << 0     # 250 bit/s, broadcast ptype 3
CODEC_CODEC2_700 = 1 << 1
CODEC_CODEC2_450 = 1 << 2

TYPE_NAME = {RSP_INFO: "info", EVT_MESSAGE: "message", EVT_STATUS: "status",
             EVT_DIAG: "diag", RSP_PONG: "pong", EVT_LOG: "log",
             EVT_AUDIO: "audio", EVT_PEERS: "peers", EVT_BEACON: "beacon"}


def decode_beacon(p):
    """EVT_BEACON: a callsign beacon heard on the air (usb_proto.h).
    None for a short payload; fields appended later are ignored."""
    if len(p) < BEACON_EVT_LEN:
        return None
    rung, snr_q8, mode = p[0], struct.unpack_from("<h", p, 1)[0], p[3]
    text = lambda b: b.decode("ascii", "replace").strip(" \0")
    return {"rung": None if rung == 0xFF else rung, "snr_db": snr_q8 / 256.0,
            "mode": mode, "call": text(p[4:14]), "qth": text(p[14:20])}


def encode_beacon_set(call, qth):
    """CMD_BEACON op 0. Empty call clears the identity. The board checks
    the characters; this only shapes the payload."""
    c = call.strip().upper().encode("ascii")
    q = qth.strip().upper().encode("ascii")
    if len(c) > 10 or (c and len(q) != 6):
        raise ValueError("callsign 1-10 characters, locator 6 (LO88CA)")
    return encode(CMD_BEACON, bytes([BEACON_SET]) + c.ljust(10)
                  + q.ljust(6))


def decode_peers(p):
    """EVT_PEERS: the station's peer table (cport/src/usb_proto.h)."""
    if not p:
        return []
    n = p[0]
    out = []
    for k in range(n):
        o = 1 + k * PEER_ENTRY_LEN
        if o + PEER_ENTRY_LEN > len(p):
            break
        pid, flags, req, tx = p[o], p[o + 1], p[o + 2], struct.unpack_from("<b", p, o + 3)[0]
        snr_q8, age, n_rx, n_tx = struct.unpack_from("<hHHH", p, o + 4)
        out.append({"id": pid, "active": bool(flags & 1),
                    "record": bool(flags & 2), "req_rung": req,
                    "tx_rung": tx, "snr_db": snr_q8 / 256.0,
                    "heard_age_s": None if age == 0xFFFF else age,
                    "n_rx": n_rx, "n_tx": n_tx})
    return out


def crc16(data, crc=0xFFFF):
    return binascii.crc_hqx(data, crc)


def encode(type_, payload=b""):
    """One framing-v2 frame (with its CRC). For a v1 board the transport
    strips the trailer (to_v1)."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload {len(payload)} > {MAX_PAYLOAD}")
    body = bytes([type_]) + struct.pack("<H", len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


def to_v1(data):
    """v2 frames -> v1: each frame without its trailer (old firmware)."""
    out, off = bytearray(), 0
    while off + HDR <= len(data):
        n = struct.unpack_from("<H", data, off + 3)[0]
        out += data[off:off + HDR + n]
        off += HDR + n + CRC_LEN
    return bytes(out)


class Parser:
    """Byte stream in, whole frames out -- the twin of up_parser_t.

    Bulk transfers preserve boundaries only up to the endpoint size and
    a host read may coalesce several, so frames must be self-delimiting
    rather than assumed to arrive one per read.
    """

    def __init__(self, framing=2):
        self.buf = bytearray()
        self.resyncs = 0
        self.crc_errors = 0     # frames refused for their CRC (framing 2)
        self.framing = framing

    def push(self, data):
        self.buf += data
        out = []
        while True:
            if len(self.buf) >= 1 and self.buf[0] != SYNC[0]:
                del self.buf[0]; self.resyncs += 1; continue
            if len(self.buf) >= 2 and self.buf[1] != SYNC[1]:
                del self.buf[0]; self.resyncs += 1; continue
            if len(self.buf) < HDR:
                return out
            n = struct.unpack_from("<H", self.buf, 3)[0]
            if n > MAX_PAYLOAD:
                del self.buf[0]; self.resyncs += 1; continue
            tail = CRC_LEN if self.framing >= 2 else 0
            if len(self.buf) < HDR + n + tail:
                return out
            if tail and (crc16(bytes(self.buf[2:HDR + n]))
                         != struct.unpack_from("<H", self.buf, HDR + n)[0]):
                # a corrupted frame or a false header: drop ONE byte and
                # hunt on, so a real frame inside the span is still found
                self.crc_errors += 1
                del self.buf[0]; self.resyncs += 1; continue
            out.append((self.buf[2], bytes(self.buf[HDR:HDR + n])))
            del self.buf[:HDR + n + tail]


def decode_info(p):
    if len(p) < 24:
        return None
    ver, nmodes, fw = p[0], p[1], struct.unpack_from("<H", p, 2)[0]
    uid = p[4:16]
    caps, rate = struct.unpack_from("<II", p, 16)
    # msg_max: the station's ST_MSG_MAX; an older firmware omits it
    msg_max = struct.unpack_from("<H", p, 24)[0] if len(p) >= 26 else 256
    return {"proto_ver": ver, "n_modes": nmodes,
            "fw": f"{fw >> 8}.{fw & 0xFF}",
            "serial": uid.hex().upper(), "caps": caps, "sample_rate": rate,
            "msg_max": msg_max or 256}


def decode_audio(p):
    """EVT_AUDIO (receive audio tap, `config audio_tap N`): the tick of
    the first sample (12 kHz board ticks since boot), the decimation N,
    the samples the tap LOST since the previous frame, and the int16
    samples, spaced N ticks apart (cport/src/audtap.h)."""
    if len(p) < 8 or (len(p) - 8) % 2:
        return None
    tick, n, _res, lost = struct.unpack_from("<IBBH", p, 0)
    return {"tick": tick, "decim": n, "lost": lost,
            "samples": p[8:]}           # int16le; numpy.frombuffer(..., "<i2")


def decode_status(p):
    if len(p) < 32:
        return None
    rung, snr_q8, tx, rx, to, rt = struct.unpack_from("<iiIIII", p, 0)
    qc, qi, qb = struct.unpack_from("<HHH", p, 24)
    d = {"rung": rung, "snr_db": snr_q8 / 256.0, "tx": tx, "rx": rx,
         "timeouts": to, "retransmissions": rt,
         "queues": (qc, qi, qb),
         # byte 30, the channel (usb_proto.h UP_CHAN_*): "busy" stays the
         # carrier bit; "chan" is None from a firmware that does not
         # report it (bit 7 clear -- the byte was always 0 before)
         "busy": bool(p[30] & 0x01),
         "chan": ({"carrier": bool(p[30] & 0x01), "tx": bool(p[30] & 0x02),
                   "rx": bool(p[30] & 0x04)} if p[30] & 0x80 else None),
         "pending": bool(p[31]),
         # the peer's declared capabilities (capability handshake):
         # peer_state 0 unknown, 1 legacy, 2 held, 3 held + confirmed
         "peer_state": 0, "peer_caps": 0, "peer_msg_max": 0,
         "peer_win_max": 0,
         # free bytes in the board's broadcast source buffer -- the
         # chunk-pacing signal a broadcastfile feeds against. It was
         # never decoded here, so board_console.py's pacing loop read
         # a default of 0 and the command fed nothing, forever.
         "bc_free": 0,
         # die temperature in C, or None when the board has no reading
         # (older firmware, emulator, a part whose calibration words
         # did not check out). None, not a number: 0 is a plausible
         # temperature and must not stand in for "no sensor".
         "temp_c": None, "rung_now": None, "peer_codecs": 0,
         # messages abandoned at the retransmission limit; 0 from a
         # firmware that predates the limit (it never dropped one)
         "dropped": 0}
    if len(p) >= 40:
        d["peer_state"], d["peer_caps"] = p[32], p[33]
        d["peer_msg_max"] = struct.unpack_from("<H", p, 34)[0]
        d["peer_win_max"] = p[36]
        d["peer_max_rung1"] = p[37]
        d["bc_free"] = struct.unpack_from("<H", p, 38)[0]
    if len(p) >= 42:
        q8 = struct.unpack_from("<h", p, 40)[0]
        d["temp_c"] = None if q8 == -32768 else q8 / 256.0
    if len(p) >= 44:
        # what the PEER declared it can decode (station.h CODEC_*).
        # 0 = never said, which is not "supports none".
        d["peer_codecs"] = p[43]
    if len(p) >= 46:
        d["dropped"] = struct.unpack_from("<H", p, 44)[0]
    # station addressing: this board's id, its default destination (whose
    # record the peer_* fields describe) and the station it is talking to
    # now; 0 when off or from an older firmware
    d["station_id"] = p[46] if len(p) >= 49 else 0
    d["dst"] = p[47] if len(p) >= 49 else 0
    d["active"] = p[48] if len(p) >= 49 else 0
    # bulk delivery (usb_proto.h): None from a firmware that predates it.
    # acked/dropped WRAP at 2^16 -- take differences mod 65536. tx/rx are
    # (bytes done, length) of the bulk message being sent / received;
    # length 0 = none (rx: or a stop-and-wait transfer, which has none).
    d["xfer"] = None
    if len(p) >= 61:
        a, dr, td, tl, rd, rl = struct.unpack_from("<6H", p, 49)
        d["xfer"] = {"bulk_acked": a, "bulk_dropped": dr,
                     "tx": (td, tl), "rx": (rd, rl)}
    # control / interactive delivery, the bulk pair's twins (wrapping
    # u16): None from a firmware that predates them
    d["msgs"] = None
    if len(p) >= 69:
        ca, cd, ia, idr = struct.unpack_from("<4H", p, 61)
        d["msgs"] = {"ctl_acked": ca, "ctl_dropped": cd,
                     "inter_acked": ia, "inter_dropped": idr}
    if len(p) >= 43:
        # the rung the NEXT frame would use, as opposed to "rung" above
        # which is the last one transmitted. -1 = none yet; None here
        # means the firmware predates the field.
        d["rung_now"] = struct.unpack_from("<b", p, 42)[0]
    return d


class _PipeTransport:
    """The emulator, or any process speaking the protocol on stdio."""

    def __init__(self, argv):
        self.p = subprocess.Popen(argv, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE)
        self.desc = f"pipe:{' '.join(argv)}"

    def write(self, data):
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def read(self, timeout):
        # select first: read1() on a pipe blocks forever when the device
        # has nothing to say, and a device with nothing to say is the
        # normal case for an event stream
        r, _, _ = select.select([self.p.stdout], [], [], timeout)
        return self.p.stdout.read1(4096) if r else b""

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=2)
        except Exception:
            self.p.kill()


# The device can stop servicing USB for as long as its worst blocking
# receive burst -- 2283 ms measured on the part, the end-of-frame commit
# that sizes the capture FIFO. A write timeout below that turns a healthy
# board that happens to be mid-decode into a hard error: at 1000 ms it
# killed the console out of its once-a-second heartbeat, with a traceback,
# mid-transfer. pyusb cannot report how much of a timed-out transfer
# reached the device, so there is no safe retry at this layer -- a repeat
# of a partial frame would desync the device's parser. The fix is a
# timeout that clears the stall.
WRITE_TIMEOUT_MS = 5000

# READING NEVER CANCELS A TRANSFER THAT MAY HOLD DATA (modem-protocol.md
# §4.2; the C twin is demoapp/usb_host.c). The old read() was one 4096-byte
# transfer with the CALLER's timeout (0.05-0.2 s in the bridges and the
# consoles). The board stalls up to 2.3 s mid-frame inside a decode, so
# such a read regularly timed out holding packets, and pyusb raises on a
# timeout and DISCARDS what was transferred -- on top of the host
# controller losing packets on the cancel, which is what corrupted a file
# part in the C console (128 bytes gone at a packet boundary). The
# framing has no checksum: lost bytes do not drop a frame, the parser
# fills the hole from the next frames and delivers it corrupted.
#
# So a reader thread reads ONE PACKET per transfer with a timeout longer
# than any healthy silence (the board pushes status every 0.5 s and
# stalls at most 2.3 s): in normal operation no read ever times out, and
# when one does nothing was in flight. read(timeout) waits on the queue,
# never on the bus. Past RX_QUEUE_MAX unread bytes the thread stops
# reading, so the backlog waits in the device (USB flow control) rather
# than being dropped here. OFDM_USB_SYNC_READ=1 restores the old reader,
# for an A/B only (host/usb_soak.py).
READER_TIMEOUT_MS = 3000
RX_QUEUE_MAX = 16 << 20

try:                       # pyusb is optional -- the emulator needs none
    from usb.core import USBTimeoutError
except ImportError:        # pragma: no cover - exercised without pyusb
    class USBTimeoutError(Exception):
        pass


def _if_protocol(dev):
    """interface 0 alt 0's bInterfaceProtocol, or -1 if unreadable"""
    try:
        cfg = dev.get_active_configuration()
    except Exception:
        try:
            cfg = dev[0]
        except Exception:
            return -1
    try:
        return cfg[(0, 0)].bInterfaceProtocol
    except Exception:
        return -1


def _read_serial(dev, get_string=None, tries=10, delay=0.3):
    """The device's serial string, or None -- retried, and un-poisoned.

    Two failure modes, both measured on the two-board stand:

    The string is a CONTROL transfer, and one issued while the device is
    pushing bulk transiently fails; these boards push status at 2 Hz
    forever, so there is always traffic. One failure is not "no board":
    3 opens in 12 raised ValueError("no langid"), an error that reads
    like a permission problem and is not. usb_host.c has retried this
    since the first two-board session; this side did not, and let the
    exception out of a list comprehension.

    And pyusb CACHES a failed langid fetch as (), after which get_string
    raises immediately, forever, on that device object -- so a retry
    that does not clear the cache can never succeed, which is why a
    first version still failed the first open in twelve. `_langids` is
    the attribute the public langids property reads; there is no public
    way to reset it.

    The budget outlasts the board's worst blocking decode: 2283 ms
    measured on the part, the same figure that sizes the write timeout.
    """
    if get_string is None:
        import usb.util
        get_string = usb.util.get_string
    for attempt in range(tries):
        try:
            return get_string(dev, dev.iSerialNumber)
        except Exception:
            dev._langids = None
            if attempt + 1 < tries:
                time.sleep(delay)
    return None


class _UsbTransport:
    def __init__(self, serial=None):
        # imported late: only this path needs it, so the emulator and the
        # framing helpers work without pyusb. A missing pyusb is an
        # install problem, not a bug -- say so instead of unwinding a
        # ModuleNotFoundError out of a tool the user just started.
        try:
            import usb.core, usb.util
        except ImportError:
            raise RuntimeError(
                "pyusb is not installed in this interpreter. It is in "
                "requirements.txt:\n"
                "    ./venv/bin/pip install -r requirements.txt\n"
                "or run against the hardware-free emulator instead "
                "(--emulate).") from None
        matches = list(usb.core.find(find_all=True, idVendor=VID,
                                     idProduct=PID))
        # bInterfaceProtocol is the framing version on the wire: a
        # device with another value is a stranger on the shared test
        # PID, or a modem whose framing this driver cannot parse.
        # Either is told apart HERE, not by decoding garbage.
        strangers = [d for d in matches
                     if _if_protocol(d) not in IF_PROTOCOLS]
        for d in strangers:
            print(f"skipping 1209:0001 device with interface protocol "
                  f"{_if_protocol(d)} (this driver speaks {IF_PROTOCOLS})",
                  file=sys.stderr)
        matches = [d for d in matches if d not in strangers]
        if not matches:
            raise RuntimeError(
                f"no OFDM modem on the bus ({VID:04x}:{PID:04x}). "
                "Check the cable, and that the udev rule in "
                "host/99-ofdm-modem.rules is installed.")
        if serial:
            seen = [(d, _read_serial(d)) for d in matches]
            matches = [d for d, s in seen if s == serial]
            if not matches:
                mute = sum(1 for _, s in seen if s is None)
                raise RuntimeError(
                    f"no modem with serial {serial}"
                    + (f" ({mute} attached device(s) did not answer the "
                       f"serial-string request even after retries -- "
                       f"unplug and replug, or check the udev rule)"
                       if mute else
                       f" (attached: {[s for _, s in seen]})"))
        if len(matches) > 1:
            have = [_read_serial(d) or "?" for d in matches]
            raise RuntimeError(
                "several modems attached; choose one with --serial "
                "(or serial= from Python). "
                f"Found: {have}")
        self.dev = matches[0]
        self.framing = _if_protocol(self.dev)
        if self.framing < 2:
            print("this board's firmware predates the frame CRC (USB "
                  "framing v1): a lost USB packet corrupts a message "
                  "instead of dropping it -- reflash it", file=sys.stderr)
        try:
            self.dev.set_configuration()
            usb.util.claim_interface(self.dev, 0)
        except usb.core.USBError as e:
            # EBUSY: someone else has the interface -- a console, another
            # bridge, a session that did not exit. That is an ordinary
            # thing to do by accident and deserves a sentence, not a
            # libusb traceback.
            if e.errno == 16:
                raise RuntimeError(
                    "the modem is already claimed by another program "
                    "(a console, another bridge, or a session that did "
                    "not exit). One host program per board.") from None
            raise
        # Recover the OUT endpoint from a previous session that died
        # mid-transfer. Empirically harmless here: three consecutive
        # opens against an armed OUT endpoint all worked.
        try:
            self.dev.clear_halt(EP_OUT)
        except Exception:
            pass              # not halted, or the device disallows it
        # Deliberately NOT clear_halt(EP_IN). The device pushes status
        # unprompted, so EP_IN is usually ARMED with a frame when we
        # open. TinyUSB's usbd_edpt_clear_stall drops its software BUSY
        # flag unconditionally (usbd.c, "long-standing behavior") while
        # the dwc2 dcd_edpt_clear_stall never disarms the hardware --
        # so the next flush re-arms on top of a live transfer and the
        # endpoint wedges after exactly one packet. Measured twice:
        # first open works only if the device stayed quiet, every later
        # open fails, isr_count climbs into the tens of millions on a
        # level-triggered TX-FIFO-empty interrupt. Consuming the armed
        # transfer through the normal path is the safe recovery.
        self.serial = usb.util.get_string(self.dev, self.dev.iSerialNumber)
        self.desc = f"usb:{VID:04x}:{PID:04x}/{self.serial}"
        self.stale = self._drain()
        self.sync_read = bool(os.environ.get("OFDM_USB_SYNC_READ"))
        if not self.sync_read:
            self._start_reader(self._max_packet())

    def _max_packet(self):
        """EP_IN's wMaxPacketSize (64 at full speed), or 64"""
        try:
            import usb.util
            intf = self.dev.get_active_configuration()[(0, 0)]
            ep = usb.util.find_descriptor(intf, bEndpointAddress=EP_IN)
            if ep is not None and 0 < ep.wMaxPacketSize <= 512:
                return ep.wMaxPacketSize
        except Exception:
            pass
        return 64

    def _start_reader(self, mps):
        self.mps = mps
        self._rxq = deque()
        self._rxq_bytes = 0
        self._rx_err = None
        self._rx_stop = False
        self._cv = threading.Condition()
        self._reader = threading.Thread(target=self._read_loop,
                                        name="usb-rx", daemon=True)
        self._reader.start()

    def _read_loop(self):
        while True:
            with self._cv:
                while (self._rxq_bytes > RX_QUEUE_MAX
                       and not self._rx_stop):
                    self._cv.wait(0.5)      # backpressure, never a drop
                if self._rx_stop:
                    return
            try:
                data = bytes(self.dev.read(EP_IN, self.mps,
                                           timeout=READER_TIMEOUT_MS))
            except USBTimeoutError:
                continue                    # nothing was in flight
            except Exception as e:          # noqa: BLE001 -- handed over
                if getattr(e, "errno", None) == errno.ETIMEDOUT:
                    continue
                with self._cv:
                    if not self._rx_stop:
                        self._rx_err = e    # read() raises it, after the
                    self._cv.notify_all()   # data that came before it
                return
            if data:
                with self._cv:
                    self._rxq.append(data)
                    self._rxq_bytes += len(data)
                    self._cv.notify_all()

    def _drain(self, quiet_s=0.15, max_s=2.0):
        """Read EP_IN until it goes quiet; returns bytes discarded.

        The device may have been pushing status frames to nobody since
        the last session closed, and whatever is armed comes out here
        rather than colliding with our first command. quiet_s must be
        shorter than the device's status period (0.5 s) or this never
        returns while the device is healthy.
        """
        import usb.core
        t0, n = time.time(), 0
        while time.time() - t0 < max_s:
            try:
                data = bytes(self.dev.read(EP_IN, 4096,
                                           timeout=int(quiet_s * 1000)))
            except usb.core.USBTimeoutError:
                break
            if not data:
                break
            n += len(data)
        return n

    def write(self, data):
        if self.framing < 2:
            data = to_v1(data)          # old firmware: no trailers
        try:
            self.dev.write(EP_OUT, data, timeout=WRITE_TIMEOUT_MS)
            self.write_failed = False
        except Exception:
            self.write_failed = True   # close() then skips the goodbye
            raise

    def read(self, timeout):
        """Whatever has arrived, waiting up to `timeout` s for something;
        b"" when quiet. A device error is raised once the data received
        before it has been handed out."""
        if not self.sync_read:
            with self._cv:
                if not self._rxq and self._rx_err is None and timeout > 0:
                    self._cv.wait(timeout)
                if self._rxq:
                    data = b"".join(self._rxq)
                    self._rxq.clear()
                    self._rxq_bytes = 0
                    self._cv.notify_all()   # releases the backpressure
                    return data
                if self._rx_err is not None:
                    raise self._rx_err
                return b""
        import usb.core
        try:
            # Clamp to >=1 ms: libusb reads timeout=0 as "block forever",
            # and a deadline that has just expired computes to exactly
            # zero. The previous bug hid this one -- the exception
            # escaped before any caller could ask for a zero wait.
            ms = int(timeout * 1000)
            return bytes(self.dev.read(EP_IN, 4096,
                                       timeout=ms if ms > 0 else 1))
        except usb.core.USBTimeoutError:
            # A read timing out is the NORMAL case for an event stream:
            # the device has nothing to say. Caught by TYPE, not by
            # matching the message -- libusb renders it "Operation timed
            # out", which does not contain the substring "timeout", so a
            # text match silently let it escape and killed the session.
            return b""
        except usb.core.USBError as e:
            if e.errno == errno.ETIMEDOUT:
                return b""
            raise

    def close(self):
        import usb.util
        reader = getattr(self, "_reader", None)
        if reader is not None:
            with self._cv:
                self._rx_stop = True
                self._cv.notify_all()
            # the board pushes status every 0.5 s, so the pending one-packet
            # read completes and the thread sees the flag
            reader.join(READER_TIMEOUT_MS / 1000 + 1)
        usb.util.release_interface(self.dev, 0)
        if reader is not None and reader.is_alive():
            reader.join(2)   # the release killed its transfer; do not
                             # free the handle under it
        usb.util.dispose_resources(self.dev)


class OfdmModem:
    def __init__(self, serial=None, emulate=None):
        self.t = _PipeTransport(emulate) if emulate else _UsbTransport(serial)
        # the emulator is built from the same usb_proto.c: framing 2
        self.parser = Parser(framing=getattr(self.t, "framing", 2))
        self.q = deque()
        self.lock = threading.Lock()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()

    def disconnect(self):
        """Tell the board this program is going away, so its "host
        attached" indication drops now rather than HOST_ALIVE_MS after
        the last ping."""
        self.t.write(encode(CMD_DISCONNECT))

    def close(self, notify=True):
        """Release the device. `notify` sends CMD_DISCONNECT first --
        the default, because every clean exit should -- unless the last
        write already timed out: a board that is not reading its OUT
        endpoint would only make the goodbye wait out another timeout."""
        if getattr(self, "_closed", False):
            return
        self._closed = True
        if notify and not getattr(self.t, "write_failed", False):
            try:
                self.disconnect()
            except Exception:          # noqa: BLE001 -- best effort
                pass
        self.t.close()

    # --- plumbing ---
    def _pump(self, timeout):
        data = self.t.read(timeout)
        if data:
            for f in self.parser.push(data):
                self.q.append(f)

    def _await(self, want, timeout):
        end = time.time() + timeout
        while time.time() < end:
            for i, (t, p) in enumerate(self.q):
                if t == want:
                    del self.q[i]
                    return p
            self._pump(min(0.25, max(0.0, end - time.time())))
        return None

    # --- API ---
    def info(self, timeout=2.0):
        self.t.write(encode(CMD_INFO))
        p = self._await(RSP_INFO, timeout)
        return decode_info(p) if p else None

    def ping(self, token=0xDEADBEEF, timeout=2.0):
        self.t.write(encode(CMD_PING, struct.pack("<I", token)))
        p = self._await(RSP_PONG, timeout)
        return p is not None and struct.unpack("<I", p)[0] == token

    def submit(self, data, qos=2, dst=None):
        """Queue a message. With dst (1..254, addressing on) it goes to
        that station; without, to the board's default destination."""
        if dst:
            self.t.write(encode(CMD_SUBMIT_TO, bytes([dst, qos]) + data))
        else:
            self.t.write(encode(CMD_SUBMIT, bytes([qos]) + data))

    def peers(self, timeout=2.0):
        """The board's peer table (addressing), or None on no answer."""
        self.t.write(encode(CMD_PEERS))
        p = self._await(EVT_PEERS, timeout)
        return decode_peers(p) if p is not None else None

    def config(self, key, value):
        self.t.write(encode(CMD_CONFIG,
                            bytes([CFG[key]]) + struct.pack("<i", value)))

    def beacon_set(self, call, qth=""):
        """Set the callsign beacon's identity (RAM only: set it again on
        every attach). call "" clears it. The board answers with a log
        line: "callsign CALL qth QTH" or a refusal."""
        self.t.write(encode_beacon_set(call, qth))

    def beacon_send(self, rung=None):
        """Key one callsign beacon now, at `rung` (None = the board's
        beacon_rung, EXTREME unless changed)."""
        r = 0xFF if rung is None else int(rung)
        self.t.write(encode(CMD_BEACON, bytes([BEACON_SEND, r])))

    def reset(self):
        self.t.write(encode(CMD_RESET))

    def events(self, timeout=1.0, poke=True):
        """Yield (name, payload) for whatever has arrived.

        `poke` sends a ping first. The real device pushes to its IN
        endpoint on its own schedule, but a pipe-backed emulator only
        runs when the host writes, so without this the emulator never
        gets an opportunity to stage anything.
        """
        if poke:
            self.t.write(encode(CMD_PING, struct.pack("<I", 0)))
        self._pump(timeout)
        while self.q:
            t, p = self.q.popleft()
            name = TYPE_NAME.get(t, f"0x{t:02x}")
            if t == EVT_MSG_FROM:
                # the board pushes it together with the message it names
                self._next_src = p[0] if p else 0
                continue
            if t == EVT_STATUS:
                yield name, decode_status(p)
            elif t == EVT_MESSAGE:
                yield name, {"qos": p[0], "data": p[1:],
                             "src": getattr(self, "_next_src", 0)}
                self._next_src = 0
            elif t == EVT_PEERS:
                yield name, decode_peers(p)
            elif t == EVT_BEACON:
                b = decode_beacon(p)
                if b is not None:
                    yield name, b
            elif t == EVT_DIAG:
                ev = p[0]
                a, b, c, d, ms = struct.unpack_from("<iiiiI", p, 1)
                yield name, {"ev": ev, "a": a, "b": b, "c": c, "d": d,
                             "t_ms": ms}
            elif t == EVT_LOG:
                yield name, p.decode("utf-8", "replace")
            elif t == EVT_AUDIO:
                a = decode_audio(p)
                if a is not None:
                    yield name, a
            else:
                yield name, p


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--emulate", metavar="CMD",
                    help="run CMD as the device instead of opening USB")
    ap.add_argument("--serial", help="pick one modem by serial number")
    ap.add_argument("--send", help="submit a message, then listen")
    ap.add_argument("--listen", type=float, default=1.0)
    args = ap.parse_args()

    emu = args.emulate.split() if args.emulate else None
    with OfdmModem(serial=args.serial, emulate=emu) as m:
        print(f"transport: {m.t.desc}")
        if getattr(m.t, "stale", 0):
            print(f"drained   {m.t.stale} stale bytes left by a previous session")
        info = m.info()
        if not info:
            print("no response to CMD_INFO", file=sys.stderr)
            return 1
        print(f"modem     proto v{info['proto_ver']} fw {info['fw']} "
              f"{info['n_modes']} modes @{info['sample_rate']} Hz")
        print(f"serial    {info['serial']}")
        print(f"ping      {'ok' if m.ping() else 'NO REPLY'}")
        if args.send:
            m.submit(args.send.encode())
            print(f"submitted {len(args.send)} bytes")
        for name, payload in m.events(timeout=args.listen):
            print(f"  {name:8s} {payload}")
        print(f"resyncs   {m.parser.resyncs} (0 on a healthy link)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
