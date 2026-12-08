#!/usr/bin/env python3
"""Host-library tests -- no hardware.

    ./test_modem.py

Covers the device-selection path, which is where the two intermittent
"cannot find the board" failures came from: a control transfer that
transiently fails while the board is pushing, and pyusb caching that
failure so every later attempt fails instantly.
"""
import os
import sys
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ofdm_modem  # noqa: E402
from ofdm_modem import (_read_serial, Parser, encode, MAX_PAYLOAD,  # noqa: E402
                        OfdmModem, CMD_DISCONNECT, _UsbTransport,
                        USBTimeoutError, READER_TIMEOUT_MS, EP_IN, crc16,
                        HDR, EVT_STATUS, EVT_MESSAGE, EVT_MSG_FROM)

PASS = FAIL = 0


def check(name, ok):
    global PASS, FAIL
    print(f"[{'PASS' if ok else 'FAIL'}] {name}")
    if ok:
        PASS += 1
    else:
        FAIL += 1


class FakeDev:
    """Enough of a pyusb device to exercise the langid cache."""

    def __init__(self):
        self.iSerialNumber = 3
        self._langids = None


def poisoning_get_string(fail_times):
    """Mimics pyusb: a failed fetch leaves _langids = (), and while it is
    set every call raises immediately -- no traffic, no chance."""
    state = {"left": fail_times}

    def get_string(dev, index):
        if dev._langids == ():
            raise ValueError("The device has no langid")
        if state["left"] > 0:
            state["left"] -= 1
            dev._langids = ()          # what pyusb leaves behind
            raise ValueError("The device has no langid")
        return "240041000551333438363436"
    return get_string


def test_serial_read():
    d = FakeDev()
    got = _read_serial(d, poisoning_get_string(1), tries=4, delay=0)
    check("a first-touch failure is retried, not believed",
          got == "240041000551333438363436")

    d = FakeDev()
    got = _read_serial(d, poisoning_get_string(3), tries=4, delay=0)
    check("and repeated failures are still recovered inside the budget",
          got == "240041000551333438363436")

    # the point of the fix: without clearing the cache, a retry is a
    # no-op, so this must fail if the un-poisoning is ever removed
    d = FakeDev()
    gs = poisoning_get_string(1)
    d._langids = ()
    check("a poisoned cache alone makes get_string fail",
          _read_serial(d, gs, tries=1, delay=0) is None)

    d = FakeDev()
    got = _read_serial(d, poisoning_get_string(99), tries=3, delay=0)
    check("a device that never answers returns None, it does not raise",
          got is None)

    d = FakeDev()
    calls = {"n": 0}

    def counting(dev, index):
        calls["n"] += 1
        raise ValueError("nope")
    _read_serial(d, counting, tries=5, delay=0)
    check("the retry budget is honoured exactly", calls["n"] == 5)


def test_framing():
    """The frame cap must track the device's UP_MAX_PAYLOAD (3336): it
    was left at the protocol's original 1024 while messages grew, and
    the parser silently dropped every file part."""
    check("MAX_PAYLOAD matches UP_MAX_PAYLOAD", MAX_PAYLOAD == 3336)
    big = bytes(range(256)) * 13                      # 3328 B, a full message
    p = Parser()
    frames = p.push(encode(0x82, big))
    check("a full-size message frames and parses back",
          frames == [(0x82, big)] and p.resyncs == 0)


class RecordingTransport:
    def __init__(self, fail=False):
        self.writes, self.closed, self.write_failed = [], False, fail

    def write(self, data):
        self.writes.append(bytes(data))

    def read(self, timeout):
        return b""

    def close(self):
        self.closed = True


def test_disconnect():
    """A clean close tells the board goodbye (CMD_DISCONNECT, 0x07,
    empty) exactly once; a close after a failed write does not, since
    the board is not reading and the frame would only wait out another
    timeout."""
    m = OfdmModem.__new__(OfdmModem)
    m.t = RecordingTransport()
    m.close()
    m.close()
    check("close() sends one CMD_DISCONNECT and releases the device",
          m.t.writes == [encode(CMD_DISCONNECT)] and m.t.closed)
    check("the goodbye frame is the 7-byte empty 0x07 (CRC 0x490C)",
          encode(CMD_DISCONNECT) == b"\xa5\x5a\x07\x00\x00\x0c\x49")
    m = OfdmModem.__new__(OfdmModem)
    m.t = RecordingTransport(fail=True)
    m.close()
    check("a board that stopped taking writes gets no goodbye",
          m.t.writes == [] and m.t.closed)
    m = OfdmModem.__new__(OfdmModem)
    m.t = RecordingTransport()
    m.close(notify=False)
    check("close(notify=False) is silent", m.t.writes == [] and m.t.closed)


class ScriptDev:
    """A pyusb device whose EP_IN plays a script: bytes, "timeout", or an
    exception; then silence (timeouts)."""

    def __init__(self, script):
        self.script = deque(script)
        self.reads = []

    def read(self, ep, size, timeout):
        self.reads.append((ep, size, timeout))
        if not self.script:
            time.sleep(0.005)
            raise USBTimeoutError("timeout")
        item = self.script.popleft()
        if isinstance(item, Exception):
            raise item
        if item == "timeout":
            raise USBTimeoutError("timeout")
        return item


def reader(script, mps=64):
    t = _UsbTransport.__new__(_UsbTransport)
    t.dev = ScriptDev(script)
    t.sync_read = False
    t._start_reader(mps)
    return t


def collect(t, n, secs=2.0):
    out, end = b"", time.time() + secs
    while len(out) < n and time.time() < end:
        out += t.read(0.1)
    return out


def stop(t):
    with t._cv:
        t._rx_stop = True
        t._cv.notify_all()
    t._reader.join(1)


def test_reader():
    """The never-cancelling reader (modem-protocol.md §4.2): what a
    timed-out bulk read loses is what corrupted a file part on the
    stand, so the bus is read one packet at a time with a timeout no
    healthy board reaches, and the caller's timeout only waits on the
    queue."""
    a, b, c = bytes(range(64)), bytes(range(64, 128)), b"tail-of-a-frame"
    t = reader([a, "timeout", b, "timeout", "timeout", c])
    got = collect(t, 64 + 64 + len(c))
    check("every byte, in order, across bus timeouts", got == a + b + c)
    check("the bus is read one packet at a time, at the long timeout",
          all(r == (EP_IN, 64, READER_TIMEOUT_MS) for r in t.dev.reads))
    q0 = time.time()
    quiet = t.read(0.05)
    check("a caller's short timeout returns b'' when quiet",
          quiet == b"" and time.time() - q0 < 0.5)
    stop(t)

    err = OSError(19, "No such device")
    t = reader([a, err])
    first = collect(t, 64)
    try:
        t.read(0.5)
        raised = False
    except OSError as e:
        raised = e.errno == 19
    check("a device error is raised after the data that preceded it",
          first == a and raised)

    old = ofdm_modem.RX_QUEUE_MAX
    ofdm_modem.RX_QUEUE_MAX = 200
    try:
        t = reader([bytes([k]) * 64 for k in range(20)])
        time.sleep(0.3)
        held = len(t.dev.reads)
        time.sleep(0.3)
        stalled = len(t.dev.reads) == held
        got = collect(t, 20 * 64, secs=5.0)
        check("past the queue cap the reader stops reading and drops "
              "nothing", stalled and held < 20
              and got == b"".join(bytes([k]) * 64 for k in range(20)))
        stop(t)
    finally:
        ofdm_modem.RX_QUEUE_MAX = old


def test_crc():
    """The framing's CRC-16 trailer (usb_proto.h) turns a frame that lost
    bytes on the way from CORRUPTED into REFUSED. The goodbye bytes are
    pinned in cport/tests/test_usb.c as well: both languages, one wire."""
    check("CRC-16/CCITT-FALSE check value: 123456789 -> 0x29B1",
          crc16(b"123456789") == 0x29B1)
    a = bytearray(encode(0x85, b"corrupt me"))
    a[HDR + 3] ^= 0x10
    p = Parser()
    out = p.push(bytes(a) + encode(0x81, b"ok"))
    check("a corrupted frame is refused and counted; the next arrives",
          out == [(0x81, b"ok")] and p.crc_errors == 1)

    # THE FIELD FAILURE: 128 bytes (two 64-byte packets) lost at frame
    # offset 64 of a 2172-byte file part, between status frames
    msg = bytes((i * 131 + 7) & 0xFF for i in range(2172))
    st = bytes(49)
    frames = [encode(EVT_STATUS, st), encode(EVT_MESSAGE, msg)] + \
        [encode(EVT_STATUS, st)] * 4
    def holed(fr):
        s = b"".join(fr)
        at = len(fr[0]) + 64
        return s[:at] + s[at + 128:]
    p = Parser()
    out = p.push(holed(frames))
    check("the holed file part is dropped, all 5 status frames arrive",
          [t for t, _ in out] == [EVT_STATUS] * 5 and p.crc_errors >= 1)

    class WriteDev:
        def __init__(self):
            self.out = []

        def write(self, ep, data, timeout):
            self.out.append(bytes(data))
    frames = encode(0x85, b"hello") + encode(0x81, b"ok")
    t = _UsbTransport.__new__(_UsbTransport)
    t.dev = WriteDev()
    t.write(frames)
    check("the transport writes the frames as encoded, trailers and all",
          t.dev.out == [frames])


def test_msg_from():
    """EVT_MSG_FROM (src, call[10], qth[6]) names the sender; events()
    folds it into the message, and only into that one. A blank callsign
    (a sender that declared none) gives the id alone."""
    m = OfdmModem.__new__(OfdmModem)
    m.t = RecordingTransport()
    m.q = deque([(EVT_MSG_FROM, bytes([2]) + b"R9FEU     LO88CA"),
                 (EVT_MESSAGE, b"\x02hi"),
                 (EVT_MSG_FROM, bytes([3]) + b" " * 16),
                 (EVT_MESSAGE, b"\x02yo"),
                 (EVT_MESSAGE, b"\x02plain")])
    got = [p for k, p in m.events(timeout=0, poke=False) if k == "message"]
    check("a declared callsign rides with its message",
          got[0]["src"] == 2 and got[0].get("call") == "R9FEU"
          and got[0].get("qth") == "LO88CA" and got[0]["data"] == b"hi")
    check("an id-only event names no callsign, and nothing leaks forward",
          got[1]["src"] == 3 and "call" not in got[1]
          and got[2]["src"] == 0 and "call" not in got[2])


def main():
    test_serial_read()
    test_framing()
    test_disconnect()
    test_reader()
    test_crc()
    test_msg_from()
    print(f"\n{PASS} passed, {FAIL} failed")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
