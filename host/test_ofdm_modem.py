#!/usr/bin/env python3
"""End-to-end test of the host driver against the real device-side C.

No hardware: cport/build/usb_modem_emu runs the actual usb_modem.c and
usb_proto.c over a pipe, so a passing run exercises both ends of the
protocol as shipped. What it does NOT cover is the USB peripheral driver
itself, which cannot be tested off-target.

    ./host/test_ofdm_modem.py
"""
import os
import struct
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ofdm_modem import (OfdmModem, Parser, encode, decode_status,  # noqa
                        CMD_PING, EVT_STATUS, EVT_DIAG, RSP_PONG,
                        UP_CAP_BEACON, CMD_BEACON,
                        decode_beacon, encode_beacon_set)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EMU = os.path.join(ROOT, "cport", "build", "usb_modem_emu")

npass = nfail = 0


def check(name, ok, detail=""):
    global npass, nfail
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  {detail}" if detail else ""))
    if ok:
        npass += 1
    else:
        nfail += 1


def main():
    global npass, nfail
    if not os.path.exists(EMU):
        print(f"emulator missing: {EMU}\nrun: make -C cport usbemu", file=sys.stderr)
        return 2

    with OfdmModem(emulate=[EMU]) as m:
        info = m.info()
        check("CMD_INFO answered", info is not None)
        if info:
            check("info fields are sane",
                  info["proto_ver"] == 2 and info["n_modes"] == 3
                  and info["sample_rate"] == 12000 and len(info["serial"]) == 24,
                  f"fw {info['fw']} serial {info['serial']}")
            # 24 uppercase hex characters. Not .isupper(): a UID that
            # happens to be all digits has no cased characters at all,
            # which is exactly what this device's is.
            check("serial is the device's unique ID, not a port number",
                  len(info["serial"]) == 24
                  and all(c in "0123456789ABCDEF" for c in info["serial"]))

        check("ping round trip", m.ping(0xCAFEBABE))
        check("a second ping with a different token still matches",
              m.ping(0x00C0FFEE))

        # submit a message; the station accepts it and the queue depth moves
        m.submit(b"HELLO OVER USB", qos=2)
        seen = {}
        for _ in range(8):
            for name, payload in m.events(timeout=0.3):
                seen.setdefault(name, []).append(payload)
        check("status frames arrive unprompted", "status" in seen,
              f"{len(seen.get('status', []))} seen")
        st = seen.get("status", [None])[-1]
        if st:
            check("submitted message shows in a queue depth",
                  sum(st["queues"]) >= 1 or st["pending"],
                  f"queues={st['queues']} pending={st['pending']}")
            x = st.get("xfer")
            # no peer behind the emulator: nothing is ever acknowledged,
            # and the message is either still queued or the one in flight
            check("status reports bulk delivery (counters, progress)",
                  x is not None and x["bulk_acked"] == 0
                  and (st["queues"][2] >= 1
                       or x["tx"] == (0, len(b"HELLO OVER USB"))),
                  f"xfer={x} queues={st['queues']}")

        # station addressing: the board takes an id and a destination,
        # reports both in its status, accepts SUBMIT_TO and lists peers
        if info:
            check("INFO reports the station's message size",
                  info["msg_max"] >= 256 and not info["caps"] & (1 << 5),
                  f"{info}")
        m.config("station_id", 5)
        m.config("peer", 7)
        m.submit(b"TO NINE", qos=1, dst=9)
        st = None
        for _ in range(8):
            for name, payload in m.events(timeout=0.3):
                if name == "status":
                    st = payload
        check("status reports the station id and its destination",
              st is not None and st["station_id"] == 5 and st["dst"] == 7,
              f"{st and (st['station_id'], st['dst'], st['active'])}")
        check("SUBMIT_TO is queued", st is not None
              and (sum(st["queues"]) >= 1 or st["pending"]))
        peers = m.peers()
        check("PEERS answers with the table", isinstance(peers, list)
              and all(0 < e["id"] < 255 for e in peers), f"{peers}")

        # callsign beacon: the emulator holds the identity and the timer
        # (usb_modem.c) but has no transmitter, so it does not advertise
        # UP_CAP_BEACON and refuses a SEND with a reason
        if info:
            check("the emulator does not advertise a beacon transmitter",
                  not info["caps"] & UP_CAP_BEACON)
        logs = []

        def collect():
            for _ in range(6):
                for name, payload in m.events(timeout=0.2):
                    if name == "log":
                        logs.append(payload)
        m.beacon_set("r9feu", "lo88ca")
        m.config("beacon_auto", 1)
        m.config("beacon_every", 900)
        m.t.write(encode(0x03))          # the config query
        collect()
        check("beacon SET is confirmed and the query reports it",
              any(x == "callsign R9FEU qth LO88CA" for x in logs)
              and any("callsign R9FEU  qth LO88CA  beacon_auto 1  "
                      "beacon_every 900  beacon_rung 0" in x for x in logs),
              f"{logs[-2:]}")
        logs.clear()
        m.t.write(encode(CMD_BEACON, bytes([0]) + b"R9_FEU    LO88CA"))
        m.beacon_send()
        collect()
        check("a bad callsign and a SEND without a transmitter are refused",
              any("callsign refused" in x for x in logs)
              and any("no transmitter" in x for x in logs), f"{logs}")

        check("no resyncs on a clean link", m.parser.resyncs == 0,
              f"{m.parser.resyncs}")

    # --- the parser is the part a real bus will stress ---
    p = Parser()
    frames = b"".join(encode(CMD_PING, struct.pack("<I", i)) for i in range(4))
    out = []
    for i in range(len(frames)):          # one byte at a time
        out += p.push(frames[i:i + 1])
    check("host parser reassembles frames split byte by byte",
          len(out) == 4 and p.resyncs == 0)

    p = Parser()
    junk = b"\x00\xff\xa5\x11\x5a\xa5"
    out = p.push(junk + encode(CMD_PING, b"\x01\x02\x03\x04"))
    check("host parser resyncs past garbage and keeps the next frame",
          len(out) == 1 and out[0][0] == CMD_PING and p.resyncs > 0)

    p = Parser()
    out = p.push(b"\xa5\x5a\x86\xff\xff" + encode(CMD_PING, b"\x09\x09\x09\x09"))
    check("host parser rejects an impossible length instead of stalling",
          len(out) == 1 and p.resyncs > 0)

    # one build: a status shorter than its layout is refused, a longer one
    # (a field a later build appended) is read as far as the layout goes
    check("decode_status refuses a short frame, reads a longer one",
          decode_status(bytes(68)) is None
          and decode_status(bytes(73))["msgs"]["inter_dropped"] == 0)

    # bulk delivery: six u16 at 49..60
    raw = bytes(49) + struct.pack("<6H", 65535, 2, 600, 3200, 0, 0) + bytes(8)
    x = decode_status(raw)["xfer"]
    check("decode_status reads bulk delivery",
          x == {"bulk_acked": 65535, "bulk_dropped": 2, "tx": (600, 3200),
                "rx": (0, 0)}, f"{x}")

    # the channel byte (30): None when bit 7 (reported) is clear -- the
    # emulator has no channel to report -- and "busy" is the carrier bit
    st0, st1 = decode_status(bytes(69)), decode_status(
        bytes(30) + bytes([0x80 | 0x04 | 0x01]) + bytes(38))
    check("decode_status reads the channel byte, None when not reported",
          st0["chan"] is None and st0["busy"] is False
          and st1["chan"] == {"carrier": True, "tx": False, "rx": True}
          and st1["busy"] is True, f"{st0['chan']} {st1['chan']}")

    # control / interactive delivery: four u16 at 61..68
    raw = bytes(61) + struct.pack("<4H", 3, 4, 65534, 6)
    m = decode_status(raw)["msgs"]
    check("decode_status reads message delivery",
          m == {"ctl_acked": 3, "ctl_dropped": 4, "inter_acked": 65534,
                "inter_dropped": 6}, f"{m}")

    b = decode_beacon(bytes([0, 0x4D, 0x0C, 15]) + b"UB1ABC    KP50AA")
    check("decode_beacon reads the 20-byte event",
          b == {"rung": 0, "snr_db": 0x0C4D / 256.0, "mode": 15,
                "call": "UB1ABC", "qth": "KP50AA"}, f"{b}")
    check("decode_beacon refuses a short event, maps rung 0xFF to None",
          decode_beacon(b"\x00" * 19) is None
          and decode_beacon(b"\xff" + b"\x00" * 3 + b" " * 16)["rung"]
          is None)
    try:
        encode_beacon_set("ABCDEFGHIJK", "LO88CA")
        too_long = False
    except ValueError:
        too_long = True
    check("encode_beacon_set refuses an 11-character callsign", too_long)

    print(f"\n{npass} passed, {nfail} failed")
    return 1 if nfail else 0


if __name__ == "__main__":
    sys.exit(main())
