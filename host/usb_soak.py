#!/usr/bin/env python3
"""Measure the board -> host USB stream for losses (Python transport).

    ./venv/bin/python host/usb_soak.py SERIAL [--secs 30] [--decim 1]
                                              [--timeout 0.05]

The twin of demoapp/usb_soak.c: attach, turn the board's receive audio
tap on (a continuous stream of large frames, so most reads land
mid-frame), pull events with the given per-call timeout for --secs, and
report what the frame parser saw. Lost bytes show as RESYNCS and, on
framing-v2 firmware, as CRC ERRORS
(frames refused whole rather than delivered corrupted); a healthy stream
reads 0 and 0.

OFDM_USB_SYNC_READ=1 selects the old reader (one 4096-byte read with the
caller's timeout, whose partial data pyusb discards): the A/B behind
modem-protocol.md §4.2.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ofdm_modem import OfdmModem  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("serial")
    ap.add_argument("--secs", type=float, default=30.0)
    ap.add_argument("--decim", type=int, default=1)
    ap.add_argument("--timeout", type=float, default=0.05,
                    help="per events() call, s (the bridges use 0.05)")
    a = ap.parse_args()
    m = OfdmModem(serial=a.serial)
    counts = {}
    try:
        m.config("audio_tap", a.decim)
        t0, last_ping = time.time(), 0.0
        while time.time() - t0 < a.secs:
            poke = time.time() - last_ping >= 1.0   # the 1 Hz keepalive
            if poke:
                last_ping = time.time()
            for kind, _ in m.events(timeout=a.timeout, poke=poke):
                counts[kind] = counts.get(kind, 0) + 1
        m.config("audio_tap", 0)
    finally:
        m.close()
    reader = ("old (4096 B, caller's timeout)"
              if os.environ.get("OFDM_USB_SYNC_READ") else "queued (thread)")
    print(f"{reader} reader, {a.timeout * 1000:.0f} ms calls, "
          f"{a.secs:.0f} s: frames {dict(sorted(counts.items()))}; "
          f"RESYNCS {m.parser.resyncs}; CRC ERRORS {m.parser.crc_errors} "
          f"(framing v{m.parser.framing})")


if __name__ == "__main__":
    main()
