#!/usr/bin/env python3
"""Channel configuration CLI for the virtual driver's ctl.sock.

Usage:
  ./chanctl.py                       # print current config
  ./chanctl.py snr_db=-5 fading_hz=0.2 delay_ms=25
  ./chanctl.py topology=chain        # links preset: full, chain, star, ring
  ./chanctl.py links.s1-s3=off 'links.s1>s2=-6' # a-b both ways, a>b one
                                                 # way (quote the >)
  ./chanctl.py channel.s2=1 retune_ms=50        # retune a station's radio

A dotted key sets one entry of a nested setting (links, channel); a value
that is not a number is sent as a string ("off" removes a link).
"""

import json
import socket
import sys

DEFAULT = "/tmp/ofdmchan/ctl.sock"


def value(v):
    try:
        return float(v)
    except ValueError:
        return v


def main():
    args = sys.argv[1:]
    path = DEFAULT
    if args and args[0].startswith("--dir="):
        path = args.pop(0).split("=", 1)[1] + "/ctl.sock"
    req = {}
    for a in args:
        k, v = a.split("=", 1)
        if "." in k:
            top, sub = k.split(".", 1)
            req.setdefault(top, {})[sub] = value(v)
        else:
            req[k] = value(v)
    if not req:
        req = {"get": True}
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect(path)
    s.sendall((json.dumps(req) + "\n").encode())
    reply = s.makefile().readline().strip()
    print(reply)
    if '"error"' in reply:
        sys.exit(1)


if __name__ == "__main__":
    main()
