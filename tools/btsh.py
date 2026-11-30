#!/usr/bin/env python3
"""Run commands in the QNX shell on the Pi 5 over Bluetooth serial (SPP). No root needed.
Usage: btsh.py [-a address] 'command' ['command' ...]"""
import socket, sys, time
ADDR = "43:45:C0:00:1F:AC"      # the radio's factory default; see BT_ADDR in bt_start.sh
if len(sys.argv) > 2 and sys.argv[1] == "-a":
    ADDR = sys.argv[2]
    del sys.argv[1:3]
s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
s.settimeout(30); s.connect((ADDR, 1)); s.settimeout(1.5)
def rd(quiet=2.0, limit=40):
    out = b''; last = time.time(); t0 = time.time()
    while time.time() - last < quiet and time.time() - t0 < limit:
        try:
            d = s.recv(4096)
            if d: out += d; last = time.time()
        except socket.timeout:
            pass
    return out
rd(1.0)
for c in sys.argv[1:]:
    s.send(c.encode() + b"\r")
    sys.stdout.write(rd().decode(errors='replace').replace('\r', '') + "\n")
s.close()
