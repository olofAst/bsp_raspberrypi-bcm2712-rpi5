#!/usr/bin/env python3
"""Interactive QNX shell on the Pi 5 over Bluetooth serial (SPP). No root needed.
Usage: btconsole.py [address] [channel]      Leave with Ctrl-]"""
import os, select, socket, sys, termios, tty

addr = sys.argv[1] if len(sys.argv) > 1 else "43:45:C0:00:1F:AC"
chan = int(sys.argv[2]) if len(sys.argv) > 2 else 1

s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
print("Connecting to %s channel %d ..." % (addr, chan))
s.connect((addr, chan))
print("Connected. Ctrl-] to quit.\r")

fd = sys.stdin.fileno()
old = termios.tcgetattr(fd)
try:
    tty.setraw(fd)
    while True:
        r, _, _ = select.select([fd, s], [], [])
        if s in r:
            data = s.recv(4096)
            if not data:
                break
            os.write(sys.stdout.fileno(), data)
        if fd in r:
            data = os.read(fd, 1024)
            if b"\x1d" in data:
                break
            s.send(data.replace(b"\n", b"\r"))
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    s.close()
    print("\nDisconnected.")
