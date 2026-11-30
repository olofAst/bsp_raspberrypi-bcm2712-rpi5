#!/usr/bin/env python3
"""Interactive terminal on a Raspberry Pi 5 over Bluetooth serial (SPP). No root needed.
Usage: btconsole.py [address] [channel]      Leave with Ctrl-]

Works with the QNX BSP's btstack-spp shell (the default address below) and with
the Ubuntu recorder image's bt-serial service (login prompt).

Finding the address of a Pi:
    hcitool scan                  lists the devices in range: address and name.
                                  The Ubuntu recorders are named rpi5-recorder-XXXX,
                                  XXXX being the last four digits of the address;
                                  the QNX board is "QNX Raspberry Pi 5".
    hcitool scan | grep rpi5      only the recorders
The Ubuntu image also writes it to bluetooth-address.txt in the root of every
USB drive attached at boot and on the SD card's boot partition (system-boot).

Example:  python3 btconsole.py D8:3A:DD:E1:1E:44"""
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
