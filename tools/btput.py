#!/usr/bin/env python3
"""Copy a file to the Pi 5 over the Bluetooth shell. No root needed.
Usage: btput.py [-a address] local-file remote-path
The file is gzipped and base64 encoded, decoded on the board with toybox, and its
MD5 checksum is compared. About 10 KB/s: fine for a program, not for recordings."""
import base64, gzip, hashlib, socket, sys, time
ADDR = "43:45:C0:00:1F:AC"      # the radio's factory default; see BT_ADDR in bt_start.sh
if len(sys.argv) > 2 and sys.argv[1] == "-a":
    ADDR = sys.argv[2]
    del sys.argv[1:3]
local, remote = sys.argv[1], sys.argv[2]
data = open(local, 'rb').read()
b64 = base64.encodebytes(gzip.compress(data, 9))
s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
s.settimeout(30); s.connect((ADDR, 1)); s.settimeout(1.0)
def rd(quiet=1.5, limit=60):
    out = b''; last = time.time(); t0 = last
    while time.time() - last < quiet and time.time() - t0 < limit:
        try:
            d = s.recv(4096)
            if d: out += d; last = time.time()
        except socket.timeout:
            pass
    return out.decode(errors='replace').replace('\r', '')
rd(1.0)
s.send(b"stty -echo; cat > " + remote.encode() + b".b64; stty echo\r"); time.sleep(1.0); rd(0.5)
t0 = time.time(); lines = b64.split(b"\n")
for i in range(0, len(lines), 20):
    s.send(b"\n".join(lines[i:i + 20]) + b"\n"); time.sleep(0.12)
time.sleep(1.0); s.send(b"\x04"); time.sleep(1.0); rd(1.0)
print("sent %d bytes of base64 in %.0f s" % (len(b64), time.time() - t0))
s.send(("toybox base64 -d %s.b64 | toybox gunzip > %s; chmod +x %s; rm %s.b64; toybox md5sum %s\r"
        % (remote, remote, remote, remote, remote)).encode())
out = rd(3.0)
want = hashlib.md5(data).hexdigest()
print(out.strip().splitlines()[-2] if len(out.strip().splitlines()) > 1 else out)
print("checksum", "OK" if want in out else "MISMATCH (want %s)" % want)
s.close()
