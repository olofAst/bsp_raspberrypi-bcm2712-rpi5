#!/usr/bin/env python3
"""Run commands on the Pi 5 through qconn (TCP port 8000) over Ethernet.
   qsh.py 'cmd' ['cmd' ...]            run shell commands, print their output
   qsh.py --put local remote           copy a file to the board (binary safe)
   qsh.py --get remote local [bytes]   copy a file from the board, or only its first bytes
Board address: environment RPI5_ADDR, default 192.168.50.100."""
import base64, hashlib, os, socket, sys, time

HOST = os.environ.get("RPI5_ADDR", "192.168.50.100")

def connect():
    s = socket.create_connection((HOST, 8000), timeout=10)
    rd(s, 0.5)
    s.send(b"service launcher\r\n"); rd(s, 0.5)
    return s

def rd(s, quiet=1.0, limit=120.0, until=None):
    out = b''; t0 = last = time.time(); s.settimeout(0.2)
    while time.time() - last < quiet and time.time() - t0 < limit:
        try:
            d = s.recv(65536)
            if not d: break
            out += d; last = time.time()
            if until and until in out: break
        except socket.timeout:
            pass
    return out

def sh(s):
    s.send(b"start/flags run /bin/sh /bin/sh\r\n")
    rd(s, 0.5)

def run(cmds, quiet=1.0, limit=120.0):
    s = connect(); sh(s)
    res = []
    for c in cmds:
        s.send(c.encode() + b"; echo __E''ND__\n")
        out = rd(s, limit, limit, b"__END__").decode(errors='replace').replace('\r', '')
        out = out.split("__END__")[0]
        if "ND__\n" in out: out = out.split("ND__\n", 1)[1]      # drop the echoed command
        res.append(out)
    s.close()
    return res

def put(local, remote):
    data = open(local, 'rb').read()
    s = connect()
    s.send(b"start/flags run /bin/sh /bin/sh\r\n"); rd(s, 0.5)
    # the launcher's shell sits on a pty, which is not 8-bit clean: send base64
    s.send(b"stty -echo 2>/dev/null; echo __G''O__; toybox base64 -d > " + remote.encode() + b"\n")
    rd(s, 1.0, 10, b"__GO__")
    time.sleep(0.3)
    b64 = base64.encodebytes(data)
    s.settimeout(60)                            # a slow link pushes back: wait for it
    for i in range(0, len(b64), 7700):          # whole 77-byte lines, paced for the pty
        s.sendall(b64[i:i + 7700]); time.sleep(0.01)
    time.sleep(0.5)
    s.send(b"\x04")
    time.sleep(0.3)
    s.shutdown(socket.SHUT_WR)
    rd(s, 1.0, 5)
    s.close()
    time.sleep(0.5)
    out = run(["chmod +x " + remote + "; toybox md5sum " + remote])[0]
    ok = hashlib.md5(data).hexdigest() in out
    print("%s: %d bytes, checksum %s" % (remote, len(data), "OK" if ok else "MISMATCH: " + out.strip()))
    return ok

def get(remote, local, limit=None):
    """Copy remote to local through the launcher's pty, as base64."""
    s = connect()
    s.send(b"start/flags run /bin/sh /bin/sh\r\n"); rd(s, 0.5)
    src = ("toybox head -c %d %s" % (limit, remote)) if limit else ("cat " + remote)
    s.send(("stty -echo 2>/dev/null; echo __B''EG__; %s | toybox base64; echo __E''ND__\n" % src).encode())
    out = b''; t0 = last = time.time(); s.settimeout(1.0)
    while b"__END__" not in out[-200:]:
        try:
            d = s.recv(262144)
            if not d: break
            out += d; last = time.time()
        except socket.timeout:
            if time.time() - last > 30:
                print("no data for 30 s, giving up"); break
    s.close()
    text = out.split(b"__BEG__", 1)[-1].rsplit(b"__END__", 1)[0]
    data = base64.b64decode(b"".join(text.split()))
    open(local, "wb").write(data)
    seconds = time.time() - t0
    print("%s: %d bytes in %.0f s (%.0f kB/s)" % (local, len(data), seconds, len(data) / 1000 / max(seconds, 0.1)))
    md5 = hashlib.md5(data).hexdigest()
    check = ("toybox head -c %d %s | toybox md5sum" % (limit, remote)) if limit else ("toybox md5sum " + remote)
    ok = md5 in run([check])[0]
    print("checksum", "OK" if ok else "MISMATCH")
    return ok

if __name__ == "__main__":
    if len(sys.argv) in (4, 5) and sys.argv[1] == "--get":
        sys.exit(0 if get(sys.argv[2], sys.argv[3], int(sys.argv[4]) if len(sys.argv) == 5 else None) else 1)
    if len(sys.argv) == 4 and sys.argv[1] == "--put":
        sys.exit(0 if put(sys.argv[2], sys.argv[3]) else 1)
    for o in run(sys.argv[1:]):
        sys.stdout.write(o)
