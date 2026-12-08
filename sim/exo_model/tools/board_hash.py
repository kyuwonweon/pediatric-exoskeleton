"""Read-only: list every file on the Portenta with size + sha256 (or crc32), compare to a local copy.
Usage: board_hash.py LOCAL_DIR [PORT]"""
import hashlib, os, sys, time, zlib
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import serial
from usb_logger import enter_raw, leave_raw, find_port

BOARD = r"""
import os
try:
    import hashlib
    H=1
except ImportError:
    H=0
import binascii
def walk(d):
    for e in os.ilistdir(d):
        n=e[0]; p=(d.rstrip('/')+'/'+n)
        if e[1]&0x4000:
            walk(p)
        else:
            f=open(p,'rb')
            if H:
                h=hashlib.sha256()
            c=0; s=0
            while True:
                b=f.read(1024)
                if not b: break
                s+=len(b)
                if H: h.update(b)
                else: c=binascii.crc32(b,c)
            f.close()
            print('F,%s,%d,%s'%(p,s,binascii.hexlify(h.digest()).decode() if H else 'crc%08x'%(c&0xffffffff)))
print('CWD,'+os.getcwd())
walk(os.getcwd())
print('END')
"""
local = sys.argv[1]
port = sys.argv[2] if len(sys.argv) > 2 else find_port()
ser = serial.Serial(port, 115200, timeout=0.1)
enter_raw(ser)
data = BOARD.encode()
for i in range(0, len(data), 256):
    ser.write(data[i:i+256]); time.sleep(0.01)
ser.write(b"\x04")
buf = b""; t = time.time() + 60
while b"END" not in buf and time.time() < t:
    buf += ser.read(ser.in_waiting or 1)
leave_raw(ser); ser.close()
text = buf.decode(errors="replace")
board = {}
cwd = ""
for line in text.splitlines():
    if line.startswith("CWD,"): cwd = line[4:].strip()
    if line.startswith("F,"):
        _, p, s, h = line.strip().split(",", 3)
        q = p[len(cwd):].lstrip("/"); q = q[6:] if q.startswith("flash/") else q; board[q] = (int(s), h)
if not board:
    sys.exit("no file list from board:\n" + text[-1500:])
def lh(path, kind):
    b = open(path, "rb").read()
    return hashlib.sha256(b).hexdigest() if not kind.startswith("crc") else "crc%08x" % (zlib.crc32(b) & 0xffffffff)
locs = {os.path.relpath(os.path.join(r, f), local) for r, _, fs in os.walk(local) for f in fs}
same, diff, only_b = [], [], []
for p, (s, h) in sorted(board.items()):
    if p in locs:
        (same if lh(os.path.join(local, p), h) == h else diff).append((p, s, os.path.getsize(os.path.join(local, p))))
    else:
        only_b.append((p, s))
only_l = sorted(locs - set(board))
print(f"board cwd {cwd}: {len(board)} files, local {len(locs)} files")
print(f"identical: {len(same)}")
print("DIFFERENT:", *[f"  {p}  board {s} B / local {l} B" for p, s, l in diff], sep="\n") if diff else print("different: 0")
print("ONLY ON BOARD:", *[f"  {p} ({s} B)" for p, s in only_b], sep="\n") if only_b else print("only on board: 0")
print("ONLY IN LOCAL COPY:", *[f"  {p}" for p in only_l], sep="\n") if only_l else print("only in local copy: 0")
