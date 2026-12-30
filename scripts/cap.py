"""cap.py OUT.npy LOG2N [tx: L bw period | off] -- COM7 chirps (or not), COM6 gapless capture, hex dump to .npy"""
import re, sys, time, serial, numpy as np
out, log2n = sys.argv[1], int(sys.argv[2])
tx = sys.argv[3:]
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")

def op(port):
    s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.05; s.dtr = True; s.rts = False; s.open()
    return s

def cmd(s, c, idle=8.0):
    s.reset_input_buffer(); s.write(c.encode() + b"\r")
    buf = bytearray(); last = time.monotonic()
    while True:
        d = s.read(65536)
        if d: buf += d; last = time.monotonic()
        if ansi.sub(b"", bytes(buf[-200:])).endswith(b"lte> "): return ansi.sub(b"", bytes(buf)).decode("latin1")
        if time.monotonic() - last > idle: raise SystemExit("no prompt: " + c + " " + bytes(buf[-300:]).decode("latin1"))

r = op("COM6"); r.write(b"\x03\r"); time.sleep(0.3)
t = op("COM7"); t.write(b"\x03\r"); time.sleep(0.3)
info = {}
if tx and tx[0] != "off":
    L, bw, per = tx[0], tx[1], tx[2]
    print(cmd(t, "tx off").strip().splitlines()[0])
    print(cmd(t, f"chirp {L} {bw}"))
    print(cmd(t, f"period {per}").strip())
    print(cmd(t, "tx on").strip())
    time.sleep(0.5)
try:
    o = cmd(r, f"stream {log2n} 1 3", 20)
    print(o.strip())
finally:
    if tx and tx[0] != "off":
        print(cmd(t, "tx off").strip()); print(cmd(t, "status"))
n = 1 << log2n
t0 = time.monotonic()
r.reset_input_buffer(); r.write(f"hexd 0 {n}\r".encode())
buf = bytearray(); last = time.monotonic()
while True:
    d = r.read(1 << 20)
    if d: buf += d; last = time.monotonic()
    if bytes(buf[-200:]).endswith(b"lte> "): break
    if time.monotonic() - last > 10: raise SystemExit("hexd stalled")
txt = ansi.sub(b"", bytes(buf)).decode("latin1")
iq = np.zeros(n, np.complex64); got = 0
for ln in txt.split("\n"):
    m = re.match(r"\s*H(\d+) ([0-9a-f]+)", ln)
    if not m: continue
    i0, h = int(m.group(1)), m.group(2)
    v = np.frombuffer(bytes.fromhex(h), dtype=np.int8).reshape(-1, 2).astype(np.float32)
    iq[i0:i0 + len(v)] = v[:, 0] + 1j * v[:, 1]; got += len(v)
print(f"dumped {got}/{n} samples in {time.monotonic()-t0:.1f} s")
np.save(out, iq)
