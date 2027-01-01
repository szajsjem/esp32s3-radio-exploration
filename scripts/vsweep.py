"""vsweep.py LOG CMD...: run chirp_corr commands on RXPORT (direct path: losplit 1842, vcoext 0), log everything."""
import re, sys, time, serial, os
LOG = sys.argv[1]
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
s = serial.Serial(); s.port = os.environ.get("RXPORT", "COM14"); s.baudrate = 115200; s.timeout = 0.1; s.dtr = True; s.rts = False; s.open()
lf = open(LOG, "a", encoding="utf-8")
def cmd(c, idle=30):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; last = time.monotonic()
    while True:
        d = s.read(4096)
        if d: buf += d; last = time.monotonic()
        if ansi.sub(b"", buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > idle: sys.exit(f"no prompt: {c}: {buf[-500:]!r}")
    t = ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", ""); lf.write(f">>> {c}\n{t}\n"); lf.flush(); return t
s.write(b"\x03\r"); time.sleep(0.4); s.reset_input_buffer()
cmd("gain 60"); cmd("losplit 1842"); cmd("vcoext 0")
for c in sys.argv[2:]: cmd(c); print("done:", c, flush=True)
cmd("losplit 0"); cmd("vcoext 1"); cmd("freq 2450")
