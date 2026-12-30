"""wloop.py LOG SECONDS: cycle COM6 (receive only) through 2760 (2 x LO = 5520), 1840 forced (3 x LO), controls 2735
and 1856 forced, `bpow 500` each, for SECONDS; one line per capture with wall time, metrics and the ping RTT to the
speedtest server, so periods with the user's 5 GHz speedtest can be compared against idle ones."""
import re, sys, time, subprocess, serial
LOG, DUR = sys.argv[1], float(sys.argv[2])
PING_HOST = sys.argv[3] if len(sys.argv) > 3 else "192.168.1.10"  # the speedtest server on the LAN
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
s = serial.Serial(); s.port = "COM6"; s.baudrate = 115200; s.timeout = 0.05; s.dtr = True; s.rts = False; s.open()
lf = open(LOG + ".raw", "a", encoding="utf-8"); out = open(LOG, "a", encoding="utf-8")
def cmd(c, idle=30):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; last = time.monotonic()
    while True:
        d = s.read(4096)
        if d: buf += d; last = time.monotonic()
        if ansi.sub(b"", buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > idle: sys.exit(f"no prompt: {c}: {buf[-500:]!r}")
    t = ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", ""); lf.write(f">>> {c}\n{t}\n"); lf.flush(); return t
def rtt():
    try:
        o = subprocess.run(["ping", "-n", "1", "-w", "300", PING_HOST], capture_output=True, text=True, timeout=2).stdout
        m = re.search(r"time[=<](\d+)ms", o); return int(m.group(1)) if m else -1
    except Exception: return -1
s.write(b"\x03\r"); time.sleep(0.4); s.reset_input_buffer()
CFG = [("2760", ["losplit 0", "freq 2760"]), ("1840", ["losplit 0", "vcohold 1860 17f 9f 1840000"]),
       ("2735", ["losplit 0", "freq 2735"]), ("1856", ["losplit 0", "vcohold 1860 17f 9f 1856000"])]
t_end = time.time() + DUR
out.write("time lo med mean_dB cv o3 o6 bursts p999 rtt\n"); out.flush()
while time.time() < t_end:
    for c, setup in CFG:
        for x in setup: cmd(x)
        t = cmd("bpow 500"); r = rtt()
        g = lambda rx: (re.search(rx, t) or [None, "nan"])[1]
        out.write(f"{time.time():.1f} {c} {g(r'over median (\d+)')} {g(r'mean \S+ \((-?[\d.]+) dB')} {g(r'sd/mean ([\d.]+)')} "
                  f"{g(r'over \+3 dB ([\d.]+)%')} {g(r', \+6 ([\d.]+)%')} {g(r'bursts over \S+ dB: (\d+)')} "
                  f"{g(r'p99.9 (-?[\d.]+)')} {r}\n"); out.flush()
cmd("freq 2450"); print("done")
