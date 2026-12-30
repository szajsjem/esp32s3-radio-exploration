"""vcoedge.py LOG EDGE [CFG...]: VCO edge sweeps with chirp_corr `vcof` on COM6 (receive only).
EDGE lo: calibrate at 2232 MHz direct, force max capacitance, walk the SDM word down until the crystal comb stops
following; hi: calibrate at 2700 MHz, force min capacitance, walk up. Each CFG is "cap r2 [blk reg val]..." (hex);
default is a built-in list. Prints the last locked frequency, the first lost one and the VCO rail estimate."""
import re, sys, time, serial, statistics
LOG, EDGE = sys.argv[1], sys.argv[2]
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
s = serial.Serial(); s.port = "COM6"; s.baudrate = 115200; s.timeout = 0.1; s.dtr = True; s.rts = False; s.open()
lf = open(LOG, "a", encoding="utf-8")
def cmd(c, idle=20):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; last = time.monotonic()
    while True:
        d = s.read(4096)
        if d: buf += d; last = time.monotonic()
        if ansi.sub(b"", buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > idle: sys.exit(f"no prompt: {c}: {buf[-500:]!r}")
    t = ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", ""); lf.write(f">>> {c}\n{t}\n"); lf.flush(); return t
s.write(b"\x03\r"); time.sleep(0.4); s.reset_input_buffer()
cmd("losplit 1842"); cmd("vcoext 0")

def sweep(cal, cfg, frm, to, step):
    w = cfg.split(); cap, r2, ex = w[0], w[1], w[2:]
    t = cmd(f"vcof {cal} {cap} {r2} {frm} {to} {step} " + " ".join(ex))
    head = re.search(r"vcof cal.*", t).group(0)
    if ex and "reads" not in head: sys.exit("extras not applied: " + head)
    rows = []
    for m in re.finditer(r"vf (\d+) (\d) (\S+) (\S+) (\S+) (\S+) \|(.*)", t):
        T = int(m.group(1)); a, da, b, db = map(float, m.group(3, 4, 5, 6))
        pk = [float(x) for x in m.group(7).split()]
        lines = [d for o, d in ((a, da), (b, db)) if abs(o) > 60]   # the DC bin always shows LO leakage
        rows.append((T, max(lines) >= 10, pk))
    return head, rows

def edge(rows, down):
    """last locked before the first run of 2 unlocked steps; rail = VCO estimate from the strongest unlocked peaks"""
    last, lost, k = None, None, 0
    for i, (T, ok, pk) in enumerate(rows):
        if ok: last = T; continue
        if i + 1 < len(rows) and not rows[i + 1][1]: lost = T; k = i; break
    if last is None or lost is None: return last, lost, None, 0
    rails = []
    for T, ok, pk in rows[k:k + 6]:
        if ok or not pk: continue
        p = pk[0]                                  # comb line 8000 n = F + p (kHz)  ->  F = 8000 n - p
        n = round((last + p) / 8000); rails.append(8000 * n - p)
    rails = [r for r in rails if abs(r - last) < 6000]
    return last, lost, (statistics.median(rails) if rails else None), len(rails)

EXTRAS = [f"{r} {v}" for r, vals in (("62 8", ("40", "ff")), ("62 0", ("bf", "20")), ("62 3", ("ff", "20")),
                                      ("62 4", ("00", "ff")), ("62 9", ("00", "ff")), ("62 10", ("00", "ff")),
                                      ("62 11", ("ff", "40")), ("63 1", ("ff", "03")), ("63 2", ("fe",))) for v in vals]
LO = ["17f 97", "17f 9f", "17f ff", "17f 1f", "1ff 9f", "1ff ff"] + [f"17f 9f {x}" for x in EXTRAS]
HI = ["000 87", "000 80", "000 00", "000 e0", "000 60"] + [f"000 80 {x}" for x in EXTRAS]
cfgs = sys.argv[3:] or (LO if EDGE == "lo" else HI)
cal, frm, to, step = (2232, 2232000, 2180000, -500) if EDGE == "lo" else (2700, 2700000, 3300000, 2000)
reps = 2
for c in cfgs:
    res = []
    for _ in range(reps):
        head, rows = sweep(cal, c, frm, to, step); res.append(edge(rows, EDGE == "lo"))
    print(f"{c:22s} | " + "  ".join(f"last {a/1000 if a else 0:8.1f} lost {b/1000 if b else 0:8.1f} rail "
                                     + (f"{r/1000:8.2f} ({n})" if r else "   -    ") for a, b, r, n in res)
          + f" | {head.split(': ', 1)[1]}", flush=True)
cmd("losplit 0"); cmd("vcoext 1"); cmd("freq 2450")
