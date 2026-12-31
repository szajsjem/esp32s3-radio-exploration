"""lockrange.py LOG F1,F2,.. [extra "blk reg val" ...]: lock range of the vendor-calibrated cap code at each F
(chirp_corr vcof with cap/r2 kept, SDM-only steps outward), crystal comb as the reference. Receive-only, COM6."""
import re, sys, time, serial, json
LOG = sys.argv[1]; FS = [int(x) for x in sys.argv[2].split(",")]; EXTRA = " ".join(sys.argv[3:])
STEP, SPAN = 1000, 48000
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
s = serial.Serial(); s.port = "COM6"; s.baudrate = 115200; s.timeout = 0.1; s.dtr = True; s.rts = False; s.open()
lf = open(LOG, "a")
def cmd(c, idle=30):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; last = time.monotonic()
    while True:
        d = s.read(4096)
        if d: buf += d; last = time.monotonic()
        if ansi.sub(b"", buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > idle: sys.exit(f"no prompt: {c}: {buf[-500:]!r}")
    return ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", "")
s.write(b"\x03\r"); time.sleep(0.4); s.reset_input_buffer()
cmd("losplit 1842"); cmd("vcoext 0")
def sweep(F, to, step):
    t = cmd(f"vcof {F} -1 -1 {F*1000} {to} {step} {EXTRA}".strip(), 60)
    head = re.search(r"vcof cal.*", t).group(0)
    rows = []
    for m in re.finditer(r"vf (\d+) (\d) (\S+) (\S+) (\S+) (\S+) \|(.*)", t):
        T = int(m.group(1)); a, da, b, db = map(float, m.group(3, 4, 5, 6))
        lines = [d for o, d in ((a, da), (b, db)) if abs(o) > 60]
        rows.append((T, max(lines) if lines else -99))
    return head, rows
def edge(rows):
    last = None
    for i, (T, db) in enumerate(rows):
        if db >= 10: last = T; continue
        if i + 1 < len(rows) and rows[i + 1][1] < 10: return last, T
    return last, None
for F in FS:
    hd, dn = sweep(F, F * 1000 - SPAN, -STEP); _, up = sweep(F, F * 1000 + SPAN, STEP)
    lo, lo_lost = edge(dn); hi, hi_lost = edge(up)
    cap = re.search(r"vendor cap (\w+) r2 (\w+)", hd).groups()
    rec = dict(F=F, extra=EXTRA, cap=cap, lo=lo, hi=hi, lo_lost=lo_lost, hi_lost=hi_lost, dn=dn, up=up)
    lf.write(json.dumps(rec) + "\n"); lf.flush()
    f = lambda v: f"{(v - F*1000)/1000:+.0f}" if v else "?"
    print(f"F {F} cap {cap[0]} r2 {cap[1]} {EXTRA or '(vendor)'}: locked {f(lo)} .. {f(hi)} MHz, "
          f"width {((hi or 0) - (lo or 0))/1000:.0f} MHz (lost at {f(lo_lost)} / {f(hi_lost)})", flush=True)
cmd("losplit 0"); cmd("vcoext 1"); cmd("freq 2450")
