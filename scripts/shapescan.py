"""shapescan.py LOG [regs]: every single-bit flip of block 0x67 registers (default 0-56) measured with chirp_corr
`shape` against the COM7 CW tone (chirp_tx `cw 1500`, ESP radio, weakest power, <= 1 s bursts then 9x rest), COM6 at
2450 MHz: tone level, I/Q image, noise median in five offset bands. Baselines open each burst; flags (vs the median
baseline: tone > 1 dB, image > 4 dB, any band > 1.5 dB) are re-measured twice and kept only if they repeat."""
import re, sys, time, json, statistics
LOGF = sys.argv[1]; REGS = [int(x) for x in sys.argv[2:]] or list(range(57))
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
MHZ, TONE = 2450, 1550.8
cmd(rx, "losplit 0"); cmd(rx, f"freq {MHZ}")
SH = re.compile(r"tone (\S+) dB, image (\S+) dBc, bands (\S+) (\S+) (\S+) (\S+) (\S+)")
t_burst = None
def cw():
    global t_burst
    while True:
        t = cmd(tx, "cw 1500 1000")
        if re.search(r"cw \S+ kHz \S+ ms: 0", t): t_burst = time.monotonic(); time.sleep(0.08); return
        m = re.search(r"(\d+) ms left", t)
        if not m and "busy" not in t: raise RuntimeError(t)
        time.sleep((int(m.group(1)) if m else 200) / 1000 + 0.1)
EST, base = 0.12, []
def shape(extra=""):
    global EST
    if t_burst is None or time.monotonic() - t_burst + EST > 0.9:
        cw(); base.append(shape_raw(""))
    return shape_raw(extra)
def shape_raw(extra):
    global EST
    t0 = time.monotonic()
    t = cmd(rx, f"shape {MHZ} {TONE} {extra}".strip(), idle=20)
    EST = max(0.06, min(0.3, (time.monotonic() - t0) * 1.1))
    if extra and "wrote" not in t: raise RuntimeError("not written: " + extra)
    m = SH.search(t)
    return [float(x) for x in m.groups()] if m else None
vals = {}
for r in REGS:
    v = int(re.search(rf"\b{r}=([0-9a-f]{{2}})", cmd(rx, f"i2cr 67 {r} 1")).group(1), 16); vals[r] = v
jobs = [(r, vals[r] ^ (1 << b)) for r in REGS for b in range(8)]
res = {}
for k, (r, v) in enumerate(jobs):
    res[(r, v)] = [shape(f"67 {r} {v:02x}")]
    if k % 40 == 39: print(f"  {k + 1}/{len(jobs)}", flush=True)
def ref():
    ok = [b for b in base if b]
    return [statistics.median(b[i] for b in ok) for i in range(7)]
def bad(m, R):
    if m is None: return ["no result"]
    w = []
    if abs(m[0] - R[0]) > 1: w.append(f"tone {m[0] - R[0]:+.1f}")
    if abs(m[1] - R[1]) > 4: w.append(f"image {m[1] - R[1]:+.1f}")
    for i, nm in enumerate(["0.2-1", "1-2", "2-4", "4-6", "6-7.5"]):
        if abs(m[2 + i] - R[2 + i]) > 1.5: w.append(f"{nm}M {m[2 + i] - R[2 + i]:+.1f}")
    return w
R = ref()
flag = [j for j in jobs if bad(res[j][0], R)]
print(f"{len(flag)} first-pass flags; re-measuring twice", flush=True)
for rep in range(2):
    for j in flag: res[j].append(shape(f"67 {j[0]} {j[1]:02x}"))
R = ref()
okb = [b for b in base if b]
print(f"baseline x{len(okb)}: tone {min(b[0] for b in okb):.2f}..{max(b[0] for b in okb):.2f}, image {min(b[1] for b in okb):.1f}..{max(b[1] for b in okb):.1f} dBc, bands " +
      " ".join(f"{min(b[i] for b in okb):.1f}..{max(b[i] for b in okb):.1f}" for i in range(2, 7)))
for r in REGS:
    line = []
    for b in range(8):
        j = (r, vals[r] ^ (1 << b)); ms = res[j]
        if len(ms) == 3 and all(bad(m, R) for m in ms):
            m = [statistics.median(x[i] for x in ms if x) for i in range(7)]
            line.append(f"b{b}->{j[1]:02x}: " + ", ".join(bad(m, R)))
    print(f"67:{r:2d} = {vals[r]:02x}: " + ("; ".join(line) if line else "-"), flush=True)
json.dump({f"{a}:{b}": v for (a, b), v in res.items()} | {"base": base, "vals": vals}, open(LOGF + ".json", "w"))
cmd(rx, "freq 2450")
