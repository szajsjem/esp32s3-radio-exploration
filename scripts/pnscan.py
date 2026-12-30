"""pnscan.py LOG: the loop-register scan against the COM7 CW tone (chirp_tx `cw`, ESP radio at 2451.5 MHz, weakest
power step, <= 1 s bursts then 9x rest). For each RF PLL bit flip that keeps the VCO window (and interleaved
baselines): `pn` (phase noise in offset bands, dBc/Hz) and `lostep` (8 us-block frequency noise, a 100 kHz SDM step:
size, settling). Measurements are kept inside the first 0.85 s of a burst; a capture with the tone > 2 dB down or a
burst-edge splatter is repeated."""
import re, sys, time, statistics
LOGF = sys.argv[1]
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
MHZ, TONE, MS = 2450, 1550.8, 1000
cmd(rx, "losplit 0"); cmd(rx, f"freq {MHZ}")
vals = {}
for b in ("62", "63"):
    t = cmd(rx, f"i2cr {b} 0 13")
    vals[b] = dict((int(k), int(v, 16)) for k, v in re.findall(r"(\d+)=([0-9a-f]{2})", t))
skip = {("62", 0, 5), ("62", 3, 5), ("62", 11, 6), ("63", 1, 0), ("63", 1, 1), ("63", 2, 0)}
cands = [(b, r, bit, vals[b][r] ^ (1 << bit)) for b, regs in (("62", [0, 3, 4, 6, 8, 9, 10, 11]), ("63", [1, 2, 6, 7]))
         for r in regs for bit in range(8) if (b, r, bit) not in skip]
print(f"{len(cands)} candidates at {MHZ} MHz; 62 = " + " ".join(f"{vals['62'][r]:02x}" for r in range(13)) +
      "; 63 = " + " ".join(f"{vals['63'][r]:02x}" for r in range(8)), flush=True)
LS = re.compile(r"before ([\d.-]+) rms ([\d.]+) kHz, after ([\d.-]+) rms ([\d.]+) kHz \(moved (\S+)\), \|z\| (\S+); onset block (\d+)")
PN = re.compile(r"tone at (\S+) kHz, ([\d.]+) dB over the median bin")
t_burst = None
def cw():
    global t_burst
    while True:
        t = cmd(tx, f"cw 1500 {MS}")
        if re.search(r"cw \S+ kHz \S+ ms: 0", t): t_burst = time.monotonic(); time.sleep(0.02); return
        m = re.search(r"(\d+) ms left", t)
        if not m and "busy" not in t: raise RuntimeError(t)
        time.sleep((int(m.group(1)) if m else 200) / 1000 + 0.1)
EST = 0.45
def unit(extra):
    if t_burst is None or time.monotonic() - t_burst + EST > 0.85: cw()
    t0 = time.monotonic()
    a = cmd(rx, f"pn {MHZ} {TONE} {extra}".strip(), idle=20)
    b = cmd(rx, f"lostep {MHZ} {TONE} 100 1 128 {extra}".strip(), idle=20)
    if time.monotonic() - t_burst > 0.95: return None
    if extra and (a.count("  extra ") != 1 or b.count("  extra ") != 1): raise RuntimeError("extra not applied " + extra)
    m = PN.search(a); bands = [(float(x) + float(y)) / 2 for _, _, x, y in re.findall(r"(\d+)-(\d+)k: (-?[\d.]+)/(-?[\d.]+)", a)]
    l = LS.search(b)
    if not m or len(bands) != 6 or not l: return None
    tr = re.search(r"\btr ([^\n]+)", b); settle = None
    if tr:
        v = [float(x) for x in tr.group(1).split()][10:]
        settle = next((i for i in range(len(v)) if all(abs(x) < 3 for x in v[i:i + 5])), None)
    return dict(tone=float(m.group(2)), bands=bands, rms=float(l.group(2)), moved=float(l.group(5)), z=float(l.group(6)),
                settle=settle, dt=time.monotonic() - t0)
def good(r, ref_tone):
    return r is not None and r["tone"] > ref_tone - 2 and r["bands"][0] < -66
def measure(extra, ref_tone):
    for _ in range(3):
        r = unit(extra)
        if good(r, ref_tone): return r
    return r
jobs = []
for i, c in enumerate(cands):
    if i % 8 == 0: jobs += [None, None]
    jobs.append(c)
jobs += [None, None]
ref = 56.0
res = []
for k, j in enumerate(jobs):
    r = measure("" if j is None else f"{j[0]} {j[1]} {j[3]:02x}", ref)
    if j is None and r and good(r, ref): ref = max(ref, r["tone"] - 0.5) if ref < 50 else ref
    res.append((j, r))
    if r: EST = max(0.3, min(0.6, r["dt"] * 1.1))
    if k % 10 == 9: print(f"  {k + 1}/{len(jobs)} done", flush=True)
cmd(rx, "freq 2450")
base = [r for j, r in res if j is None and r and good(r, ref)]
NB = ["1-3k", "3-10k", "10-30k", "30-100k", "100-300k", "0.3-1M"]
bl = [[r["bands"][i] for r in base] for i in range(6)]
print(f"baseline x{len(base)}: tone {min(r['tone'] for r in base):.1f}..{max(r['tone'] for r in base):.1f} dB; " +
      " ".join(f"{NB[i]} {min(bl[i]):.1f}..{max(bl[i]):.1f}" for i in range(6)) + " dBc/Hz; step rms " +
      f"{min(r['rms'] for r in base):.2f}..{max(r['rms'] for r in base):.2f} kHz, moved {min(r['moved'] for r in base):.2f}..{max(r['moved'] for r in base):.2f}, settle {sorted(set(r['settle'] for r in base), key=lambda x: (x is None, x))}")
rl, rh = min(r['rms'] for r in base), max(r['rms'] for r in base)
for j, r in res:
    if j is None: continue
    tag = f"{j[0]}:{j[1]} b{j[2]} -> {j[3]:02x}"
    if r is None or not good(r, ref):
        print(f"{tag}: no clean measurement" + (f" (tone {r['tone']:.1f} dB, 1-3k {r['bands'][0]:.1f})" if r else "")); continue
    why = [f"{NB[i]} {r['bands'][i]:.1f}" for i in range(4) if r["bands"][i] > max(bl[i]) + 2 or r["bands"][i] < min(bl[i]) - 2]
    if r["rms"] > rh * 1.4 or r["rms"] < rl / 1.4: why.append(f"rms {r['rms']:.2f}")
    if abs(r["moved"] + 99.8) > 1.5: why.append(f"moved {r['moved']:+.2f}")
    if r["settle"] is None or r["settle"] > 2: why.append(f"settle {r['settle']}")
    if abs(r["tone"] - statistics.median(x['tone'] for x in base)) > 1.5: why.append(f"tone {r['tone']:.1f}")
    if why: print(f"{tag}: " + ", ".join(why), flush=True)
print("(the others: within the baseline spread)")
