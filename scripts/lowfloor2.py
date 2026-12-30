"""lowfloor2.py: three fixed carrier-related RF tones (2223.80, 2233.56, 2246.04 MHz, seen with the 433 module keyed)
received at LO settings around the direct-VCO floor: divided path, direct vendor tune, direct with 0x62:2 bit 3 forced.
The 16 MS/s tap folds offsets mod 16 MHz. Carrier <= 2 s bursts, 10 % duty."""
import re, sys, time
sys.argv = ["x", "lf2.log", "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
TONES = [2223.801, 2233.559, 2246.039]
MODES = [("div", ["losplit 2400", "vcoext 0"]), ("dir", ["losplit 1842", "vcoext 0"]), ("ext", ["losplit 1842", "vcoext 2"])]
FREQS = [int(x) for x in sys.argv[1:]] if len(sys.argv) > 1 and False else [2240, 2232, 2228, 2224, 2220, 2216, 2212, 2208, 2204, 2200]
def fold(o): return ((o + 8000) % 16000) - 8000
def meas(mode, f):
    for c in dict(MODES)[mode]: cmd(rx, c)
    t = cmd(rx, f"tone {f} 6")
    m = re.search(r"rc (-?\d+).*?cap (\w+) r2 (\w+).*?;(.*)", t)
    pk = [(float(a), float(b)) for a, b in re.findall(r"([+-][0-9.]+) kHz\s+([0-9.]+) dB", m.group(4))]
    hits = []
    for T in TONES:
        o = (T - f) * 1000
        if abs(o) > 26000: hits.append(None); continue
        d = [db for k, db in pk if abs(k - fold(o)) < 40]
        hits.append(max(d) if d else 0.0)
    return int(m.group(1)), m.group(2), m.group(3), hits
def key():
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: return
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
jobs = [(mo, f) for f in FREQS for mo, _ in MODES]
on, off = {}, {}
for i in range(0, len(jobs), 6):
    chunk = jobs[i:i + 6]
    key(); t0 = time.monotonic()
    for j in chunk: on[j] = meas(*j)
    dt = time.monotonic() - t0
    if dt > 2.0: print(f"warning: chunk took {dt:.2f} s, longer than the carrier")
    time.sleep(max(0, 2.1 - dt))
    for j in chunk: off[j] = meas(*j)
print("MHz  mode  rc  cap r2 | tone dB on/off: " + "  ".join(f"{T:.2f}" for T in TONES))
for f in FREQS:
    for mo, _ in MODES:
        rc, cap, r2, h = on[(mo, f)]; h2 = off[(mo, f)][3]
        print(f"{f} {mo}  {rc:4d} {cap} {r2} | " + "  ".join("   n/a  " if a is None else f"{a:4.1f}/{b:4.1f}" for a, b in zip(h, h2)), flush=True)
cmd(tx, "ook off"); cmd(rx, "losplit 0"); cmd(rx, "vcoext 1"); cmd(rx, "freq 2450")
