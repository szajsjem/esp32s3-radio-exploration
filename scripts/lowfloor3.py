"""lowfloor3.py: carrier-only tones (433 module keyed vs off) on the divided path from 1880 down to 1836 MHz, vendor
tune vs 0x62:2 bit 3 forced; prints RF = LO + offset of each, to find a fixed tone and where it stops being received."""
import re, sys, time
sys.argv = ["x", "lf3.log", "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
MODES = [("div", ["losplit 0", "vcoext 0"]), ("ext", ["losplit 0", "vcoext 2"])]
FREQS = list(range(1880, 1834, -4))
def meas(mode, f):
    for c in dict(MODES)[mode]: cmd(rx, c)
    t = cmd(rx, f"tone {f} 6")
    m = re.search(r"rc (-?\d+).*?cap (\w+) r2 (\w+).*?;(.*)", t)
    return int(m.group(1)), m.group(2), [(float(a), float(b)) for a, b in re.findall(r"([+-][0-9.]+) kHz\s+([0-9.]+) dB", m.group(4))]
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
    if dt > 2.0: print(f"warning: chunk took {dt:.2f} s")
    time.sleep(max(0, 2.1 - dt))
    for j in chunk: off[j] = meas(*j)
for f in FREQS:
    for mo, _ in MODES:
        rc, cap, pk = on[(mo, f)]
        oo = only_on(pk, off[(mo, f)][2])
        print(f"{f} {mo} rc {rc:4d} cap {cap} | " + (" ".join(f"{f + k / 1000:.3f}/{d:.0f}" for k, d in oo) or "-"), flush=True)
cmd(tx, "ook off"); cmd(rx, "losplit 0"); cmd(rx, "vcoext 1"); cmd(rx, "freq 2450")
