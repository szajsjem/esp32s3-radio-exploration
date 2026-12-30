"""lowfloor.py: receive the 433 module's crystal harmonics (433.9115/32 = 13.5597 MHz x n) just above/below the old
direct-VCO floor, divided path vs direct path with/without the 0x62:2 bit 3 extension. Carrier <= 2 s bursts."""
import re, sys, time
sys.argv = ["x", "lf.log", "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
XT = 433.9115 / 32
cfg = []   # (label, setup, MHz)
for f in (2240, 2226, 2220, 2214):
    cfg += [(f"{f} divided", ["losplit 2400", "vcoext 1"], f), (f"{f} direct", ["losplit 1842", "vcoext 0"], f),
            (f"{f} direct+ext", ["losplit 1842", "vcoext 1"], f)]
def run():
    res = {}
    for lab, setup, f in cfg:
        for c in setup: cmd(rx, c)
        t = cmd(rx, f"tone {f} 6")
        m = re.search(r"rc (-?\d+).*?median ([0-9.e+-]+);(.*)", t)
        res[lab] = (int(m.group(1)), [(float(a), float(b)) for a, b in re.findall(r"([+-][0-9.]+) kHz\s+([0-9.]+) dB", m.group(3))])
    return res
def key():
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: return
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
for rep in range(2):
    key(); t0 = time.monotonic(); on = run(); dt = time.monotonic() - t0
    time.sleep(max(0, 2.1 - dt)); off = run()
    print(f"rep {rep}: on-pass {dt:.2f} s (carrier 2.0 s)")
    for lab, setup, f in cfg:
        rc, pk = on[lab]
        exp = [(n, (n * XT - f) * 1000) for n in range(160, 168) if abs((n * XT - f) * 1000) < 7800]
        oo = only_on(pk, off[lab][1])
        print(f"  {lab:18s} rc {rc:4d} expect " + " ".join(f"n{n}:{k:+.0f}" for n, k in exp) +
              " | carrier-only " + (" ".join(f"{k:+.0f}/{d:.0f}" for k, d in oo) or "-"), flush=True)
cmd(tx, "ook off"); cmd(rx, "losplit 0"); cmd(rx, "vcoext 1"); cmd(rx, "freq 2450")
