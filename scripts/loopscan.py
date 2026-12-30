"""loopscan.py LOG: lostep (2277 MHz, 2278.039 MHz module tone at +1039.1 kHz, +100 kHz SDM step, 8 us blocks) with each
bit of the RF PLL registers that keep the VCO window flipped; reports frequency-noise rms (phase-noise proxy), the step,
tone amplitude and settling (blocks after the onset until within 10 kHz of the final value) against interleaved
baselines. 433 module keyed in <= 2 s bursts, 10 % duty."""
import re, sys, time, statistics
LOGF = sys.argv[1]
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
cmd(rx, "losplit 1842"); cmd(rx, "freq 2277")
vals = {}
for b in ("62", "63"):
    t = cmd(rx, f"i2cr {b} 0 13")
    vals[b] = dict((int(k), int(v, 16)) for k, v in re.findall(r"(\d+)=([0-9a-f]{2})", t))
skip = {("62", 0, 5), ("62", 3, 5), ("62", 11, 6), ("63", 1, 0), ("63", 1, 1), ("63", 2, 0)}  # break the loop/flag
cands = []
for b, regs in (("62", [0, 3, 4, 6, 8, 9, 10, 11]), ("63", [1, 2, 6, 7])):
    for r in regs:
        for bit in range(8):
            if (b, r, bit) not in skip: cands.append((b, r, bit, vals[b][r] ^ (1 << bit)))
print(f"{len(cands)} candidates; 62 = " + " ".join(f"{vals['62'][r]:02x}" for r in range(13)) +
      "; 63 = " + " ".join(f"{vals['63'][r]:02x}" for r in range(8)), flush=True)
RE = re.compile(r"write ([\d.]+) us.*?status after (\d).*?before ([\d.-]+) rms ([\d.]+) kHz, after ([\d.-]+) rms ([\d.]+) kHz \(moved (\S+)\), \|z\| (\S+); onset block (\d+)")
def one(extra=""):
    t = cmd(rx, f"lostep 2277 1039.1 100 1 128 {extra}".strip(), idle=20)
    m = RE.search(t)
    if not m: return None
    tr = re.search(r"\btr ([^\n]+)", t)
    settle = None
    if tr:
        v = [float(x) for x in tr.group(1).split()]
        post = v[10:]
        settle = next((i for i in range(len(post)) if all(abs(x) < 10 for x in post[i:i + 5])), None)
    return dict(st=int(m.group(2)), rms0=float(m.group(4)), rms1=float(m.group(6)), moved=float(m.group(7)),
                z=float(m.group(8)), onset=int(m.group(9)), settle=settle)
def key():
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: return time.monotonic()
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
jobs = []
for i, c in enumerate(cands):
    if i % 6 == 0: jobs.append(None)   # a baseline every 6
    jobs.append(c)
jobs.append(None)
res, t0 = [], None
for j in jobs:
    if t0 is None or time.monotonic() - t0 > 1.6: t0 = key()
    extra = "" if j is None else f"{j[0]} {j[1]} {j[3]:02x}"
    res.append((j, one(extra)))
cmd(tx, "ook off"); cmd(rx, "losplit 0"); cmd(rx, "freq 2450")
base = [r for j, r in res if j is None and r]
br = [r["rms0"] for r in base]
print(f"baseline x{len(base)}: rms {min(br):.2f}..{max(br):.2f} kHz (median {statistics.median(br):.2f}), moved " +
      f"{min(r['moved'] for r in base):.2f}..{max(r['moved'] for r in base):.2f}, |z| {min(r['z'] for r in base):.2f}..{max(r['z'] for r in base):.2f}, settle blocks {sorted(set(r['settle'] for r in base))}")
lo, hi = min(br), max(br)
for j, r in res:
    if j is None: continue
    tag = f"{j[0]}:{j[1]} b{j[2]} -> {j[3]:02x}"
    if r is None: print(f"{tag}: no result"); continue
    odd = (r["rms0"] > hi * 1.3 or r["rms0"] < lo / 1.3 or abs(r["moved"] + 99.8) > 2 or r["z"] < 0.85 or r["z"] > 1.15
           or (r["settle"] or 0) > 1 or r["settle"] is None)
    if odd: print(f"{tag}: rms {r['rms0']:.2f}/{r['rms1']:.2f} kHz moved {r['moved']:+.2f} |z| {r['z']:.2f} settle {r['settle']} status {r['st']}", flush=True)
print("(others: within the baseline spread)")
