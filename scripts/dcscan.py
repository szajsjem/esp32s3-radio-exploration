"""dcscan.py LOG SPEC...: raw I/Q DC (chirp_corr `shape`, no signal needed) for every single-bit flip of registers
SPEC = blk:reg[-reg2]; baselines every 8 measurements; flags (|dDC| > max(6 x baseline sd, 1 LSB) on I or Q) are
re-measured twice and kept only if they repeat."""
import re, sys, time, json, statistics
LOGF, SPECS_DC = sys.argv[1], sys.argv[2:]
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx = opn("COM6"); rx.write(b"\x03\r"); time.sleep(0.3); rx.reset_input_buffer()
cmd(rx, "losplit 0"); cmd(rx, "freq 2450")
DC = re.compile(r"dc (\S+) (\S+), tone (\S+) dB, image \S+ dBc, bands (\S+) (\S+) (\S+) (\S+) (\S+)")
def meas(extra=""):
    t = cmd(rx, f"shape 2450 1550.8 {extra}".strip(), idle=20)
    if extra and "wrote" not in t: raise RuntimeError("not written " + extra)
    m = DC.search(t); return [float(x) for x in m.groups()] if m else None
jobs = []
for sp in SPECS_DC:
    blk, rr = sp.split(":")
    a, b = (int(x) for x in rr.split("-")) if "-" in rr else (int(rr), int(rr))
    for r in range(a, b + 1):
        v = int(re.search(rf"\b{r}=([0-9a-f]{{2}})", cmd(rx, f"i2cr {blk} {r} 1")).group(1), 16)
        jobs += [(blk, r, v, v ^ (1 << bit)) for bit in range(8)]
base, res = [], {}
for k, j in enumerate(jobs):
    if k % 8 == 0: base.append(meas())
    res[j] = [meas(f"{j[0]} {j[1]} {j[3]:02x}")]
bi = [b[0] for b in base if b]; bq = [b[1] for b in base if b]
mi, mq = statistics.median(bi), statistics.median(bq)
ti, tq = max(6 * statistics.pstdev(bi), 1.0), max(6 * statistics.pstdev(bq), 1.0)
print(f"baseline x{len(bi)}: DC I {mi:.2f} (sd {statistics.pstdev(bi):.2f}, {min(bi):.2f}..{max(bi):.2f}), Q {mq:.2f} (sd {statistics.pstdev(bq):.2f}, {min(bq):.2f}..{max(bq):.2f}); thresholds {ti:.2f}/{tq:.2f} LSB", flush=True)
bad = lambda m: m is None or abs(m[0] - mi) > ti or abs(m[1] - mq) > tq
fl = [j for j in jobs if bad(res[j][0])]
for _ in range(2):
    for j in fl: res[j].append(meas(f"{j[0]} {j[1]} {j[3]:02x}"))
cur = None
for j in jobs:
    ms = res[j]
    if len(ms) == 3 and all(bad(m) for m in ms):
        di = statistics.median(m[0] for m in ms) - mi; dq = statistics.median(m[1] for m in ms) - mq
        print(f"{j[0]}:{j[1]} = {j[2]:02x} bit{(j[2] ^ j[3]).bit_length() - 1} -> {j[3]:02x}: DC I {di:+.2f}, Q {dq:+.2f} LSB", flush=True)
print(f"({len(jobs)} flips tested, {len(fl)} first-pass flags)")
json.dump({f"{a}:{b}:{d:02x}": v for (a, b, c, d), v in res.items()} | {"base": base}, open(LOGF + ".json", "w"))
cmd(rx, "freq 2450")
