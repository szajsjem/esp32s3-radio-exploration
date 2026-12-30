"""sarcal.py: the VCO cap search (SAR) rerun under each config (r11 bit 6 cleared = auto, then the r0 restart
sequence); records the cap code it lands on (r5) and the status regs. No tone needed (receive only)."""
import lfl, time, json, sys
free = json.load(open("free.json"))
r = lfl.op("COM6"); r.write(b"\x03\r"); time.sleep(0.3)
def c(s): return [l for l in lfl.cmd(r, s).splitlines()[1:] if l.strip() and "lte>" not in l]
def regs():
    t = c("i2cr 62 0 13")[0].split()[2:]
    return {int(x.split("=")[0]): int(x.split("=")[1], 16) for x in t}
def run(cfg):
    c("freq 2450")
    old = regs()
    w = []
    for part in ([] if cfg == "-" else cfg.split(",")):
        b, rg, v = part[:2], int(part[2:4], 16), int(part[4:6], 16)
        w.append((b, rg, v))
    o63 = {}
    for b, rg, v in w:
        if b == "63": o63[rg] = int(c(f"i2cr 63 {rg} 1")[0].split()[2].split("=")[1], 16)
        c(f"i2cw {b} {rg} {v:02x}")
    r0 = next((v for b, rg, v in w if b == "62" and rg == 0), old[0])
    c("i2cw 62 11 %02x" % ((next((v for b, rg, v in w if b == "62" and rg == 11), old[11])) & ~0x40))
    for v in (r0 | 0x40, (r0 | 0x40) & ~0x20, r0 | 0x60, (r0 | 0x20) & ~0x40): c(f"i2cw 62 0 {v:02x}")
    time.sleep(0.01)
    g = regs()
    for b, rg, v in w:
        if b == "62": c(f"i2cw 62 {rg} {old[rg]:02x}")
        else: c(f"i2cw 63 {rg} {o63[rg]:02x}")
    return g
bits = [(k, i) for k, (v, m) in free.items() for i in range(8) if m >> i & 1]
out = open("sarcal.jsonl", "a")
items = ["-"] + [f"{k}{(free[k][0] ^ (1 << i)):02x}" for k, i in bits]
items = items * 3
if len(sys.argv) > 1: items = json.load(open(sys.argv[1]))
for i, cfg in enumerate(items):
    g = run(cfg)
    rec = {"cfg": cfg, "cap": g[5] | ((g[2] & 0x10) << 4), "r7": g[7], "r12": g[12], "r6": g[6]}
    out.write(json.dumps(rec) + "\n"); out.flush()
    if i % 20 == 0: print(i, rec, flush=True)
c("freq 2450")
