"""Bus-byte survey of the dump selector (DUMP_CONFIG field 0 = word byte 0) in three states:
idle RX, TX tone with the analog loopback, TX tone without it (digital side only)."""
import json
from lbsetup import *
def survey(tag):
    o = cmd(r, "selprobe 0", 30); rows = {}
    for m in re.finditer(r"sel f0=\s*(\d+) cfg \S+ rc (-?\d+)\s+([\d.]+) MS/s: and ([0-9a-f]+) or ([0-9a-f]+) toggles ([0-9a-f]+)", o):
        v = int(m.group(1)); rows[v] = dict(rc=int(m.group(2)), a=int(m.group(4), 16) & 0xff, o=int(m.group(5), 16) & 0xff,
                                            t=int(m.group(6), 16) & 0xff)
    return rows
res = {}
time.sleep(1.5); cmd(r, "freq 2450")
res["idle"] = survey("idle")
L = Loop(); L.tone(0x80)
res["loop+tone"] = survey("loop+tone")
i2cw(67, 0, L.s67[0])                                  # analog loopback off, TX clock + tone stay on
res["tone, no analog loop"] = survey("tone only")
L.tone(None)
res["loop, tone off"] = survey("off")
L.close()
json.dump(res, open("lbk9.json", "w"))
print("byte  " + "  ".join(f"{k:>22s}" for k in res))
for v in range(64):
    cells = []
    for k in res:
        d = res[k].get(v)
        cells.append("-" if d is None else (f"const {d['a']:02x}" if d['t'] == 0 else f"toggle {d['t']:02x} ({d['a']:02x}/{d['o']:02x})"))
    if len(set(cells)) > 1 or v < 4: print(f"{v:4d}  " + "  ".join(f"{c:>22s}" for c in cells))
