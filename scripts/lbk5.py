import json
from lbsetup import *
L = Loop(); out = open("lbk5.jsonl", "a")
print("67 r4/r5 now", L.s67[4], L.s67[5], " r12-15", [L.s67[k] for k in range(12, 16)])
try:
    for code in (None, 0x00, 0x10, 0x20, 0x30, 0x3f):
        if code is not None: i2cw(67, 4, code); i2cw(67, 5, code)
        row = []
        for F in range(-0x1c0, 0x1c1, 0x20):
            L.tone(F); m = measure(grab(1 << 14), F * F_HZ); m.update(code=code, F=F); out.write(json.dumps(m) + "\n"); row.append(m)
        print(f"lpf {code if code is not None else 'as is'}: " + " ".join(f"{m['f']/1e6:+.1f}:{m['tot']:.0f}" for m in row), flush=True)
finally:
    L.close()
