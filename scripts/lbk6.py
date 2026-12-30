import json
from lbsetup import *
L = Loop(); out = open("lbk6.jsonl", "a")
Fs = list(range(-0x200, 0x201, 0x10))
def sweep(tag, **kw):
    row = []
    for F in Fs:
        if F == 0: continue
        L.tone(F); m = measure(grab(1 << 14), F * F_HZ); m.update(tag=tag, F=F, **kw); out.write(json.dumps(m) + "\n"); row.append(m)
    out.flush()
    lv = {m['F']: m['tot'] for m in row}
    print(tag, kw, " ".join(f"{F*F_HZ/1e6:+.0f}:{lv[F]:.0f}" for F in Fs[::4] if F in lv), flush=True)
try:
    for code in [0x00, 0x08, 0x10, 0x18] + list(range(0x20, 0x40, 2)):
        i2cw(67, 4, code); i2cw(67, 5, code); sweep("rxlpf", code=code)
    i2cw(67, 4, 0); i2cw(67, 5, 0)
    for v in (0x00, 0x10, 0x3f):
        i2cw(67, 12, v); i2cw(67, 13, v); sweep("tx1213", val=v)
    i2cw(67, 12, L.s67[12]); i2cw(67, 13, L.s67[13])
    for v in (0x00, 0x1f, 0x3f):
        i2cw(67, 14, v); i2cw(67, 15, v); sweep("tx1415", val=v)
finally:
    L.close()
