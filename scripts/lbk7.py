"""0x67 single-bit flips with the loopback tone at 5 MHz (F=0x80) and at 7.5 MHz (F=0xc0, near the lpf-63 edge):
tone, image, 2nd harmonic, noise median, DC; baseline every 12 flips."""
import json, sys
from lbsetup import *
L = Loop(); out = open(sys.argv[1] if len(sys.argv) > 1 else "lbk7.jsonl", "a")
SKIP = {(0, 6), (2, 5)}            # loopback enable / RX baseband enable: measured separately
def one(tag, reg=None, bit=None):
    res = {"tag": tag, "reg": reg, "bit": bit}
    for F in (0x80, 0xc0):
        L.tone(F); iq = grab(1 << 14); m = measure(iq, F * F_HZ); h2 = measure(iq, 2 * F * F_HZ)
        res[f"lev{F:x}"] = m["tot"]; res[f"img{F:x}"] = m["img"]; res[f"h2{F:x}"] = h2["lev"]
        res["med"] = m["med"]; res["clip"] = m["clip"]
        dc = iq.mean(); res["dci"] = float(dc.real); res["dcq"] = float(dc.imag)
    out.write(json.dumps(res) + "\n"); out.flush(); return res
try:
    n = 0
    for reg in range(57):
        for bit in range(8):
            if n % 12 == 0: one("base")
            n += 1
            v = L.s67[reg]
            i2cw(67, reg, v ^ (1 << bit)); r_ = one("flip", reg, bit); i2cw(67, reg, v)
            print(f"67:{reg}.{bit} lev80 {r_['lev80']:.1f} levc0 {r_['levc0']:.1f} img {r_['img80']:.1f} h2 {r_['h280']:.1f} med {r_['med']:.1f} dc {r_['dci']:+.1f}{r_['dcq']:+.1f}j clip {r_['clip']:.2f}", flush=True)
    one("base")
finally:
    L.close()
