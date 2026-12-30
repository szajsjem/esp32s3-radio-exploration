"""FE (0x60006000-0x600061fc) single-bit flips with the loopback tone at 5 MHz: tone, image, 2nd harmonic, noise, DC.
Skips 0x104 (pbus command). A flip that hangs the capture resets the board and rebuilds the loopback."""
import json, sys
import lbsetup
from lbsetup import *
out = open(sys.argv[1] if len(sys.argv) > 1 else "lbk8.jsonl", "a")
start = int(sys.argv[2], 16) if len(sys.argv) > 2 else 0
done = set()
try:
    for l in open(out.name):
        d = json.loads(l)
        if d.get("tag") == "flip": done.add((d["off"], d["bit"]))
except FileNotFoundError: pass
L = Loop()
def one(tag, off=None, bit=None, F=0x80):
    L.tone(F); iq = grab(1 << 14); m = measure(iq, F * F_HZ); h2 = measure(iq, 2 * F * F_HZ); dc = iq.mean()
    res = dict(tag=tag, off=off, bit=bit, lev=m["tot"], img=m["img"], h2=h2["lev"], med=m["med"], clip=m["clip"],
               dci=float(dc.real), dcq=float(dc.imag))
    out.write(json.dumps(res) + "\n"); out.flush(); return res
n = 0
try:
    for off in range(start, 0x200, 4):
        if off == 0x104: continue
        a = 0x60006000 + off
        for bit in range(32):
            if (off, bit) in done: continue
            if n % 32 == 0: one("base")
            n += 1
            try:
                v = rd(a); wr(a, v ^ (1 << bit)); r_ = one("flip", off, bit); wr(a, v)
                if abs(r_["lev"] - 0) > 0: pass
            except BaseException as e:
                if isinstance(e, KeyboardInterrupt): raise
                out.write(json.dumps(dict(tag="hang", off=off, bit=bit, err=str(e)[:80])) + "\n"); out.flush()
                print(f"HANG at {off:03x}.{bit}: {str(e)[:60]}", flush=True)
                reset(); L = Loop()
        print(f"done {off:03x}", flush=True)
    one("base")
finally:
    L.close()
