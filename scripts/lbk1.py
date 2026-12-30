import sys
from lbk import *
F = int(sys.argv[1], 0) if len(sys.argv) > 1 else 0x40          # 12-bit tone frequency word
AMP = int(sys.argv[2], 0) if len(sys.argv) > 2 else 24
print(cmd(r, "freq 2450").strip().splitlines()[1])
save = {a: rd(a) for a in (0x60006000, 0x60006040, 0x60006050, 0x600061e4, 0x60006110, 0x6000607c)}
s67 = {0: i2cr(67, 0), 3: i2cr(67, 3)}
print("saved", {f"{a:x}": f"{v:08x}" for a, v in save.items()}, s67)
try:
    spec(grab(), "baseline")
    tw = (save[0x60006040] & 0xF0000000) | (1 << 18) | (((-AMP) & 0xFF) << 10) | ((F >> 2) & 0x3FF)
    print(wr(0x60006050, F & 3, 3)); print(wr(0x60006040, tw))
    print(wr(0x60006000, 0, 1 << 26)); print(wr(0x600061e4, 1 << 10, 1 << 10))
    spec(grab(), "tone gen on")
    print(wr(0x60006110, 3 << 16, 3 << 16))
    spec(grab(), "+ TX clock")
    i2cw(67, 0, s67[0] | 0x40)
    spec(grab(), "+ 0x67 r0 bit6 (loopback_mode_en)")
    i2cw(67, 3, s67[3] & ~0x04)
    print(wr(0x6000607c, 1 << 27, (1 << 27) | (1 << 28) | (1 << 12)))
    spec(grab(), "+ 67 r3 b2 clr, 607c")
    print(pbus(4, 1, 127), "|", pbus(5, 1, 0), "|", pbus(0, 1, 0x104), "|", pbus(1, 1, 0x1f9), "|", pbus(1, 2, 128))
    spec(grab(), "+ pbus loopback gain")
    print("regs now", f"{rd(0x60006040):08x} {rd(0x60006000):08x} {rd(0x60006110):08x}", i2cr(67, 0), i2cr(67, 3))
finally:
    for a, v in save.items(): wr(a, v)
    for k, v in s67.items(): i2cw(67, k, v)
    reset(); print("reset; freq", cmd(r, "freq 2450").strip().splitlines()[1])
