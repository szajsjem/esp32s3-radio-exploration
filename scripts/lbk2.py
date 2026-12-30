import sys
from lbk import *
F = int(sys.argv[1], 0) if len(sys.argv) > 1 else 0x40
G5 = int(sys.argv[2], 0) if len(sys.argv) > 2 else 0x3f
G12 = int(sys.argv[3], 0) if len(sys.argv) > 3 else 0x80
AMP = 24
time.sleep(1.5); print(cmd(r, "freq 2450").strip().splitlines()[1])
save = {a: rd(a) for a in (0x60006000, 0x60006040, 0x60006050, 0x600061e4, 0x60006110, 0x6000607c)}
s67 = {0: i2cr(67, 0), 3: i2cr(67, 3)}
def tone(on, f=F):
    if on:
        tw = (save[0x60006040] & 0xF0000000) | (1 << 18) | (((-AMP) & 0xFF) << 10) | ((f >> 2) & 0x3FF)
        wr(0x60006050, f & 3, 3); wr(0x60006040, tw); wr(0x60006000, 0, 1 << 26); wr(0x600061e4, 1 << 10, 1 << 10)
    else:
        for a in (0x60006040, 0x60006050, 0x60006000, 0x600061e4): wr(a, save[a])
try:
    spec(grab(), "baseline (work mode)")
    print(cmd(r, "pbmode 1").strip().splitlines()[1]); print(cmd(r, "pbmode 2").strip().splitlines()[1])
    spec(grab(), "debug mode + xpd_rx_on")
    i2cw(67, 3, s67[3] & ~0x04); i2cw(67, 0, s67[0] | 0x40)
    wr(0x60006110, 0xF << 14, 0xF << 14); wr(0x6000607c, 1 << 27, (1 << 27) | (1 << 28) | (1 << 12))
    spec(grab(), "+ loopback_mode_en, clocks, 607c")
    for row, col, v in ((4, 1, 0x7f), (5, 1, G5), (0, 1, 0x104), (1, 1, 0x1f9), (1, 2, G12)): pbus(row, col, v)
    spec(grab(), f"+ pbus gains (r5={G5:#x} r1c2={G12:#x})")
    tone(True); spec(grab(), f"+ tone F={F:#x}")
    tone(True, F * 2); spec(grab(), f"  tone F={2*F:#x}")
    tone(False); spec(grab(), "  tone off")
finally:
    tone(False)
    for a, v in save.items(): wr(a, v)
    for k, v in s67.items(): i2cw(67, k, v)
    cmd(r, "pbmode 2"); cmd(r, "pbmode 0")
    reset(); print("reset; ", cmd(r, "freq 2450").strip().splitlines()[1])
