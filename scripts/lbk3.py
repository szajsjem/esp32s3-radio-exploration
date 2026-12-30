import sys
from lbk import *
F = 0x40; AMP = int(sys.argv[1], 0) if len(sys.argv) > 1 else 24
time.sleep(1.5); cmd(r, "freq 2450")
save = {a: rd(a) for a in (0x60006000, 0x60006040, 0x60006050, 0x600061e4, 0x60006110, 0x6000607c)}
s67 = {0: i2cr(67, 0), 3: i2cr(67, 3)}
def tone(on, f=F, amp=AMP):
    if on:
        tw = (save[0x60006040] & 0xF0000000) | (1 << 18) | (((-amp) & 0xFF) << 10) | ((f >> 2) & 0x3FF)
        wr(0x60006050, f & 3, 3); wr(0x60006040, tw); wr(0x60006000, 0, 1 << 26); wr(0x600061e4, 1 << 10, 1 << 10)
    else:
        for a in (0x60006040, 0x60006050, 0x60006000, 0x600061e4): wr(a, save[a])
def meas(label, f0=F * 160e6 / 4096):
    iq = grab(); clip = float(np.mean((np.abs(iq.real) >= 127) | (np.abs(iq.imag) >= 127)))
    x = iq - iq.mean(); W = 4096; w = np.hanning(W); S = 0
    for s in range(0, N - W + 1, W // 2): S = S + np.abs(np.fft.fft(x[s:s + W] * w)) ** 2
    f = np.fft.fftfreq(W, 1 / FS); med = np.median(S) + 1e-9
    def lev(fx):
        k = int(round(fx / FS * W)) % W; return 10 * np.log10(S[(k + np.arange(-3, 4)) % W].max() / med)
    dc = iq.mean()
    print(f"{label:28s} clip {clip*100:5.1f}%  DC {dc.real:+6.1f}{dc.imag:+6.1f}j  rms {np.sqrt(np.mean(np.abs(x)**2)):5.1f}  "
          f"tone {lev(f0):5.1f} dB  image {lev(-f0):5.1f}  2nd {lev(2*f0):5.1f}  3rd {lev(3*f0 - (FS if 3*f0 > 8e6 else 0)):5.1f}")
try:
    cmd(r, "pbmode 1"); cmd(r, "pbmode 2")
    i2cw(67, 3, s67[3] & ~0x04); i2cw(67, 0, s67[0] | 0x40)
    wr(0x60006110, 0xF << 14, 0xF << 14); wr(0x6000607c, 1 << 27, (1 << 27) | (1 << 28) | (1 << 12))
    pbus(4, 1, 0x7f); pbus(0, 1, 0x104); pbus(1, 1, 0x1f9)
    tone(True)
    for g12 in (0x80, 0xa0, 0xae):
        for g5 in (0x3f, 0x0f, 0x03, 0x01, 0x00):
            pbus(5, 1, g5); pbus(1, 2, g12); meas(f"r5={g5:#04x} r1c2={g12:#04x}")
finally:
    tone(False)
    for a, v in save.items(): wr(a, v)
    for k, v in s67.items(): i2cw(67, k, v)
    cmd(r, "pbmode 2"); cmd(r, "pbmode 0")
    reset(); print("reset; ", cmd(r, "freq 2450").strip().splitlines()[1])
