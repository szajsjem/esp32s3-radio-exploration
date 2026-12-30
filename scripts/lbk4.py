import sys
from lbk import *
F = 0x40; AMP = 24; F0 = F * 160e6 / 4096
t7 = op("COM7"); t7.write(b"\x03\r"); time.sleep(0.4); cmd(t7, "freq 2450"); cmd(t7, "tx off"); cmd(t7, "amp 511"); cmd(t7, "gain 0")
last = [0.0]
def burst():
    wait = last[0] + 10.3 - time.monotonic()
    if wait > 0: time.sleep(wait)
    while True:
        o = cmd(t7, "cw 1500 1000"); m = re.search(r"resting, (\d+) ms left", o)
        if not m: break
        time.sleep(int(m.group(1)) / 1000 + 0.2)
    assert re.search(r"cw 1500 kHz \d+ ms: 0", o), o
    last[0] = time.monotonic(); time.sleep(0.03)
time.sleep(1.5); cmd(r, "freq 2450")
save = {a: rd(a) for a in (0x60006000, 0x60006040, 0x60006050, 0x600061e4, 0x60006110, 0x6000607c)}
s67 = {0: i2cr(67, 0), 3: i2cr(67, 3)}
PB0 = {(4, 1): 0x00, (5, 1): 0x00, (0, 1): 0x184, (1, 1): 0x189, (1, 2): None}   # xpd_rx_on values (1,2 untouched)
def lev(S, fx, med):
    W = len(S); k = int(round(fx / FS * W)) % W; return 10 * np.log10(S[(k + np.arange(-3, 4)) % W].max() / med)
def meas(label, fcw=None):
    iq = grab(); clip = float(np.mean((np.abs(iq.real) >= 127) | (np.abs(iq.imag) >= 127)))
    x = iq - iq.mean(); W = 4096; w = np.hanning(W); S = 0
    for s in range(0, N - W + 1, W // 2): S = S + np.abs(np.fft.fft(x[s:s + W] * w)) ** 2
    med = np.median(S) + 1e-9; dc = iq.mean()
    extra = f"CW {lev(S, fcw, med):5.1f} dB" if fcw else f"tone {lev(S, F0, med):5.1f} dB image {lev(S, -F0, med):5.1f}"
    print(f"{label:34s} clip {clip*100:5.1f}%  DC {dc.real:+6.1f}{dc.imag:+6.1f}j  med {10*np.log10(med):5.1f}  {extra}", flush=True)
ELEM = {
    "67 r3 b2 clear": (lambda on: i2cw(67, 3, s67[3] & ~0x04 if on else s67[3])),
    "67 r0 b6 (loopback_mode_en)": (lambda on: i2cw(67, 0, s67[0] | 0x40 if on else s67[0])),
    "FE 6110 tx clk": (lambda on: wr(0x60006110, (3 << 16) if on else save[0x60006110], 3 << 16)),
    "FE 607c b27/28/12": (lambda on: wr(0x6000607c, (1 << 27) if on else save[0x6000607c], (1 << 27) | (1 << 28) | (1 << 12))),
    "pbus r4c1=7f": (lambda on: pbus(4, 1, 0x7f if on else 0)),
    "pbus r0c1=104 (b7 clear)": (lambda on: pbus(0, 1, 0x104 if on else 0x184)),
    "pbus r1c1=1f9 (b4-6 set)": (lambda on: pbus(1, 1, 0x1f9 if on else 0x189)),
}
def tone(on):
    if on:
        tw = (save[0x60006040] & 0xF0000000) | (1 << 18) | (((-AMP) & 0xFF) << 10) | ((F >> 2) & 0x3FF)
        wr(0x60006050, F & 3, 3); wr(0x60006040, tw); wr(0x60006000, 0, 1 << 26); wr(0x600061e4, 1 << 10, 1 << 10)
    else:
        for a in (0x60006040, 0x60006050, 0x60006000, 0x600061e4): wr(a, save[a])
try:
    cmd(r, "pbmode 1"); cmd(r, "pbmode 2"); pbus(5, 1, 0); pbus(1, 2, 0x80)
    print("== A: full loopback, tone on, drop one element at a time")
    for e in ELEM.values(): e(True)
    tone(True); meas("all elements")
    for name, e in ELEM.items():
        e(False); meas("  without " + name); e(True)
    tone(False); meas("all elements, tone off")
    for e in ELEM.values(): e(False)
    print("== B: COM7 CW (+1.55 MHz), tone off, one element at a time")
    fcw = 1552.7e3
    burst(); meas("debug mode + xpd_rx_on", fcw)
    for name, e in ELEM.items():
        e(True); burst(); meas("  only " + name, fcw); e(False)
    for e in ELEM.values(): e(True)
    burst(); meas("  all elements", fcw)
    for e in ELEM.values(): e(False)
    cmd(r, "pbmode 2"); cmd(r, "pbmode 0"); burst(); meas("work mode (normal)", fcw)
finally:
    tone(False)
    for a, v in save.items(): wr(a, v)
    for k, v in s67.items(): i2cw(67, k, v)
    cmd(r, "pbmode 2"); cmd(r, "pbmode 0")
    reset(); print("reset; ", cmd(r, "freq 2450").strip().splitlines()[1])
