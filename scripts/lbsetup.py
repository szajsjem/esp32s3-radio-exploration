"""common loopback setup/teardown on COM6"""
from lbk import *
F_HZ = 160e6 / 4096
class Loop:
    def __init__(self, amp=24, g5=0, g12=0x80):
        time.sleep(1.5); cmd(r, "freq 2450")
        self.save = {a: rd(a) for a in (0x60006000, 0x60006040, 0x60006050, 0x600061e4, 0x60006110, 0x6000607c)}
        self.s67 = {k: i2cr(67, k) for k in range(0, 57)}
        self.amp = amp
        cmd(r, "pbmode 1"); cmd(r, "pbmode 2")
        i2cw(67, 3, self.s67[3] & ~0x04); i2cw(67, 0, self.s67[0] | 0x40)
        wr(0x60006110, 0xF << 14, 0xF << 14); wr(0x6000607c, 1 << 27, (1 << 27) | (1 << 28) | (1 << 12))
        pbus(4, 1, 0x7f); pbus(0, 1, 0x104); pbus(1, 1, 0x1f9); pbus(5, 1, g5); pbus(1, 2, g12)
    def tone(self, F, amp=None):
        amp = self.amp if amp is None else amp
        if F is None:
            for a in (0x60006040, 0x60006050, 0x60006000, 0x600061e4): wr(a, self.save[a]); return
        F &= 0xFFF
        tw = (self.save[0x60006040] & 0xF0000000) | (1 << 18) | (((-amp) & 0xFF) << 10) | ((F >> 2) & 0x3FF)
        wr(0x60006050, F & 3, 3); wr(0x60006040, tw); wr(0x60006000, 0, 1 << 26); wr(0x600061e4, 1 << 10, 1 << 10)
    def close(self):
        self.tone(None)
        for a, v in self.save.items(): wr(a, v)
        for k, v in self.s67.items():
            if i2cr(67, k) != v: i2cw(67, k, v)
        cmd(r, "pbmode 2"); cmd(r, "pbmode 0")
        reset(); print("reset;", cmd(r, "freq 2450").strip().splitlines()[1])
def measure(iq, fx):
    """level of a tone at fx (aliased into +-8 MHz) over the median bin, its mirror, clip fraction, DC"""
    n = len(iq); W = 1024; w = np.hanning(W); x = iq - iq.mean(); S = 0
    for s in range(0, n - W + 1, W // 2): S = S + np.abs(np.fft.fft(x[s:s + W] * w)) ** 2
    med = np.median(S) + 1e-9
    fa = (fx + 8e6) % 16e6 - 8e6
    def lev(f):
        k = int(round(f / FS * W)) % W; return float(10 * np.log10(S[(k + np.arange(-2, 3)) % W].max() / med))
    p = float(np.sum(S)) ; pk = S[(int(round(fa / FS * W)) + np.arange(-3, 4)) % W].sum()
    return dict(f=fx, fa=fa, lev=lev(fa), img=lev(-fa), med=float(10 * np.log10(med)),
                tot=float(10 * np.log10(pk + 1e-9)), clip=float(np.mean((np.abs(iq.real) >= 127) | (np.abs(iq.imag) >= 127))))
