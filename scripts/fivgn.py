"""fivgc: ungated 5 GHz check: per tuning, block-power percentiles (abs, LSB^2), whole-capture lag correlation at
L=51 (3.2 us) and 205 (12.8 us, HE) with phase, and the spectrum shape. Interleaved rounds."""
import sys, time, numpy as np
from hl import Board
from iqcap import cap, psd
T = {"d14": "vcohold 2229 -1 -1 2228571", "d14+": "vcohold 2229 -1 -1 2228621", "d14-": "vcohold 2229 -1 -1 2228521",
     "v13": "vcohold 2000 -1 -1 2000000", "v13+": "vcohold 2000 -1 -1 2000040", "v13-": "vcohold 2000 -1 -1 1999960",
     "c5300": "vcohold 2271 -1 -1 2271429", "v1960": "vcohold 1960 -1 -1 1960000"}
b = Board(__import__("os").environ.get("RXPORT", "COM14")); time.sleep(0.3)
for c in ("gain 60", "losplit 2210", "vcoext 0"): b.cmd(c, until=r"^\w", timeout=10)
def notch(z):
    Z = np.fft.fft(z); P = np.abs(Z) ** 2
    from scipy.ndimage import median_filter
    m = median_filter(P, 257, mode="wrap"); bad = P > 20 * m
    bad = bad | np.roll(bad, 1) | np.roll(bad, -1) | np.roll(bad, 2) | np.roll(bad, -2)
    Z[bad] = 0; return np.fft.ifft(Z), bad.sum()
def lagc(z, L):
    return np.vdot(z[L:], z[:-L]) / np.sum(np.abs(z) ** 2)
acc = {k: [] for k in T}
for rnd in range(int(sys.argv[1]) if len(sys.argv) > 1 else 3):
    for k, c in T.items():
        b.cmd(c, until=r"^vf ", timeout=20)
        z = cap(b, 18)
        p = (np.abs(z[:len(z)//16*16])**2).reshape(-1, 16).mean(1)
        pc = np.percentile(p, [10, 50, 90, 99])
        zn, nb = notch(z); c51, c205 = lagc(zn, 51), lagc(zn, 205)
        f, S = psd(z, 256); inb = np.abs(f) < 7e6
        flat = 10*np.log10(np.median(S[inb]) / np.median(S))
        acc[k].append((pc, c51, c205))
        print(f"r{rnd} {k:6s} p10/50/90/99 {10*np.log10(pc[0]):5.1f} {10*np.log10(pc[1]):5.1f} {10*np.log10(pc[2]):5.1f} {10*np.log10(pc[3]):5.1f} dB | "
              f"c51 {abs(c51):.3f}@{np.degrees(np.angle(c51)):+4.0f} c205 {abs(c205):.3f}@{np.degrees(np.angle(c205)):+4.0f} notched {nb}", flush=True)
for c in ("losplit 0", "vcoext 1", "freq 2450"): b.cmd(c, until=r"^\w", timeout=10)
