import numpy as np
from scipy.signal import resample_poly
L, bw, amp = 8192, 0.5, 300
R = 40e6; r = 16e6 / R; h = int(L * R / 16e6 + 0.5); total = 2 * h; SEAM = 14
c = (total - 2 * SEAM) // 3; counts = [c, c, total - 2 * SEAM - 2 * c]
q48 = 2.0 ** 48; M = (1 << 64) - 1
D0 = int(round(bw * (r * r / (2 * L) - r / 2) * q48)); DD = int(round(bw * r * r / L * q48))
lut = np.round(32767 * np.sin(2 * np.pi * np.arange(4096) / 4096)).astype(np.int64)
tx = np.zeros(total, complex)   # on the DAC time grid, holes = 0
b = 0; j = 0; hole = 0; pos = 0
for half in range(2):
    ph = 0; d = D0 & M
    for n in range(h):
        idx = (ph >> 36) & 4095
        ph = (ph + d) & M; d = (d + DD) & M
        if hole: hole -= 1; pos += 1; continue
        s = int(lut[idx]); co = int(lut[(idx + 1024) & 4095])
        re = (co * amp) >> 15; im = ((-s if half else s) * amp) >> 15
        tx[pos] = re + 1j * im; pos += 1; j += 1
        if j == counts[b] and b < 2: b += 1; j = 0; hole = SEAM
assert b == 2 and j == counts[2] and pos == total, (b, j, pos)
# ideal (chirp_corr's chirp_at on the 40 MS/s grid)
n = np.arange(h); t = n * r; ph = 2 * np.pi * bw * (t * t / (2 * L) - 0.5 * t)
ideal = np.concatenate([np.exp(1j * ph), np.exp(-1j * ph)]) * amp
err = tx - ideal; err[tx == 0] = 0
print('counts', counts, 'max phase err (rad, off holes):', np.max(np.abs(np.angle(tx[tx != 0] / ideal[tx != 0]))))
rx = resample_poly(tx, 2, 5)          # 40 -> 16 MS/s
m = np.arange(L); t = m.astype(float); ph = 2 * np.pi * bw * (t * t / (2 * L) - 0.5 * t)
ref = np.concatenate([np.exp(1j * ph), 0.5 * np.exp(-1j * ph)])
pad = 4096; x = np.concatenate([np.zeros(pad), rx, np.zeros(pad)])
N = 1 << 16; X = np.fft.fft(x, N); Rf = np.fft.fft(ref, N)
corr = np.abs(np.fft.ifft(X * np.conj(Rf)))
pk = np.argmax(corr); ideal_pk = amp * (L + 0.5 * L)
print('peak at lag', pk, '(expect', pad, ')  peak/ideal', corr[pk] / ideal_pk, ' next-highest outside +-8:',
      np.max(np.delete(corr, np.arange(pk - 8, pk + 9))) / corr[pk])
