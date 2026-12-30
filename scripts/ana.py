"""ana.py FILE.npy L bw : bursts in a capture, matched-filter start, instantaneous frequency vs the ideal chirp."""
import sys, numpy as np
fn, L, bw = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
FS = 16e6
x = np.load(fn).astype(np.complex128)
x -= x.mean()
n = len(x)
print(f"{fn}: clipped samples {np.sum((np.abs(x.real) >= 126) | (np.abs(x.imag) >= 126))}")
B = 16  # 1 us blocks
p = (np.abs(x[: n // B * B]) ** 2).reshape(-1, B).mean(1)
med = np.median(p)
db = 10 * np.log10(p / med + 1e-12)
# events: blocks over +6 dB, gaps <= 2 merged
on = db > 6
ev = []
i = 0
while i < len(on):
    if on[i]:
        j = i
        while j + 1 < len(on) and (on[j + 1] or (j + 3 < len(on) and on[j + 2:j + 4].any())):
            j += 1
        ev.append((i, j - i + 1, db[i:j + 1].max(), 10 * np.log10(p[i:j + 1].mean() / med)))
        i = j + 1
    else:
        i += 1
dur_chirp = 2 * L / FS * 1e6
print(f"noise median {med:.1f} LSB^2 (rms {np.sqrt(med):.1f}); {len(ev)} events over +6 dB; a chirp pair lasts {dur_chirp:.0f} us")
for s, l, pk, mn in ev[:40]:
    print(f"  t {s:6d} us  len {l:4d} us  peak {pk:5.1f} dB  mean {mn:5.1f} dB")

# reference pair at 16 MS/s, as chirp_corr builds it
t = np.arange(L)
ph = 2 * np.pi * bw * (t * t / (2 * L) - 0.5 * t)
up = np.exp(1j * ph)
ref = np.concatenate([up, np.conj(up)])
# matched filter (FFT), find pair starts
N = 1 << int(np.ceil(np.log2(n + 2 * L)))
y = np.fft.ifft(np.fft.fft(x, N) * np.conj(np.fft.fft(ref, N)))[:n]
ym = np.abs(y) ** 2
mmean = ym.mean()
cands = []
ymc = ym.copy()
for _ in range(6):
    k = int(np.argmax(ymc))
    cands.append((k, 10 * np.log10(ymc[k] / mmean)))
    ymc[max(0, k - 4 * L):k + 4 * L] = 0
print("matched filter peaks (start sample, dB over mean):", ", ".join(f"{k}:{d:.1f}" for k, d in cands))

def ideal_f(tt):  # Hz, tt in samples from the pair start
    f = bw * FS * (np.mod(tt, L) / L - 0.5)
    return np.where(tt < L, f, -f)

for k, d in cands:
    if d < 20 or k + 2 * L + 8 > n:
        continue
    seg = x[k:k + 2 * L]
    # instantaneous frequency from the phase step, averaged over w samples
    w = max(2, min(32, L // 16))
    dphi = np.angle(seg[1:] * np.conj(seg[:-1]))
    kern = np.ones(w) / w
    fi = np.convolve(np.unwrap(dphi) if False else dphi, kern, mode="valid") * FS / (2 * np.pi)
    tt = np.arange(len(fi)) + (w - 1) / 2 + 0.5
    fid = ideal_f(tt)
    # offset (crystal) = median difference; exclude wrap regions (|f| near fs/2) and the turn-around
    good = (np.abs(fid) < 0.4 * FS) & (np.abs(np.mod(tt, L) - L / 2) < 0.45 * L)
    err = fi - fid
    off = np.median(err[good])
    rms = np.sqrt(np.mean((err[good] - off) ** 2))
    # dechirp: multiply by conj(ref) and see how pure the tone is (fraction of energy in the strongest 3 bins / per half)
    pur = []
    for h in range(2):
        z = seg[h * L:(h + 1) * L] * np.conj(ref[h * L:(h + 1) * L])
        Z = np.abs(np.fft.fft(z, 8 * L)) ** 2
        kk = int(np.argmax(Z))
        pur.append((np.sum(Z[max(0, kk - 8):kk + 9]) / Z.sum(), (kk if kk < 4 * L else kk - 8 * L) * FS / (8 * L)))
    snr = 10 * np.log10(np.mean(np.abs(seg) ** 2) / med)
    print(f"pair at {k} ({k/FS*1e3:.3f} ms), {d:.1f} dB: in-band SNR {snr:.1f} dB, IF track rms error {rms/1e3:.0f} kHz "
          f"(w {w}), offset {off/1e3:+.1f} kHz; dechirped tone: up {pur[0][1]/1e3:+.1f} kHz ({100*pur[0][0]:.0f}% energy), "
          f"down {pur[1][1]/1e3:+.1f} kHz ({100*pur[1][0]:.0f}%)")
    # a coarse table: IF measured vs ideal at 12 points per half
    pts = np.linspace(0.08, 0.92, 6)
    row = []
    for h in range(2):
        for q in pts:
            idx = int(h * L + q * L - (w - 1) / 2)
            idx = min(max(idx, 0), len(fi) - 1)
            row.append(f"{fi[idx]/1e6:+.2f}/{fid[idx]/1e6:+.2f}")
    print("   IF MHz measured/ideal:", " ".join(row))
