"""ana2.py FILE.npy L bw [W]: CFAR matched filter, then per detected pair: STFT peak track vs ideal, and the
coherent amplitude vs instantaneous frequency (dechirp, remove the offset, average in windows)."""
import sys, json, numpy as np
fn, L, bw = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
W = int(sys.argv[4]) if len(sys.argv) > 4 else max(16, min(256, L // 8))
FS = 16e6
x = np.load(fn).astype(np.complex128)
n = len(x)
# DC: remove a 4096-sample running mean (LO leakage drifts)
k = 4096
cs = np.cumsum(np.concatenate([[0], x]))
idx = np.arange(n)
lo = np.clip(idx - k // 2, 0, n); hi = np.clip(idx + k // 2, 0, n)
x = x - (cs[hi] - cs[lo]) / (hi - lo)
med = np.median(np.abs(x) ** 2)
t = np.arange(L)
up = np.exp(2j * np.pi * bw * (t * t / (2 * L) - 0.5 * t))
ref = np.concatenate([up, np.conj(up)])
N = 1 << int(np.ceil(np.log2(n + 2 * L)))
y = np.fft.ifft(np.fft.fft(x, N) * np.conj(np.fft.fft(ref, N)))[:n]
# per-half matched filters too (an offset moves the halves apart)
yu = np.abs(np.fft.ifft(np.fft.fft(x, N) * np.conj(np.fft.fft(up, N)))[:n]) ** 2
yd = np.abs(np.fft.ifft(np.fft.fft(x, N) * np.conj(np.fft.fft(np.conj(up), N)))[:n]) ** 2
# CFAR: normalise by the energy in the window (|x|^2 summed over 2L) times 2L -> 0..1 (1 = perfect match)
e2 = np.convolve(np.abs(x) ** 2, np.ones(2 * L), mode="full")[2 * L - 1:2 * L - 1 + n]
nc = np.abs(y) ** 2 / (np.maximum(e2, 1e-9) * 2 * L)
ym = np.abs(y) ** 2
ref_lvl = np.mean(ym)
out = []
c = nc.copy()
c[ym < 10 ** 1.6 * ref_lvl] = 0  # 16 dB over the mean
dets = []
while len(dets) < 8:
    i = int(np.argmax(c))
    if c[i] <= 0.02 or i + 2 * L > n: break
    dets.append(i); c[max(0, i - 4 * L):i + 4 * L] = 0
print(f"{fn}: L {L} bw {bw} ({bw*16:.0f} MHz in {L/16:.1f} us), noise {med:.1f} LSB^2; detections: " +
      ", ".join(f"{i} ({i/FS*1e3:.3f} ms, {10*np.log10(ym[i]/ref_lvl):.1f} dB, match {nc[i]:.2f})" for i in dets))

def ideal(tt):
    f = bw * FS * (np.mod(tt, L) / L - 0.5)
    return np.where(tt < L, f, -f)

for i0 in dets[:3]:
    seg = x[i0:i0 + 2 * L]
    z = seg * np.conj(ref)
    # offset from the dechirped halves (they move apart by the timing error; their mean is the offset)
    offs = []
    for h in range(2):
        Z = np.abs(np.fft.fft(z[h * L:(h + 1) * L], 16 * L)) ** 2
        kk = int(np.argmax(Z)); offs.append((kk if kk < 8 * L else kk - 16 * L) * FS / (16 * L))
    df = np.mean(offs)
    # coherent amplitude vs frequency: windows of A samples
    A = max(8, L // 64)
    zz = z * np.exp(-2j * np.pi * np.array([offs[0]] * L + [offs[1]] * L) / FS * np.arange(2 * L))
    amp = []
    for h in range(2):
        for s in range(h * L, (h + 1) * L - A + 1, A):
            amp.append((ideal(np.array([s + A / 2]))[0] / 1e6, np.abs(zz[s:s + A].mean())))
    a = np.array(amp)
    a[:, 1] = 20 * np.log10(a[:, 1] / np.median(a[:, 1]) + 1e-9)
    # bin by 1 MHz
    resp = {}
    for f, v in a:
        resp.setdefault(int(np.floor(f + 0.5)), []).append(v)
    # STFT peak track
    hop = max(1, W // 4)
    tr = []
    for s in range(0, 2 * L - W + 1, hop):
        S = np.abs(np.fft.fft(seg[s:s + W] * np.hanning(W), 4 * W)) ** 2
        S[0] = S[1] = S[-1] = 0
        kk = int(np.argmax(S)); f = (kk if kk < 2 * W else kk - 4 * W) * FS / (4 * W)
        tr.append((s + W / 2, f, ideal(np.array([s + W / 2]))[0] + df))
    tr = np.array(tr)
    err = tr[:, 1] - tr[:, 2]
    errw = (err + FS / 2) % FS - FS / 2
    ok = np.abs(errw) < 2 * FS / W  # within two STFT bins
    print(f"  pair at {i0}: offset {offs[0]/1e3:+.1f}/{offs[1]/1e3:+.1f} kHz (mean {df/1e3:+.1f}); STFT W={W} "
          f"({W/16:.1f} us): {100*ok.mean():.0f}% of windows on the ideal track (+-{2*FS/W/1e6:.2f} MHz), "
          f"rms error of those {np.sqrt(np.mean(errw[ok]**2))/1e3:.0f} kHz")
    print("   response dB by MHz:", " ".join(f"{f:+d}:{np.mean(v):+.1f}" for f, v in sorted(resp.items())))
    out.append({"i0": i0, "track": tr.tolist(), "resp": {f: float(np.mean(v)) for f, v in resp.items()}})
json.dump(out, open(fn + ".json", "w"))
