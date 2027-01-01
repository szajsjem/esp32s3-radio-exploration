"""cpcorr: in each loud run (>=40 us, >6 dB over the median), normalized lag correlation |sum z z*(n+L)|/sum|z|^2
for L = 40..64 and LTE-ish 1060..1075; Wi-Fi OFDM (3.2 us + 0.8 us GI) peaks at L = 51.2 (16 MS/s)."""
import sys, glob, numpy as np
for tag in sys.argv[1:]:
    rows = []
    for fn in sorted(glob.glob(f"{tag}_[0-9].npy")):
        x = np.load(fn).astype(np.float32); z = x[0::2] + 1j*x[1::2]; z -= z.mean()
        p = (np.abs(z[:len(z)//16*16])**2).reshape(-1, 16).mean(1); med = np.median(p)
        hot = p > 4*med
        i = 0
        while i < len(hot):
            if hot[i]:
                j = i
                while j < len(hot) and hot[j]: j += 1
                if j - i >= 40:
                    s = z[i*16:j*16]; e = np.sum(np.abs(s)**2)
                    c = {L: abs(np.vdot(s[L:], s[:-L])) / e for L in list(range(40, 65)) + [1066, 1067, 1068]}
                    rows.append((fn[-5], i, j - i, c))
                i = j
            else: i += 1
    print(f"== {tag}: {len(rows)} runs >= 40 us")
    for r in rows[:14]:
        c = r[3]; Lb = max(range(40, 65), key=lambda L: c[L])
        print(f"  cap {r[0]} @{r[1]:6d}us {r[2]:4d}us  c51 {c[51]:.3f} c52 {c[52]:.3f} c45 {c[45]:.3f} c60 {c[60]:.3f} best L {Lb} ({c[Lb]:.3f})  c1067 {c[1067]:.3f}")
