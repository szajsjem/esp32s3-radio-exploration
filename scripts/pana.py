"""pana.py FILE.npy half_kHz steps dwell_us [W]: follow a PLL-stepped CW chirp in the capture."""
import sys, numpy as np
fn, half, steps, dwell = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
W = int(sys.argv[5]) if len(sys.argv) > 5 else 32
FS = 16e6; HOP = 4
x = np.load(fn).astype(np.complex128); n = len(x)
x -= x.mean()
levels = (-half + 2 * half * np.arange(steps) / max(1, steps - 1)) * 1e3
nw = (n - W) // HOP
idx = np.arange(W)[None, :] + HOP * np.arange(nw)[:, None]
Z = 4 * W
S = np.abs(np.fft.fft(x[idx] * np.hanning(W), Z, axis=1)) ** 2
S[:, :2] = 0; S[:, -2:] = 0            # LO leakage at DC
k = S.argmax(1)
# parabolic interpolation
a, b, c = S[np.arange(nw), (k - 1) % Z], S[np.arange(nw), k], S[np.arange(nw), (k + 1) % Z]
d = 0.5 * (a - c) / np.where(a - 2 * b + c == 0, -1e-12, a - 2 * b + c)
f = ((k + d + Z / 2) % Z - Z / 2) * FS / Z
pw = b / np.median(S)
tm = (HOP * np.arange(nw) + W / 2) / FS * 1e6  # us
strong = 10 * np.log10(pw) > 10
print(f"{fn}: {nw} windows of {W} ({W/16:.1f} us, hop {HOP/16:.2f} us); tone >10 dB in {100*strong.mean():.0f}% of them")
if strong.sum() < 50: sys.exit()
# crystal offset: the median distance of strong windows to the nearest level
dist = f[strong][:, None] - levels[None, :]
near = dist[np.arange(dist.shape[0]), np.abs(dist).argmin(1)]
off = np.median(near)
lv = levels + off
dd = f[:, None] - lv[None, :]
li = np.abs(dd).argmin(1); err = dd[np.arange(nw), li]
tol = max(60e3, 2 * half * 1e3 / max(1, steps - 1) / 4)
on = strong & (np.abs(err) < tol)
print(f"offset {off/1e3:+.1f} kHz; {100*on[strong].mean():.1f}% of strong windows within +-{tol/1e3:.0f} kHz of a step level; "
      f"rms error on level {np.sqrt(np.mean(err[on]**2))/1e3:.1f} kHz")
# runs of the same level
runs = []
i = 0
lab = np.where(on, li, -1)
while i < nw:
    j = i
    while j + 1 < nw and lab[j + 1] == lab[i]: j += 1
    runs.append((lab[i], tm[i], tm[j], j - i + 1)); i = j + 1
lvl_runs = [r for r in runs if r[0] >= 0 and r[3] * HOP / 16 >= 0.5]
# step sequence check: consecutive level runs should go +1 (or wrap steps-1 -> 0)
seq = [r[0] for r in lvl_runs]
good = sum(1 for p, q in zip(seq, seq[1:]) if q == (p + 1) % steps)
bad = [(p, q) for p, q in zip(seq, seq[1:]) if q != (p + 1) % steps]
print(f"{len(lvl_runs)} level runs; consecutive pairs in order {good}/{max(1,len(seq)-1)}; out of order: {bad[:12]}")
# transitions: gap between the end of one level run and the start of the next
gaps = np.array([lvl_runs[m + 1][1] - lvl_runs[m][2] for m in range(len(lvl_runs) - 1)])
durs = np.array([r[2] - r[1] for r in lvl_runs[1:-1]])
if len(gaps):
    print(f"gap between levels (us, window-limited {W/16:.1f}): median {np.median(gaps):.2f}, p90 {np.percentile(gaps,90):.2f}, max {gaps.max():.2f}")
    print(f"time on a level (us): median {np.median(durs):.1f} (nominal dwell {dwell:.0f} minus the window), min {durs.min():.1f}, max {durs.max():.1f}")
# off-level strong windows outside the transition gaps: excursions
exc = strong & ~on
print(f"strong windows off every level: {exc.sum()} ({100*exc.mean():.2f}% of all); largest error {np.abs(err[exc]).max()/1e3 if exc.any() else 0:.0f} kHz")
# a short excerpt
s0 = np.argmax(strong)
print("excerpt t_us:f_kHz(level) ", " ".join(f"{tm[i]:.1f}:{f[i]/1e3:+.0f}({lab[i]})" for i in range(s0, min(nw, s0 + 4 * int(dwell * 16 / HOP)), max(1, int(dwell * 16 / HOP) // 6))))
np.save(fn + ".track.npy", np.stack([tm, f, 10 * np.log10(pw), lab]))
