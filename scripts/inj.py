"""inj.py FILE.npy half steps dwell N: put the captured glitch (glitch.npy) into a clean chirp capture at N random
places (one per sweep), then per-slot error and whole-sweep dechirp peak, raw and blanked (|I| or |Q| >= 120 -> zero
from 2 samples before to 24 after)."""
import sys, json, numpy as np
fn, half, steps, dwell, N = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5])
FS = 16e6
J = json.load(open(fn + ".slots.json")); t0, off = J["t0"], J["off"]
x0 = np.load(fn).astype(np.complex128); n = len(x0)
dc = x0.mean()
g = np.load("glitch.npy")          # DC removed, from q3 (160 samples, the glitch at 64)
ns = int(round(dwell * 16)); per = ns * steps
step_hz = 2 * half * 1e3 / max(1, steps - 1)
levels = -half * 1e3 + step_hz * np.arange(steps)
nn = np.arange(n)
k_of = np.floor((nn / 16.0 - t0) / dwell).astype(int)
ph = 2 * np.pi * np.cumsum(levels[k_of % steps] + off) / FS
rng = np.random.default_rng(7)
sw0 = int(round(t0 * 16)) % per
sweeps = list(range(sw0, n - per + 1, per))
pick = rng.choice(len(sweeps), min(N, len(sweeps)), replace=False)
pos = [sweeps[i] + int(rng.integers(200, per - 200)) for i in pick]
x = x0 - dc
xi = x.copy()
for p in pos: xi[p - 64:p + 96] = g   # replace (as the engine does: the samples are lost, not added)
def blank(z):
    zb = z.copy()
    raw = z + dc
    hit = np.where((np.abs(raw.real) >= 120) | (np.abs(raw.imag) >= 120))[0]
    for h in hit: zb[max(0, h - 2):h + 24] = 0
    return zb, len(hit)
xb, nhit = blank(xi)
def slot_err(z, st, L):
    seg = z[st + ns // 3:st + ns] * np.exp(-2j * np.pi * (levels[L] + off) * nn[st + ns // 3:st + ns] / FS)
    bb = seg[: len(seg) // 8 * 8].reshape(-1, 8).sum(1)
    keep = np.abs(bb) > 0
    r = np.sum((bb[1:] * np.conj(bb[:-1]))[keep[1:] & keep[:-1]])
    return np.angle(r) * FS / (2 * np.pi * 8)
s0 = int(np.ceil((-t0 * 16 + ns // 2) / ns))
res = {"clean": [], "glitch": [], "blanked": []}
for p in pos:
    k = int(np.floor((p / 16.0 - t0) / dwell)); st = int(round((t0 + k * dwell) * 16)); L = k % steps
    for name, z in (("clean", x), ("glitch", xi), ("blanked", xb)):
        res[name].append(slot_err(z, st, L))
print(f"{fn}: {len(pos)} glitches put in (one per sweep), blanking found {nhit} clipped samples")
for name in res:
    e = np.array(res[name])
    print(f"  the hit slot, {name:8s}: |freq error| median {np.median(np.abs(e))/1e3:.0f} kHz, over 1/3 step "
          f"({step_hz/3e3:.0f} kHz) in {np.sum(np.abs(e) > step_hz/3)}/{len(e)}")
def sweep_pk(z, s):
    F = np.abs(np.fft.fft(z[s:s + per] * np.exp(-1j * ph[s:s + per]))) ** 2
    return 10 * np.log10(F.max() / np.median(F))
rows = []
for i in pick:
    s = sweeps[i]
    rows.append((sweep_pk(x, s), sweep_pk(xi, s), sweep_pk(xb, s)))
r = np.array(rows)
print(f"  whole sweep dechirped, peak over median bin dB: clean {np.median(r[:,0]):.1f}, with the glitch "
      f"{np.median(r[:,1]):.1f} (worst {r[:,1].min():.1f}), blanked {np.median(r[:,2]):.1f} (worst {r[:,2].min():.1f})")
