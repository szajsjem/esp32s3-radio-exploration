"""gana.py FILE.npy half_kHz steps dwell_us: short receiver glitches during a PLL-stepped chirp, and what they do.
Needs FILE.slots.json from pana3.py (grid t0, offset, per-slot errors)."""
import sys, json, numpy as np
fn, half, steps, dwell = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
FS = 16e6
J = json.load(open(fn + ".slots.json"))
t0, off = J["t0"], J["off"]
x = np.load(fn).astype(np.complex128); n = len(x)
x -= x.mean()
ns = int(round(dwell * 16))
step_hz = 2 * half * 1e3 / max(1, steps - 1)
levels = -half * 1e3 + step_hz * np.arange(steps)
P = (np.abs(x[: n // 16 * 16]) ** 2).reshape(-1, 16).mean(1)
med = np.median(P)
dB = 10 * np.log10(P / med)
hot = np.where(dB > 12)[0]
ev = []
for g in hot:
    if ev and g - ev[-1][1] <= 2: ev[-1][1] = g
    else: ev.append([g, g])
short = [e for e in ev if e[1] - e[0] + 1 <= 16]
long_ = [e for e in ev if e[1] - e[0] + 1 > 16]
print(f"{fn}: {len(short)} short events (<= 16 us), {len(long_)} long (2.4 GHz packets, {[e[1]-e[0]+1 for e in long_]} us)")
for a, b in short:
    seg = x[a * 16:(b + 1) * 16]
    S = np.abs(np.fft.fft(seg, 64)) ** 2
    flat = np.exp(np.mean(np.log(S + 1e-9))) / S.mean()
    fine = np.abs(x[a * 16 - 32:(b + 1) * 16 + 32]) ** 2
    fb = (fine.reshape(-1, 4).mean(1) / med)
    above = np.where(10 * np.log10(fb) > 6)[0]
    dur = (above[-1] - above[0] + 1) * 0.25 if len(above) else 0
    print(f"  at {a} us: {dur:.2f} us over +6 dB (0.25 us blocks), peak {dB[a:b+1].max():.1f} dB (1 us), "
          f"{10*np.log10(fb.max()):.1f} dB (0.25 us); spectral flatness {flat:.2f} (1 = white)")
# slots hit by a short glitch: their per-slot error / coherence vs the rest
fe = np.array(J["fe"]); coh = np.array(J["slotcoh"])
nsl = len(fe)
s0 = int(np.ceil((-t0 * 16 + ns // 2) / ns))
starts = np.array([int(round((t0 + (s0 + k) * dwell) * 16)) for k in range(nsl)])
hit = np.array([any(a * 16 < st + ns and (b + 1) * 16 > st for a, b in short) for st in starts])
inlong = np.array([any(a * 16 < st + ns and (b + 1) * 16 > st for a, b in long_) for st in starts])
bad = (np.abs(fe - np.median(fe)) > step_hz / 3) | (coh < 0.3 * np.median(coh))
clean = ~hit & ~inlong
print(f"slots: {nsl}; bad (> 1/3 step off or incoherent): clean {bad[clean].sum()}/{clean.sum()} "
      f"({100*bad[clean].mean():.1f}%), hit by a short glitch {bad[hit].sum()}/{hit.sum()}, in a 2.4 GHz packet "
      f"{bad[inlong].sum()}/{inlong.sum()}")
if hit.any():
    print("  glitch slots: freq error kHz / coherence:", " ".join(f"{fe[i]/1e3:+.0f}/{coh[i]:.2f}" for i in np.where(hit)[0]))
    # the same slots with the glitch blocks blanked (zeroed) before the estimate
    xb = x.copy()
    for a, b in short: xb[max(0, a * 16 - 16):(b + 2) * 16] = 0
    nn = np.arange(n)
    out = []
    for i in np.where(hit)[0]:
        st = starts[i]; L = (s0 + i) % steps
        seg = xb[st + ns // 3:st + ns] * np.exp(-2j * np.pi * (levels[L] + off) * nn[st + ns // 3:st + ns] / FS)
        bb = seg[: len(seg) // 8 * 8].reshape(-1, 8).sum(1)
        keep = np.abs(bb) > 0
        r = np.sum((bb[1:] * np.conj(bb[:-1]))[keep[1:] & keep[:-1]])
        out.append(f"{np.angle(r)*FS/(2*np.pi*8)/1e3:+.0f}")
    print("  same slots, glitch blanked: freq error kHz:", " ".join(out))
# whole sweeps: dechirp with the ideal staircase (phase-continuous), FFT, peak over median
nn = np.arange(n)
k_of = np.floor((nn / 16.0 - t0) / dwell).astype(int)
fref = levels[k_of % steps] + off
ph = 2 * np.pi * np.cumsum(fref) / FS
zd = x * np.exp(-1j * ph)
zb = zd.copy()
for a, b in short: zb[max(0, a * 16 - 16):(b + 2) * 16] = 0
per = ns * steps
first = int(np.ceil(t0 * 16 / per)) if t0 > 0 else 0
rows = []
sw0 = int(round(t0 * 16)) % per
for s in range(sw0, n - per + 1, per):
    has_s = any(a * 16 < s + per and (b + 1) * 16 > s for a, b in short)
    has_l = any(a * 16 < s + per and (b + 1) * 16 > s for a, b in long_)
    vals = []
    for z in (zd, zb):
        F = np.abs(np.fft.fft(z[s:s + per])) ** 2
        vals.append(10 * np.log10(F.max() / np.median(F)))
    rows.append((s / 16e3, has_s, has_l, vals[0], vals[1]))
r = np.array([(v[3], v[4]) for v in rows]); hs = np.array([v[1] for v in rows]); hl = np.array([v[2] for v in rows])
print(f"whole sweeps ({per/16:.0f} us) dechirped: peak over median bin, dB: clean {np.median(r[~hs & ~hl,0]):.1f} "
      f"(min {r[~hs & ~hl,0].min():.1f}, n {np.sum(~hs & ~hl)})"
      + (f"; with a short glitch {', '.join(f'{v:.1f}' for v in r[hs,0])} -> blanked {', '.join(f'{v:.1f}' for v in r[hs,1])}" if hs.any() else "")
      + (f"; with a 2.4 GHz packet median {np.median(r[hl,0]):.1f} (min {r[hl,0].min():.1f}, n {hl.sum()})" if hl.any() else ""))
