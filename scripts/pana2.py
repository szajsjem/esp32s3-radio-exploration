"""pana2.py FILE.npy half_kHz steps dwell_us [W] [hop]: fold a PLL-stepped CW chirp on its timetable.
Per window: STFT peak (parabolic), power, spectral flatness. Aligns t0 (slot grid) and the crystal offset, then:
step accuracy per level, the folded settling profile after a step, and off-level windows inside slots."""
import sys, json, numpy as np
fn, half, steps, dwell = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
W = int(sys.argv[5]) if len(sys.argv) > 5 else 32
HOP = int(sys.argv[6]) if len(sys.argv) > 6 else 2
FS = 16e6
x = np.load(fn).astype(np.complex128); n = len(x)
x -= x.mean()
step_hz = 2 * half * 1e3 / max(1, steps - 1)
levels = -half * 1e3 + step_hz * np.arange(steps)
nw = (n - W) // HOP
Z = 4 * W
f = np.empty(nw); pw = np.empty(nw); flat = np.empty(nw)
win = np.hanning(W)
for c0 in range(0, nw, 8192):
    c1 = min(nw, c0 + 8192)
    idx = np.arange(W)[None, :] + HOP * np.arange(c0, c1)[:, None]
    S = np.abs(np.fft.fft(x[idx] * win, Z, axis=1)) ** 2
    S[:, :3] = S[:, 3:4]; S[:, -2:] = S[:, -3:-2]  # LO leakage at DC
    k = S.argmax(1); r = np.arange(c1 - c0)
    a, b, c = S[r, (k - 1) % Z], S[r, k], S[r, (k + 1) % Z]
    den = a - 2 * b + c; den[den == 0] = -1e-12
    d = 0.5 * (a - c) / den
    f[c0:c1] = ((k + d + Z / 2) % Z - Z / 2) * FS / Z
    pw[c0:c1] = b
    flat[c0:c1] = np.exp(np.mean(np.log(S + 1e-9), 1)) / S.mean(1)
tm = (HOP * np.arange(nw) + W / 2) / FS * 1e6
med = np.median(pw)
pdb = 10 * np.log10(pw / med)
strong = pdb > 6
# offset: nearest-level residual of strong windows
res = f[strong][:, None] - levels[None, :]
off = np.median(res[np.arange(res.shape[0]), np.abs(res).argmin(1)])
# slot grid: t0 maximising agreement f ~ levels[slot % steps] + off
period = dwell * steps
best = None
for t0 in np.arange(0, period, 0.25):
    sl = np.floor((tm - t0) / dwell).astype(int) % steps
    e = np.abs(f - (levels[sl] + off))
    sc = np.mean((e < step_hz / 4)[strong])
    if best is None or sc > best[0]: best = (sc, t0)
sc, t0 = best
slot = np.floor((tm - t0) / dwell).astype(int)
lv = slot % steps
ph = (tm - t0) - slot * dwell        # time since the slot's nominal start, us
err = f - (levels[lv] + off)
prev = f - (levels[(lv - 1) % steps] + off)
print(f"{fn}: W {W} ({W/16:.2f} us) hop {HOP/16:.3f} us; tone >6 dB in {100*strong.mean():.0f}% of windows; "
      f"crystal offset {off/1e3:+.1f} kHz; grid t0 {t0:.2f} us, {100*sc:.1f}% of strong windows on the scheduled level")
# step accuracy: interior of the slots (from W after the start to the end)
inner = strong & (ph > W / 16 + 0.5 * dwell * 0) & (ph > min(dwell / 2, W / 16 + 3))
acc = []
for L in range(steps):
    m = inner & (lv == L)
    if m.sum() > 10: acc.append((L, levels[L] / 1e3, np.median(err[m]) / 1e3, np.std(err[m]) / 1e3))
print("level: ideal kHz -> median error kHz (sd):", "  ".join(f"{L}:{fi:+.0f}->{e:+.1f}({s:.0f})" for L, fi, e, s in acc))
# folded settling profile
bins = np.arange(0, dwell + 1e-9, max(0.25, HOP / 16))
print(f"folded over {slot.max()-slot.min()+1} slots; time since the write is due (us): median error to the NEW level, "
      f"share of windows nearer the new level than the old, power dB, flatness")
rows = []
for b0, b1 in zip(bins[:-1], bins[1:]):
    m = strong & (ph >= b0) & (ph < b1)
    if m.sum() < 5: continue
    nearer_new = np.mean(np.abs(err[m]) < np.abs(prev[m]))
    rows.append((b0, np.median(err[m]) / 1e3, nearer_new, np.median(pdb[m]), np.median(flat[m])))
show = [r for r in rows if r[0] < 60 or r[0] > dwell - 3]
pick = show if len(show) < 70 else show[::max(1, len(show) // 70)]
for r in pick:
    print(f"  {r[0]:6.2f}  {r[1]:+8.1f} kHz  new {100*r[2]:5.1f}%  {r[3]:5.1f} dB  flat {r[4]:.3f}")
# settling time: first bin where the median error is within step/10 and stays there
tol = step_hz / 10 / 1e3
st = next((r[0] for i, r in enumerate(rows) if all(abs(q[1]) < tol for q in rows[i:])), None)
print(f"settled (median within +-{tol:.0f} kHz of the new level and staying) from {st} us after the write is due")
# off-level windows inside slots, after settling
if st is not None:
    ins = strong & (ph > st + W / 16) & (ph < dwell - 0.5)
    bad = ins & (np.abs(err) > step_hz / 4)
    print(f"after settling: {bad.sum()} of {ins.sum()} windows ({100*bad.mean()/max(ins.mean(),1e-12):.3f}%) off by > {step_hz/4e3:.0f} kHz; "
          f"of those broadband (flatness > 0.3): {np.sum(bad & (flat > 0.3))}")
    # cluster them into events
    ev = []
    ib = np.where(bad)[0]
    for i in ib:
        if ev and tm[i] - ev[-1][1] < 2: ev[-1][1] = tm[i]; ev[-1][2] += 1
        else: ev.append([tm[i], tm[i], 1])
    print(f"  {len(ev)} events; longest {max((e[1]-e[0] for e in ev), default=0)+W/16:.1f} us (incl. the window);",
          " ".join(f"{e[0]:.0f}us/{e[2]}" for e in ev[:20]))
json.dump({"rows": rows, "t0": t0, "off": off}, open(fn + ".fold.json", "w"))
np.save(fn + ".trk.npy", np.stack([tm, f, pdb, flat]).astype(np.float32))
