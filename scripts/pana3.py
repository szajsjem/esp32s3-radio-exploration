"""pana3.py FILE.npy half_kHz steps dwell_us [B]: PLL-stepped CW chirp, slot by slot.
Grid (t0, crystal offset) from a coarse search, then for every slot the signal mixed down by its scheduled level,
cut in B-sample blocks from 1/2 dwell before the slot to its end. Pulse-pair averaged over all slots -> frequency error
and coherence vs time since the slot boundary (the settling shape). Per slot: residual frequency, coherence, and
whether a receiver glitch (broadband power burst) falls in it. Writes FILE.slots.json for plotting."""
import sys, json, numpy as np
fn, half, steps, dwell = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
B = int(sys.argv[5]) if len(sys.argv) > 5 else 8
FS = 16e6
x = np.load(fn).astype(np.complex128); n = len(x)
x -= x.mean()
ns = int(round(dwell * 16))
step_hz = 2 * half * 1e3 / max(1, steps - 1)
levels = -half * 1e3 + step_hz * np.arange(steps)
nn = np.arange(n)

# receiver glitches: 1 us blocks whose power is > 12 dB over the running median, broadband (no single strong bin)
P = (np.abs(x[: n // 16 * 16]) ** 2).reshape(-1, 16).mean(1)
medP = np.median(P)
gl = np.where(P > medP * 10 ** 1.2)[0]
gl_ev = []
for g in gl:
    if gl_ev and g - gl_ev[-1][1] <= 2: gl_ev[-1][1] = g
    else: gl_ev.append([g, g])

def slot_energy(t0, off, use=None):
    """sum over slots of |sum of the mixed slot interior|^2 (the last 2/3 of the slot)."""
    tot = 0.0
    s0 = int(np.ceil(-t0 / dwell))
    k = 0
    while True:
        a = int(round((t0 + (s0 + k) * dwell) * 16)); b = a + ns
        if b > n: break
        if a >= 0 and (use is None or k % use == 0):
            L = (s0 + k) % steps
            i0 = a + ns // 3
            seg = x[i0:b] * np.exp(-2j * np.pi * (levels[L] + off) * nn[i0:b] / FS)
            tot += np.abs(seg.sum()) ** 2
        k += 1
    return tot

# coarse: t0 over one dwell (the sweep phase comes from a sawtooth fit on 4 us windows), offset +-150 kHz
W = 64; Z = 256
cent = []
for s in range(0, n - W, 16):
    S = np.abs(np.fft.fft(x[s:s + W] * np.hanning(W), Z)) ** 2; S[:3] = 0; S[-2:] = 0
    k = S.argmax(); cent.append(((s + W / 2) / 16, ((k + Z / 2) % Z - Z / 2) * FS / Z))
cent = np.array(cent)
period = dwell * steps
best = (-1, 0)
for ph in np.arange(0, period, dwell / 4):
    sl = np.floor((cent[:, 0] - ph) / dwell).astype(int) % steps
    sc = np.mean(np.abs(cent[:, 1] - levels[sl]) < max(1.5 * step_hz, 200e3))
    if sc > best[0]: best = (sc, ph)
t0c = best[1]
best = (-1, 0, 0)
for t0 in np.arange(t0c - dwell / 2, t0c + dwell / 2, dwell / 16):
    for off in np.arange(-150e3, 150e3 + 1, 15e3):
        e = slot_energy(t0, off, use=7)
        if e > best[0]: best = (e, t0, off)
_, t0, off = best
for t0r, offr in [(t0, off)]:
    pass
best = (-1, t0, off)
for t1 in np.arange(t0 - dwell / 16, t0 + dwell / 16 + 1e-9, 0.125):
    for o1 in np.arange(off - 15e3, off + 15e3 + 1, 2.5e3):
        e = slot_energy(t1, o1, use=3)
        if e > best[0]: best = (e, t1, o1)
_, t0, off = best
print(f"{fn}: {steps} steps of {step_hz/1e3:.1f} kHz, dwell {dwell} us; grid t0 {t0:.3f} us (slot boundaries as seen), "
      f"crystal offset {off/1e3:+.1f} kHz; receiver glitches (1 us blocks > +12 dB): {len(gl_ev)} events")

# slot by slot
pre = ns // 2
nb = (pre + ns) // B
s0 = int(np.ceil((-t0 * 16 + pre) / ns))
acc_r = np.zeros(nb - 1, complex); acc_m = np.zeros(nb - 1); acc_p = np.zeros(nb)
slots = []
k = s0
while True:
    a = int(round((t0 + k * dwell) * 16))
    if a + ns > n: break
    L = k % steps
    seg = x[a - pre:a - pre + nb * B] * np.exp(-2j * np.pi * (levels[L] + off) * nn[a - pre:a - pre + nb * B] / FS)
    b = seg.reshape(nb, B).sum(1)
    pp = b[1:] * np.conj(b[:-1])
    acc_r += pp; acc_m += np.abs(pp); acc_p += np.abs(b) ** 2
    # per slot: interior (after 1/3) frequency error, coherence; glitch overlap
    inn = b[(pre + ns // 3) // B:]
    r = np.sum(inn[1:] * np.conj(inn[:-1]))
    coh = np.abs(inn.sum()) ** 2 / (len(inn) * np.sum(np.abs(inn) ** 2) + 1e-12)
    fe = np.angle(r) * FS / (2 * np.pi * B)
    g = any(ev[0] * 16 < a + ns and ev[1] * 16 + 16 > a for ev in gl_ev)
    slots.append((k, L, a / 16, fe, coh, g))
    k += 1
fe = np.array([s[3] for s in slots]); coh = np.array([s[4] for s in slots]); gfl = np.array([s[5] for s in slots])
tt = (np.arange(1, nb) * B - pre) / 16.0  # us since the slot boundary (block end)
ferr = np.angle(acc_r) * FS / (2 * np.pi * B)
c = np.abs(acc_r) / (acc_m + 1e-12)
pw = 10 * np.log10(acc_p[1:] / np.median(acc_p))
print(f"{len(slots)} slots folded. time since the boundary (us): mean frequency error vs the new level (kHz), "
      f"pulse-pair coherence, power dB:")
for i in range(len(tt)):
    if tt[i] < -6 or (tt[i] > 10 and i % 4): continue
    print(f"  {tt[i]:+6.2f}  {ferr[i]/1e3:+8.1f}  {c[i]:.3f}  {pw[i]:+5.1f}")
# per slot statistics
print(f"per slot (interior, after 1/3 of the dwell): frequency error median {np.median(fe)/1e3:+.1f} kHz, "
      f"IQR {np.subtract(*np.percentile(fe,[75,25]))/1e3:.1f} kHz; coherence median {np.median(coh):.2f}")
bad = (np.abs(fe - np.median(fe)) > step_hz / 3) | (coh < 0.3 * np.median(coh))
print(f"slots off their level (> 1/3 step) or incoherent: {bad.sum()} of {len(slots)} ({100*bad.mean():.2f}%); "
      f"slots with a receiver glitch: {gfl.sum()}, of them bad: {np.sum(bad & gfl)}")
per_level = [np.median(fe[[s[1] == L for s in slots]]) / 1e3 for L in range(steps)]
print("per-level median error kHz:", " ".join(f"{v:+.0f}" for v in per_level))
json.dump({"tt": tt.tolist(), "ferr": ferr.tolist(), "coh": c.tolist(), "pw": pw.tolist(), "t0": t0, "off": off,
           "fe": fe.tolist(), "slotcoh": coh.tolist(), "glitch": gfl.tolist(), "levels": levels.tolist(),
           "per_level": per_level, "gl_ev": gl_ev}, open(fn + ".slots.json", "w"))
