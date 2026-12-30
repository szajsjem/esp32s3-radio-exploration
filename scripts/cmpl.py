import sys, json, numpy as np
src = open("cmp.py").read()
head = src.split("out = {}")[0]
exec(head)
res = {}
for fn in sys.argv[1:]:
    x = load(fn); n = len(x)
    fm = np.median([dechirp_pk(x[s:s + P])[1] for s in range(0, n - P + 1, P)])
    tau = int(round(((fm - 52e3) / (2 * HALF / P)))) % P
    s0 = (-tau) % P; sw = list(range(s0, n - P + 1, P))
    pk = []; offs = []
    for s in sw:
        v, f, _ = dechirp_pk(x[s:s + P]); pk.append(v); offs.append(f)
    off = float(np.median(offs)); tt = np.arange(P) / 16.0
    acc = np.zeros(P // B - 1, complex)
    # fine: per-sample phase error folded over the 2.5 us step (40 samples) using pulse pairs of 2 samples
    st = np.zeros(40, complex)
    for s in sw:
        z = x[s:s + P] * np.exp(-1j * ramp_ph) * np.exp(-2j * np.pi * off * np.arange(P) / FS)
        b = z.reshape(-1, B).sum(1); acc += b[1:] * np.conj(b[:-1])
        d = z[2:] * np.conj(z[:-2])
        k = (np.arange(2, P) - 1) % 40
        st += np.bincount(k, d.real, 40) + 1j * np.bincount(k, d.imag, 40)
    ferr = np.angle(acc) * FS / (2 * np.pi * B); t2 = (np.arange(1, P // B) * B) / 16.0
    inner = (t2 > 20) & (t2 < 1260)
    rms = float(np.sqrt(np.mean(ferr[inner] ** 2)))
    fstep = np.angle(st) * FS / (2 * np.pi * 2) / 1e3   # kHz vs the ramp, by position within the 2.5 us step
    gl = {}
    for Lw in (1280, 5120, 20480):
        v = []
        for s in sw:
            for q in range(0, P, Lw):
                z = x[s + q:s + q + Lw] * np.exp(-1j * ramp_ph[q:q + Lw])
                F = np.abs(np.fft.fft(z)) ** 2; v.append(10 * np.log10(F.max() / np.median(F)))
        gl[Lw // 16] = round(float(np.mean(v)), 2)
    res[fn] = dict(sweeps=len(sw), pk=round(float(np.median(pk)), 2), off=round(off / 1e3, 1), rms=round(rms / 1e3, 1),
                   gain=gl, step=[round(float(v), 1) for v in fstep], steppp=round(float(fstep.max() - fstep.min()), 1))
    print(fn, {k: v for k, v in res[fn].items() if k != "step"})
    print("  step-folded freq err (kHz):", " ".join(f"{v:+.0f}" for v in fstep))
json.dump(res, open("cmpl.json", "w"))
