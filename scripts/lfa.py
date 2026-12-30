"""lfa.py: step-response features from lf results (LFP: fold phase, mrad, 256 points of 0.25 us; period 64 us)"""
import numpy as np, json, sys
DT = 0.25e-6

def feats(d, show=False):
    P = np.array(d["P"], float) / 1000.0
    n = len(P)
    # periodic: remove the linear trend so that the phase closes over the period
    k = np.arange(n)
    f = np.diff(np.concatenate([P, [P[0] + (P[-1] - P[-2]) + (P[-1]-P[0]) - (P[-1]-P[0])]]))  # placeholder
    # frequency per point (wrap-safe), circular
    dP = np.diff(np.concatenate([P, P[:1]]))
    dP[-1] = np.median(dP)  # the wrap point: unknown slope, fill
    fr = dP / (2 * np.pi * DT)  # Hz
    fr -= np.mean(fr)
    # step edges: the largest positive and negative jumps of a smoothed profile
    sm = np.convolve(np.concatenate([fr[-4:], fr, fr[:4]]), np.ones(5) / 5, "same")[4:-4]
    hi = np.median(fr[fr > 0]); lo = np.median(fr[fr < 0]); mid = (hi + lo) / 2; amp = (hi - lo) / 2
    # rising edge: where fr crosses mid upward (sub-point), falling: downward
    out = {"df": amp}
    for name, sgn in (("up", 1), ("dn", -1)):
        g = sgn * (fr - mid)
        idx = [i for i in range(n) if g[i - 1] < 0 <= g[i] and np.mean(g[i:i + 8]) > 0.5 * amp and np.mean(g[i - 8:i] if i >= 8 else np.r_[g[i-8:], g[:i]]) < -0.5 * amp]
        if not idx:
            out[name] = None; continue
        i = idx[0]
        x = (i - 1) + (0 - g[i - 1]) / (g[i] - g[i - 1])
        seg = np.array([g[(i + j) % n] for j in range(-8, 80)]) / amp  # normalized: -1 before, +1 after
        out[name] = {"t50": x, "seg": seg}
    return out

def summary(d):
    F = feats(d)
    r = {"df": F["df"]}
    for nm in ("up", "dn"):
        s = F[nm]
        if s is None: continue
        seg = s["seg"]  # index 8 = first point past the 50% crossing
        r[nm + "_os"] = seg[8:28].max() - 1          # overshoot (fraction)
        r[nm + "_os_t"] = (np.argmax(seg[8:28])) * 0.25  # us after crossing
        # 10-90 rise: from -0.8 to +0.8 in normalized units
        a = np.argmax(seg > -0.8); b = np.argmax(seg > 0.8)
        r[nm + "_rise"] = (b - a) * 0.25
        # settling to 5%: last index where |seg-1| > 0.05 within 20 us after crossing
        e = np.abs(seg[8:88] - 1)
        bad = np.where(e > 0.1)[0]
        r[nm + "_set10"] = (bad[-1] + 1) * 0.25 if len(bad) else 0.0
        # phase-domain lag: integral of (1 - seg) after crossing + (-1 - seg) before ... in ns
        r[nm + "_area"] = np.sum(1 - seg[8:88]) * 0.25e3  # ns-equivalent of the lag after crossing
    return r

if __name__ == "__main__":
    res = json.load(open(sys.argv[1]))
    for d in res:
        if "P" not in d or float(d.get("snr", -99)) < -10: continue
        F = feats(d); s = summary(d)
        print({k: round(float(v), 3) for k, v in s.items()})
        for nm in ("up", "dn"):
            if F[nm] is not None: print(nm, " ".join(f"{v:+.2f}" for v in F[nm]["seg"][:48]))
