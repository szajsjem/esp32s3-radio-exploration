"""fit2.py: damped-oscillation fit of a normalized step response after the crossing:
m(t) = 1 + exp(-a t) (c1 cos(w t) + c2 sin(w t)),  t in [0.6, 16] us. Returns a (1/us), f = w/2pi (MHz), B, settle5"""
import numpy as np
A_GRID = np.linspace(0.1, 3.0, 59); W_GRID = 2 * np.pi * np.linspace(0.0, 0.8, 81)
def fit(t, m, t0=0.6, t1=16.0):
    s = (t >= t0) & (t <= t1); tt = t[s]; y = m[s] - 1
    best = None
    for a in A_GRID:
        e = np.exp(-a * tt)
        for w in W_GRID:
            X = np.stack([e * np.cos(w * tt), e * np.sin(w * tt)], 1)
            c, *_ = np.linalg.lstsq(X, y, rcond=None)
            r = y - X @ c; sse = r @ r
            if best is None or sse < best[0]: best = (sse, a, w, c)
    sse, a, w, c = best
    B = np.hypot(*c)
    ts = max(0.0, np.log(B / 0.1) / a) if B > 0.1 else 0.0
    return {"a": a, "f": w / 2 / np.pi, "B": B, "settle5": ts, "rms": np.sqrt(sse / s.sum())}
