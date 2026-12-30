"""bitfx.py LOG [flags]: per register, least-squares effect of each free bit on each feature (all values of the
register measured), with t statistics; features relative to the burst's own baseline (drift removed)."""
import sys, json, numpy as np
from lfa import feats
L = [json.loads(l) for l in open(sys.argv[1])]
want_fl = int(sys.argv[2]) if len(sys.argv) > 2 else 0
free = json.load(open("free.json"))
def fv(d):
    F = feats(d)
    if F["up"] is None or F["dn"] is None: return None
    v = 0.5 * (F["up"]["seg"][:56] + F["dn"]["seg"][:56])
    A = float(d["A"]) if isinstance(d.get("A"), str) else np.nan
    return np.array([v[2:6].mean(), v[8], v[9], v[10:14].mean(), v[14:17].mean(), v[17:24].mean(), v[24:56].mean(),
                     F["df"] / 1e3, A, float(d["fn"]), float(d["snr"])])
names = ["pre", "r8", "r9", "peak", "fall", "tail", "late", "df", "A", "fn", "snr"]
base = {}
rows = []
for d in L:
    if not d.get("ok") or "P" not in d: continue
    f = fv(d)
    if f is None: continue
    if d["base"]: base[d["burst"]] = f
    else: rows.append((d, f))
bb = sorted(base)
def local_base(b):
    ks = [k for k in bb if abs(k - b) <= 6]
    return np.nanmedian(np.array([base[k] for k in ks]), 0)
by = {}
for d, f in rows:
    if d["flags"] != want_fl or "," in d["cfg"] or float(d["snr"]) < -6: continue
    k = d["cfg"][:4]
    by.setdefault(k, []).append((int(d["cfg"][4:6], 16), f - local_base(d["burst"])))
for k in sorted(by):
    v0, m = free[k]
    bits = [i for i in range(8) if m >> i & 1]
    X = np.array([[1.0] + [float(((val ^ v0) >> i) & 1) for i in bits] for val, _ in by[k]])
    Y = np.array([f for _, f in by[k]])
    print(f"== {k} (vendor {v0:02x}, {len(Y)} values): effect of flipping each bit (t in brackets), |t|>5 marked")
    for j, nm in enumerate(names):
        y = Y[:, j]; ok = np.isfinite(y)
        if ok.sum() < len(bits) + 3: continue
        b, res, *_ = np.linalg.lstsq(X[ok], y[ok], rcond=None)
        r = y[ok] - X[ok] @ b; s2 = r @ r / max(1, ok.sum() - X.shape[1])
        cov = s2 * np.linalg.pinv(X[ok].T @ X[ok]); se = np.sqrt(np.diag(cov))
        t = b / (se + 1e-12)
        cells = " ".join(f"b{bi}:{b[1+i]:+.3f}({t[1+i]:+.0f}){'*' if abs(t[1+i])>5 else ' '}" for i, bi in enumerate(bits))
        print(f"  {nm:>5} {cells}")
