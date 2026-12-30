"""banal.py LOG: random sparse combos. Additive model over all free bits (least squares), significant bits, and the
configs the additive model can't explain (interactions or dead receivers)."""
import sys, json, numpy as np
from lfa import feats
free = json.load(open("free.json"))
bits = [(k, i) for k, (v, m) in free.items() for i in range(8) if m >> i & 1]
names = ["pre", "r8", "r9", "peak", "fall", "tail", "late", "df", "A", "fn"]
def fv(d):
    F = feats(d)
    if F["up"] is None or F["dn"] is None: return None
    v = 0.5 * (F["up"]["seg"][:56] + F["dn"]["seg"][:56])
    return np.array([v[2:6].mean(), v[8], v[9], v[10:14].mean(), v[14:17].mean(), v[17:24].mean(), v[24:56].mean(),
                     F["df"] / 1e3, float(d["A"]), float(d["fn"])])
L = [json.loads(l) for l in open(sys.argv[1])]
base = {}; rows = []; dead = []
for d in L:
    if "snr" not in d: continue
    if not d.get("ok"):
        if not d["base"]: dead.append(d)
        continue
    f = fv(d)
    if f is None: dead.append(d); continue
    (base.__setitem__(d["burst"], f) if d["base"] else rows.append((d, f)))
bb = sorted(base)
lb = lambda b: np.nanmedian(np.array([base[k] for k in bb if abs(k - b) <= 6]), 0)
X = []; Y = []; R = []
for d, f in rows:
    x = np.zeros(len(bits) + 1); x[0] = 1
    for part in d["cfg"].split(","):
        k, val = part[:4], int(part[4:6], 16); v0, m = free[k]
        for i in range(8):
            if (val ^ v0) >> i & 1: x[1 + bits.index((k, i))] = 1
    X.append(x); Y.append(f - lb(d["burst"])); R.append(d)
X = np.array(X); Y = np.array(Y)
print(len(R), "combos;", len(dead), "failed captures (tone missing or no fit)")
for j, nm in enumerate(names):
    y = Y[:, j]; b, *_ = np.linalg.lstsq(X, y, rcond=None); r = y - X @ b
    s2 = r @ r / (len(y) - X.shape[1]); se = np.sqrt(np.diag(s2 * np.linalg.pinv(X.T @ X)))
    t = b / se
    sig = [f"{bits[i-1][0]}b{bits[i-1][1]}:{b[i]:+.3f}({t[i]:+.0f})" for i in range(1, len(b)) if abs(t[i]) > 5]
    print(f"{nm:>5}: " + " ".join(sig))
    Y[:, j] = r / np.sqrt(s2)  # standardized residuals
worst = np.argsort(-np.max(np.abs(Y[:, [1, 2, 3, 4, 5, 6, 7]]), 1))[:15]
print("largest residuals vs the additive model (z):")
for i in worst:
    d = R[i]; print(f"  {d['cfg']:<40} snr {d['snr']:>5} " + " ".join(f"{n}{Y[i,j]:+.1f}" for j, n in enumerate(names)))
print("failed:", [(d["cfg"], d.get("snr")) for d in dead][:20])
