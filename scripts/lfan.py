"""lfan.py LOG.jsonl [N]: compares each config's folded step response with the baselines of the run"""
import sys, json, numpy as np
from lfa import feats
L = [json.loads(l) for l in open(sys.argv[1])]
L = [d for d in L if d.get("ok") and "P" in d]
def vec(d):
    F = feats(d)
    if F["up"] is None or F["dn"] is None: return None
    v = 0.5 * (F["up"]["seg"][:56] + F["dn"]["seg"][:56])
    return v, F
rows = []
for d in L:
    r = vec(d)
    if r is None: d["bad"] = True; continue
    v, F = r
    d["v"] = v; d["dfm"] = F["df"]
    d["upmdn"] = float(np.mean(F["up"]["seg"][8:24] - F["dn"]["seg"][8:24]))
    rows.append(d)
B = [d for d in rows if d["base"]]
V = np.array([d["v"] for d in B]); mu = V.mean(0); sd = V.std(0) + 1e-3
def scal(d): return np.array([d["dfm"] / 1e3, float(d["A"]), float(d["fn"]), float(d["snr"])])
S = np.array([scal(d) for d in B]); smu = S.mean(0); ssd = S.std(0) + 1e-6
print(f"{len(rows)} records, {len(B)} baselines")
print("baseline mean response:", " ".join(f"{x:+.2f}" for x in mu[:40]))
print("baseline sd:          ", " ".join(f"{x:.2f}" for x in sd[:40]))
print("baseline scalars mean df_kHz A fn snr:", np.round(smu, 2), "sd", np.round(ssd, 2))
res = []
for d in rows:
    z = (d["v"] - mu) / sd
    zz = np.sqrt(np.mean(z[4:40] ** 2))
    zs = (scal(d) - smu) / ssd
    d["z"] = zz; d["zs"] = zs
    res.append(d)
N = int(sys.argv[2]) if len(sys.argv) > 2 else 25
res.sort(key=lambda d: -(d["z"] + 0.3 * np.max(np.abs(d["zs"][:2]))))
for d in res[:N]:
    print(f'{d["cfg"]:>10} fl{d["flags"]} b{d["burst"]:4d} z={d["z"]:.2f} zs(df,A,fn,snr)={np.round(d["zs"],1)} cap={d["cap"]} st={d["st"]} snr={d["snr"]} '
          f'peak={d["v"][10:14].mean():+.2f} tail={d["v"][16:24].mean():+.2f}')
