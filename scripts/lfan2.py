"""lfan2.py LOG.jsonl [N] [tag]: robust per-feature z vs the run's baselines; worst configs first"""
import sys, json, numpy as np
from lfa import feats
L = [json.loads(l) for l in open(sys.argv[1])]
tag = sys.argv[3] if len(sys.argv) > 3 else None
L = [d for d in L if d.get("ok") and "P" in d and (tag is None or d.get("tag") == tag)]
rows = []
for d in L:
    F = feats(d)
    if F["up"] is None or F["dn"] is None: continue
    v = 0.5 * (F["up"]["seg"][:56] + F["dn"]["seg"][:56])
    A = d.get("A")
    A = float(A) if isinstance(A, str) else np.nan
    d["f"] = {"pre": v[2:6].mean(), "r8": v[8], "r9": v[9], "peak": v[10:14].mean(), "fall": v[14:17].mean(),
              "tail": v[17:24].mean(), "late": v[24:56].mean(), "df": F["df"] / 1e3, "A": A,
              "fn": float(d["fn"]), "updn": float(np.mean(F["up"]["seg"][8:20] - F["dn"]["seg"][8:20]))}
    d["v"] = v
    rows.append(d)
B = [d for d in rows if d["base"]]
keys = list(rows[0]["f"].keys())
med = {k: np.nanmedian([d["f"][k] for d in B]) for k in keys}
mad = {k: 1.4826 * np.nanmedian([abs(d["f"][k] - med[k]) for d in B]) + 1e-9 for k in keys}
print(f"{len(rows)} records, {len(B)} baselines")
print("baseline median:", {k: round(float(med[k]), 3) for k in keys})
print("baseline MAD:   ", {k: round(float(mad[k]), 3) for k in keys})
for d in rows:
    z = {k: (d["f"][k] - med[k]) / mad[k] for k in keys}
    d["z"] = z
    d["zmax"] = max(abs(z[k]) for k in keys if k not in ("fn",) and np.isfinite(z[k]))
N = int(sys.argv[2]) if len(sys.argv) > 2 else 30
nb = [d for d in rows if not d["base"]]
nb.sort(key=lambda d: -d["zmax"])
print("baselines over 4:", sum(d["zmax"] > 4 for d in B), "of", len(B), "; configs over 4:", sum(d["zmax"] > 4 for d in nb), "of", len(nb))
for d in nb[:N]:
    zz = " ".join(f"{k}{d['z'][k]:+.1f}" for k in keys if np.isfinite(d['z'][k]))
    print(f'{d["cfg"]:>12} fl{d["flags"]} b{d["burst"]:4d} snr={d["snr"]:>5} cap={d["cap"]} st={d["st"]} zmax={d["zmax"]:.1f} | {zz}')
