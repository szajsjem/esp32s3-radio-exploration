import sys, json, numpy as np
from lfa import feats
L = [json.loads(l) for l in open(sys.argv[1])]
key = sys.argv[2]
rows = {}
base = []
for d in L:
    if not d.get("ok") or "P" not in d: continue
    F = feats(d)
    if F["up"] is None or F["dn"] is None: continue
    v = 0.5 * (F["up"]["seg"][:56] + F["dn"]["seg"][:56])
    f = (v[8], v[9], v[10:14].mean(), v[14:17].mean(), v[17:24].mean(), v[24:56].mean(), F["df"] / 1e3, float(d["A"]) if isinstance(d.get("A"), str) else np.nan)
    if d["base"]: base.append(f)
    elif d["cfg"].startswith(key) and "," not in d["cfg"]:
        rows.setdefault(int(d["cfg"][4:6], 16), []).append(f)
b = np.array(base); print("base  r8 %.2f r9 %.2f peak %.2f fall %.2f tail %.3f late %.3f df %.1f A %.2f" % tuple(np.nanmedian(b, 0)))
for v in sorted(rows):
    a = np.nanmean(np.array(rows[v]), 0)
    print(f"{v:02x} {v:08b} n{len(rows[v])}  r8 {a[0]:+.2f} r9 {a[1]:+.2f} peak {a[2]:.2f} fall {a[3]:.2f} tail {a[4]:.3f} late {a[5]:.3f} df {a[6]:.1f} A {a[7]:.2f}")
