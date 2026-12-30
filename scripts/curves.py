"""curves.py LOG [LOG...]: mean step response per config (cfg string), settle/peak/rise; base = '-'"""
import sys, json, numpy as np
from lfa import feats
groups = {}
for fn in sys.argv[1:]:
    for l in open(fn):
        d = json.loads(l)
        if not d.get("ok") or "P" not in d or float(d["snr"]) < -6: continue
        F = feats(d)
        if F["up"] is None or F["dn"] is None: continue
        k = "-" if d["base"] else d["cfg"] + ("/r" if d["flags"] & 1 else "")
        groups.setdefault(k, []).append(0.5 * (F["up"]["seg"][:88] + F["dn"]["seg"][:88]))
t = (np.arange(88) - 8 + 0.5) * 0.25
def stats(m):
    e = np.abs(m[8:] - 1); bad = np.where(e > 0.1)[0]; ts = t[8 + bad[-1] + 1] if len(bad) else 0
    bad2 = np.where(e > 0.04)[0]; ts2 = t[8 + bad2[-1] + 1] if len(bad2) else 0
    pk = m[8:40].max(); tp = t[8 + np.argmax(m[8:40])]
    return pk, tp, ts, ts2
res = []
for k, v in groups.items():
    m = np.mean(v, 0); pk, tp, ts, ts2 = stats(m); res.append((ts, k, len(v), pk, tp, ts2))
res.sort()
for ts, k, n, pk, tp, ts2 in res:
    print(f"{k:>22} n={n:3d} peak {pk:.2f} at {tp:.2f} us (overshoot {100*(pk-1)/2:4.0f}% of step), settle 5% {ts:.2f} us, 2% {ts2:.2f} us")
json.dump({"t": t.tolist(), "curves": {k: np.mean(v, 0).tolist() for k, v in groups.items()}}, open(sys.argv[1] + ".curves.json", "w"))
