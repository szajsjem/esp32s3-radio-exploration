import sys, json, numpy as np
from lfa import feats
L = [json.loads(l) for l in open(sys.argv[1])]
key = sys.argv[2] if len(sys.argv) > 2 else "6204"
groups = {}
for d in L:
    if not d.get("ok") or "P" not in d or float(d["snr"]) < -6: continue
    if d["base"]: g = "base"
    elif d["cfg"].startswith(key) and "," not in d["cfg"]: g = int(d["cfg"][4:6], 16) & 15
    else: continue
    F = feats(d)
    if F["up"] is None or F["dn"] is None: continue
    groups.setdefault(g, []).append(0.5 * (F["up"]["seg"][:88] + F["dn"]["seg"][:88]))
t = (np.arange(88) - 8 + 0.5) * 0.25
out = {}
for g in ["base"] + list(range(16)):
    if g not in groups: continue
    m = np.mean(groups[g], 0); out[str(g)] = m.tolist()
    # settle: last time |m-1| > 0.1 (i.e. 5% of the 2-unit step) after the crossing
    e = np.abs(m[8:] - 1); bad = np.where(e > 0.1)[0]; ts = t[8 + bad[-1] + 1] if len(bad) else 0
    pk = m[8:40].max(); tp = t[8 + np.argmax(m[8:40])]
    us = np.where(m[8 + np.argmax(m[8:40]):] < 1)[0]
    print(f"{g!s:>4} n={len(groups[g]):3d} peak {pk:.2f} at {tp:.2f} us (overshoot {100*(pk-1)/2:.0f}% of step), settle(5%) {ts:.2f} us, "
          f"10-90% rise {np.interp(0.8, m[4:12], t[4:12]) - np.interp(-0.8, m[2:10], t[2:10]):.2f} us")
json.dump({"t": t.tolist(), "curves": out}, open(f"nib_{key}.json", "w"))
