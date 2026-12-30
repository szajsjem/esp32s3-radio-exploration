import json, sys, numpy as np
fn = sys.argv[1]; keyreg = sys.argv[2] if len(sys.argv) > 2 else "reg"
R = [json.loads(l) for l in open(fn)]
base = [x for x in R if x["tag"] == "base"]
F = ["lev80", "levc0", "img80", "h280", "med", "dci", "dcq", "clip"] if "lev80" in R[0] else ["lev", "img", "h2", "med", "dci", "dcq", "clip"]
B = {k: np.array([b[k] for b in base]) for k in F}
print("baseline n", len(base), " ".join(f"{k} {np.median(B[k]):.1f}±{1.4826*np.median(np.abs(B[k]-np.median(B[k]))):.2f}" for k in F))
TH = {"lev80": 1.5, "levc0": 1.5, "lev": 1.5, "img80": 6, "img": 6, "h280": 6, "h2": 6, "med": 1.5, "dci": 6, "dcq": 6, "clip": 0.02}
for x in R:
    if x["tag"] != "flip": continue
    d = {k: x[k] - np.median(B[k]) for k in F}
    hit = [k for k in F if abs(d[k]) > max(TH[k], 4 * 1.4826 * np.median(np.abs(B[k] - np.median(B[k]))) + 1e-9)]
    if hit:
        reg = f"{x[keyreg]:03x}" if keyreg == "off" else str(x[keyreg])
        print(f"{reg}.{x['bit']:<2d} " + "  ".join(f"{k} {d[k]:+.1f}" for k in hit))
