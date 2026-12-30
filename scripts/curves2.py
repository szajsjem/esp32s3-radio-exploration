import sys, json, numpy as np
from fit2 import fit
C = json.load(open(sys.argv[1])); t = np.array(C["t"])
rows = []
for k, m in C["curves"].items():
    r = fit(t, np.array(m)); rows.append((r["settle5"], k, r))
rows.sort()
for ts, k, r in rows:
    print(f"{k:>22} settle5 {ts:5.2f} us  decay a {r['a']:.2f}/us  ring f {r['f']*1e3:4.0f} kHz  B {r['B']:.2f}  fit rms {r['rms']:.3f}")
