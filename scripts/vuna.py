import numpy as np, sys, glob
from cap6 import psd, FS
for fn in sys.argv[1:]:
    iq = np.load(fn); S, f = psd(iq, 4096); db = 10*np.log10(S/np.median(S))
    # peaks, 3.9 kHz bins, show top 8 separated by >40 kHz
    order = np.argsort(db)[::-1]; pk = []
    for i in order:
        if abs(f[i]) < 30e3: continue
        if all(abs(f[i]-f[j]) > 60e3 for j in pk): pk.append(i)
        if len(pk) == 8: break
    # width of strongest: span where db > max-10
    print(fn, " ".join(f"{f[i]/1e3:+.0f}k/{db[i]:.0f}" for i in pk))
