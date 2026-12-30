"""raw bus bytes while the TX tone runs: per-bit spectra to find which bits carry the tone"""
import json, sys
from lbsetup import *
def selraw(bytes4, nw=16384):
    cfg = bytes4[0] | bytes4[1] << 6 | bytes4[2] << 12 | bytes4[3] << 18
    o = cmd(r, f"selraw {cfg:x} {nw}", 60)
    rate = float(re.search(r"([\d.]+) MS/s", o).group(1)) * 1e6
    w = np.zeros(nw, np.uint32)
    for m in re.finditer(r"W(\d+)((?: [0-9a-f]{8})+)", o):
        i0 = int(m.group(1)); v = [int(x, 16) for x in m.group(2).split()]; w[i0:i0 + len(v)] = v
    return w, rate
SETS = [(3, 5, 6, 7), (11, 12, 13, 14), (8, 9, 10, 4), (0, 1, 2, 4)]
time.sleep(1.5); cmd(r, "freq 2450")
L = Loop(); store = {}
try:
    for F in (0x80, 0x40):
        L.tone(F)
        for bs in SETS:
            w, rate = selraw(bs); store[f"{F:x}_{bs}"] = (w.tolist(), rate)
            ft = F * F_HZ
            print(f"F={F:#x} ({ft/1e6:.2f} MHz) bytes {bs} rate {rate/1e6:.2f} MS/s")
            for bi, b in enumerate(bs):
                line = []
                for bit in range(8):
                    x = ((w >> (8 * bi + bit)) & 1).astype(float)
                    if x.std() == 0: line.append(f"{bit}:{int(x[0])}  "); continue
                    X = np.abs(np.fft.fft((x - x.mean()) * np.hanning(len(x)))) ** 2; fr = np.fft.fftfreq(len(x), 1 / rate)
                    fa = (ft + rate / 2) % rate - rate / 2
                    k = int(round(fa / rate * len(x))) % len(x); kk = (k + np.arange(-3, 4)) % len(x)
                    km = int(round(-fa / rate * len(x))) % len(x); kn = (km + np.arange(-3, 4)) % len(x)
                    pk = 10 * np.log10(max(X[kk].max(), X[kn].max()) / np.median(X)); fpk = fr[int(np.argmax(X))] / 1e6
                    line.append(f"{bit}:{pk:4.0f}dB")
                print(f"   byte {b:2d}: " + " ".join(line))
finally:
    L.close()
json.dump(store, open("lbk10.json", "w"))
