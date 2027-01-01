"""combcap: freq LO, stream 2^L packed, hexd it, Welch PSD on the PC; report the comb level at -n*P/6 mod 8 MHz
for every n, summed over LO steps (a real response shows at every step)."""
import sys, re, time, numpy as np
from hl import Board
import argparse
ap = argparse.ArgumentParser()
ap.add_argument("los"); ap.add_argument("--pre", default=""); ap.add_argument("--L", type=int, default=18)
ap.add_argument("--P", default="auto"); ap.add_argument("--save", default="")
a = ap.parse_args()
los = [float(x) for x in a.los.split(",")]
b = Board(__import__("os").environ.get("RXPORT", "COM6")); time.sleep(0.5)
def run(c, until, t=20):
    return b.cmd(c, until=until, timeout=t)
run("gain 60", r"^gain")
FS = 16e6; NF = 4096
tab = {}
specs = []
for lo in los:
    print(run(f"freq {int(lo)}", r"^freq")[-1])
    for pc in [p for p in a.pre.split(";") if p.strip()]:
        print("  ", run(pc.strip(), r"^\w", 5)[-1])
    st = run(f"stream {a.L} 1 3", r"^stream", 30)
    N = 1 << a.L
    b.s.reset_input_buffer(); b.buf = b""
    b.s.write(f"hexd 0 {N}\r".encode())
    raw = {}
    for l in b.lines(60):
        m = re.match(r"H(\d+) ([0-9a-f]+)", l)
        if m:
            i0 = int(m.group(1)); h = m.group(2)
            raw[i0] = np.frombuffer(bytes.fromhex(h), dtype=np.int8)
            if i0 + len(h) // 4 >= N: break
    x = np.concatenate([raw[k] for k in sorted(raw)]).astype(np.float32)
    z = x[0::2] + 1j * x[1::2]   # I high byte first in hex = byte order I,Q
    z -= z.mean()
    w = np.hanning(NF)
    segs = len(z) // NF
    S = np.mean([np.abs(np.fft.fft(z[k*NF:(k+1)*NF] * w))**2 for k in range(segs)], axis=0)
    S = np.fft.fftshift(S); f = np.fft.fftshift(np.fft.fftfreq(NF, 1/FS))
    med = np.median(S); db = 10*np.log10(S/med)
    P = lo*1.2 if lo < 2250 else lo
    if a.P != "auto": P = lo * float(a.P)
    specs.append((lo, P, db))
    for n in range(-24, 25):
        if n == 0: continue
        o = (-n * P * 1e6 / 6) % 8e6
        lv = []
        for oo in (o, o - 8e6):
            if abs(oo) < 40e3 or abs(abs(oo) - 8e6) < 40e3: continue
            k = np.argmin(abs(f - oo)); lv.append(db[max(k-1,0):k+2].max())
        tab.setdefault(n, []).append(max(lv) if lv else np.nan)
print("n   " + " ".join(f"{lo:>7.0f}" for lo in los))
for n in sorted(tab):
    v = tab[n]
    if n in (1,-1,2,-2,3,-3,5,6,-7,7,9,-10,-11,13) or np.nanmedian(v) > 6:
        print(f"{n:+3d} " + " ".join(f"{x:7.1f}" for x in v))
if a.save: np.save(a.save, np.array([s[2] for s in specs])); np.save(a.save.replace(".npy","_tab.npy"), np.array([[n]+list(tab[n]) for n in sorted(tab)]))
