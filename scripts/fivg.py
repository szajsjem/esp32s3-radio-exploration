"""fivg: look for Wi-Fi OFDM (3.2 us CP -> lag 51 at 16 MS/s) at a set of tunings, and the CP-phase step between them.
usage: fivg.py TAG "setup;cmds" "tune1|tune2|..." [K] [L]   (tune = a chirp_corr command, e.g. 'vcohold 2229 -1 -1 2228571')"""
import sys, time, numpy as np
from hl import Board
from iqcap import cap
tag, setup, tunes = sys.argv[1], sys.argv[2], sys.argv[3].split("|")
K = int(sys.argv[4]) if len(sys.argv) > 4 else 6; L = int(sys.argv[5]) if len(sys.argv) > 5 else 19
b = Board(__import__("os").environ.get("RXPORT", "COM14")); time.sleep(0.3)
b.cmd("gain 60", until=r"^gain")
for c in [c for c in setup.split(";") if c.strip()]: print("  ", b.cmd(c.strip(), until=r"^\w", timeout=20)[-1][:120])
def runs(z):
    p = (np.abs(z[:len(z)//16*16])**2).reshape(-1, 16).mean(1); med = np.median(p); hot = p > 4*med
    out = []; i = 0
    while i < len(hot):
        if not hot[i]: i += 1; continue
        j = i
        while j < len(hot) and hot[j]: j += 1
        if j - i >= 40:
            s = z[i*16:j*16]; e = np.sum(np.abs(s)**2)
            c = {l: np.vdot(s[l:], s[:-l]) / e for l in range(40, 65)}
            out.append((j - i, 10*np.log10(e/len(s)/med), c))
        i = j
    return out, med
res = {}
for t in tunes:
    h = b.cmd(t, until=r"^(vf |freq |tone \d)", timeout=30)
    allr, nloud = [], 0
    for k in range(K):
        z = cap(b, L); r, med = runs(z); nloud += len(r); allr += r
    wifi = [r for r in allr if abs(r[2][51]) > 0.12 and max(range(40, 65), key=lambda l: abs(r[2][l])) in (51, 52)]
    ph = np.array([r[2][51] for r in wifi])
    res[t] = ph
    m = np.angle(np.sum(ph / np.abs(ph))) if len(ph) else np.nan
    print(f"{t}: {nloud} loud runs (>=40 us, +6 dB), {len(wifi)} Wi-Fi-like; |c51| {np.median(np.abs(ph)) if len(ph) else 0:.2f}; "
          f"power {np.median([r[1] for r in wifi]) if wifi else 0:.1f} dB; CP phase {np.degrees(m):+.0f} deg (spread {np.degrees(np.std(np.angle(ph*np.exp(-1j*m)))) if len(ph) else 0:.0f})", flush=True)
np.save(f"{tag}_ph.npy", np.array([res[t] for t in tunes], dtype=object), allow_pickle=True)
