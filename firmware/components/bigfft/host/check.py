"""Compare bf_host output with numpy: python check.py <dir>"""
import sys
import numpy as np

d = sys.argv[1]
def cint(name):
    a = np.fromfile(f"{d}/{name}", np.int16).astype(np.float64)
    return a[0::2] + 1j * a[1::2]

x = cint("x.bin")
n = len(x)
X = np.fromfile(f"{d}/spec.bin", np.float64)
X = X[0::2] + 1j * X[1::2]
R = np.fft.fft(x)
err = np.linalg.norm(X - R) / np.linalg.norm(R)
print(f"forward N={n}: rel. error {err:.2e} ({20*np.log10(err):.1f} dB), peak bin {np.argmax(abs(X))} vs {np.argmax(abs(R))}")

lines = open(f"{d}/c.txt").read().split("\n")
log2n, L, summ = lines[0].split()
xc = cint("xc.bin")
r = np.zeros(n, complex)
r[:2 * int(L)] = cint("r.bin")
corr = np.fft.ifft(np.fft.fft(xc) * np.conj(np.fft.fft(r)))  # corr[t] = sum x[m+t] conj(r[m])
y_ref = n * np.conj(corr)
print(f"sum|y|^2: {float(summ):.4e} vs {np.sum(abs(y_ref)**2):.4e}")
top = np.argsort(-abs(y_ref))[:4]
print("numpy top lags:", [(int(t), f"{abs(y_ref[t])**2:.3e}") for t in top])
for l in lines[1:]:
    if l.startswith("P"):
        _, i, m = l.split(); i = int(i)
        print(f"  peak {i}: {float(m):.4e} (numpy {abs(y_ref[i])**2:.4e})")
    if l.startswith("Q"):
        _, i, a, b = l.split(); i = int(i); v = float(a) + 1j * float(b)
        e = abs(v - y_ref[i]) / max(abs(y_ref).max(), 1e-30)
        print(f"  probe {i}: {v:.4e} vs {y_ref[i]:.4e}  err/peak {e:.1e}")
