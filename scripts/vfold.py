import numpy as np, sys
from cap6 import FS
for fn in sys.argv[1:]:
    iq = np.load(fn); n = len(iq); x = iq - iq.mean(); X = np.fft.fft(x); f = np.fft.fftfreq(n, 1/FS)
    P = np.abs(np.fft.fft(x*np.hanning(n)))**2
    k = np.argmax(np.convolve(P, np.ones(2000), "same") * (np.abs(f) > 100e3)); m = np.abs(f - f[k]) < 700e3
    fc = float((f[m]*P[m]).sum()/P[m].sum())
    X[np.abs(f - fc) > 2.5e6] = 0; y = np.fft.ifft(X) * np.exp(-2j*np.pi*fc*np.arange(n)/FS)
    L = 8; y = y[: n//L*L].reshape(-1, L).mean(1); fi = np.diff(np.unwrap(np.angle(y))) * FS / L / (2*np.pi)
    fs2 = FS/L; F = np.abs(np.fft.rfft((fi-fi.mean())*np.hanning(len(fi))))**2; ff = np.fft.rfftfreq(len(fi), 1/fs2)
    k = np.argmax(np.where(ff > 5e3, F, 0)); r = ff[k]
    # refine rate: maximise fold contrast
    best = None
    for rr in np.linspace(r*0.97, r*1.03, 121):
        ph = (np.arange(len(fi)) * rr / fs2) % 1; b = np.minimum((ph*32).astype(int), 31)
        prof = np.bincount(b, fi, 32) / np.maximum(np.bincount(b, None, 32), 1)
        if best is None or np.ptp(prof) > best[0]: best = (np.ptp(prof), rr, prof)
    pp, rr, prof = best; i0 = np.argmax(prof); prof = np.roll(prof, -i0)
    print(f"{fn:24s} centre {fc/1e3:+8.1f}k rate {rr/1e3:6.1f} kHz  fold p-p {pp/1e3:6.0f} kHz  shape(kHz) " + " ".join(f"{v/1e3:+.0f}" for v in prof[::2]))
