import numpy as np, sys, json
from cap6 import FS
def fm(iq, fc, bw=1.2e6, L=4):
    n = len(iq); x = iq - iq.mean(); X = np.fft.fft(x); f = np.fft.fftfreq(n, 1/FS)
    X[np.abs(f - fc) > bw] = 0; y = np.fft.ifft(X) * np.exp(-2j*np.pi*fc*np.arange(n)/FS)
    y = y[: n//L*L].reshape(-1, L).mean(1); fi = np.diff(np.unwrap(np.angle(y))) * FS / L / (2*np.pi)
    fs2 = FS / L; F = np.abs(np.fft.rfft((fi - fi.mean()) * np.hanning(len(fi))))**2; ff = np.fft.rfftfreq(len(fi), 1/fs2)
    ok = ff > 5e3; k = np.argmax(np.where(ok, F, 0))
    return fi, ff[k], np.std(fi), np.percentile(fi, 1), np.percentile(fi, 99)
for fn in sys.argv[1:]:
    iq = np.load(fn); n = len(iq); X = np.abs(np.fft.fft((iq-iq.mean())*np.hanning(n)))**2; f = np.fft.fftfreq(n, 1/FS)
    # centre = power centroid of the strongest +-600 kHz cluster
    k = np.argmax(np.convolve(X, np.ones(2000), "same") * (np.abs(f) > 100e3)); fc = f[k]
    m = np.abs(f - fc) < 700e3; fc = float((f[m]*X[m]).sum()/X[m].sum())
    fi, fper, sd, p1, p99 = fm(iq, fc)
    print(f"{fn:26s} centre {fc/1e3:+8.1f}k  FM rms {sd/1e3:6.1f}k  1-99% {p1/1e3:+6.0f}..{p99/1e3:+6.0f}k  strongest FM rate {fper/1e3:6.1f} kHz")
