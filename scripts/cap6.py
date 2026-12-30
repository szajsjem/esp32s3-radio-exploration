"""cap6.py: shared COM6 capture + tone analysis for the unlock / mixer tests."""
import re, time, numpy as np
from lfl import cmd
FS = 16e6
def grab(r, n=1 << 16):
    cmd(r, f"stream {n.bit_length()-1} 1 3", 20)
    r.reset_input_buffer(); r.write(f"hexd 0 {n}\r".encode())
    buf = bytearray(); last = time.monotonic()
    while True:
        d = r.read(1 << 20)
        if d: buf += d; last = time.monotonic()
        if bytes(buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > 10: raise RuntimeError("hexd stalled")
    iq = np.zeros(n, np.complex64)
    for ln in re.sub(rb"\x1b\[[0-9;]*[A-Za-z]", b"", bytes(buf)).decode("latin1").split("\n"):
        m = re.match(r"\s*H(\d+) ([0-9a-f]+)", ln)
        if m:
            v = np.frombuffer(bytes.fromhex(m.group(2)), np.int8).reshape(-1, 2).astype(np.float32)
            i0 = int(m.group(1)); iq[i0:i0 + len(v)] = v[:, 0] + 1j * v[:, 1]
    return iq
def i2cr(r, b, reg): return int(re.search(rf" {reg}=([0-9a-f]+)", cmd(r, f"i2cr {b} {reg} 1")).group(1), 16)
def i2cw(r, b, reg, v): cmd(r, f"i2cw {b} {reg} {v:x}")
def psd(iq, W=4096):
    x = iq - iq.mean(); w = np.hanning(W); S = 0
    for s in range(0, len(x) - W + 1, W // 2): S = S + np.abs(np.fft.fft(x[s:s + W] * w)) ** 2
    return np.fft.fftshift(S), np.fft.fftshift(np.fft.fftfreq(W, 1 / FS))
def tone(iq, lo=-8e6, hi=8e6, excl=40e3):
    """strongest line: fine freq (2^16 FFT, parabolic), dB over median, 'width' = fraction of power within +-2 kHz of
    the +-50 kHz window, and FM: rms / pk-pk of 4 us-averaged instantaneous frequency over the capture."""
    x = iq - iq.mean(); n = len(x); w = np.hanning(n); X = np.fft.fft(x * w); P = np.abs(X) ** 2
    f = np.fft.fftfreq(n, 1 / FS); ok = (f > lo) & (f < hi) & (np.abs(f) > excl)
    k = int(np.argmax(np.where(ok, P, 0))); a, b, c = np.log(P[(k - 1) % n] + 1e-9), np.log(P[k]), np.log(P[(k + 1) % n] + 1e-9)
    fk = f[k] + 0.5 * (a - c) / (a - 2 * b + c) * FS / n
    med = np.median(P[ok]); df = FS / n
    near = lambda h: P[np.abs(f - fk) <= h].sum()
    conc = near(2e3) / near(50e3)
    y = x * np.exp(-2j * np.pi * fk * np.arange(n) / FS); L = 64
    y = y[: n // L * L].reshape(-1, L).mean(1); ph = np.unwrap(np.angle(y)); fi = np.diff(ph) / (2 * np.pi * L / FS)
    lvl = 10 * np.log10(near(3 * df) / med)
    return dict(f=float(fk), db=float(lvl), conc=float(conc), fm_rms=float(np.std(fi)), fm_pp=float(np.ptp(fi)),
                drift=float(np.polyfit(np.arange(len(fi)) * L / FS, fi, 1)[0] * 4e-3 if len(fi) > 2 else 0))
