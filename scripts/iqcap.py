"""iqcap: raw 16 MS/s IQ capture from chirp_corr (stream + hexd) and a Welch PSD."""
import re, numpy as np
FS = 16e6
def cap(b, L=17):
    b.cmd(f"stream {L} 1 3", until=r"^stream", timeout=30)
    N = 1 << L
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
    z = x[0::2] + 1j * x[1::2]
    return z - z.mean()
def psd(z, NF=1024):
    w = np.hanning(NF); segs = len(z) // NF
    S = np.mean([np.abs(np.fft.fft(z[k*NF:(k+1)*NF] * w))**2 for k in range(segs)], axis=0)
    return np.fft.fftshift(np.fft.fftfreq(NF, 1/FS)), np.fft.fftshift(S)
