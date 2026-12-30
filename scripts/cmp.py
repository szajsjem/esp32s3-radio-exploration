"""cmp.py: the I/Q (DAC) chirp vs PLL-stepped chirps, all -6..+6 MHz in 1280 us, against an ideal linear ramp.
Per signal: sweep starts (aligned by dechirp energy), crystal offset, dechirped peak over the median bin, the frequency
error vs the linear ramp folded over sweeps (pulse-pair, B-sample blocks), and a spectrogram excerpt (PNG)."""
import json, zlib, struct, base64, numpy as np
FS = 16e6; P = 20480; HALF = 6e6; B = 8
t = np.arange(P)
ramp_f = -HALF + 2 * HALF * t / P                     # Hz
ramp_ph = 2 * np.pi * np.cumsum(ramp_f) / FS

def load(fn):
    x = np.load(fn).astype(np.complex128); return x - x.mean()

def dechirp_pk(seg):
    F = np.abs(np.fft.fft(seg * np.exp(-1j * ramp_ph))) ** 2
    k = int(F.argmax())
    return 10 * np.log10(F[k] / np.median(F)), (k if k < P // 2 else k - P) * FS / P, F

def align_periodic(x):
    """sweep phase s0 (samples) maximising the mean dechirp peak over whole sweeps"""
    n = len(x)
    def score(s0):
        v = [dechirp_pk(x[s:s + P])[0] for s in range(s0, n - P + 1, P)]
        return np.mean(v)
    best = max(((score(s0), s0) for s0 in range(0, P, 256)))
    s0 = best[1]
    best = max(((score(s), s) for s in range(s0 - 256, s0 + 257, 8)))
    s0 = best[1]
    best = max(((score(s), s) for s in range(s0 - 8, s0 + 9)))
    return best[1] % P

def png_spec(x, a, b, fn):
    W, HOP, Z = 32, 32, 64
    cols = [np.abs(np.fft.fftshift(np.fft.fft(x[s:s + W] * np.hanning(W), Z))) ** 2 for s in range(a, b - W, HOP)]
    S = np.array(cols).T
    db = 10 * np.log10(S / np.median(S)); v = np.clip(db / 22, 0, 1)
    lo = np.array([255, 255, 255]); hi = np.array([0x0f, 0x4a, 0x96])
    img = (lo * (1 - v[..., None]) + hi * v[..., None]).astype(np.uint8)[::-1]
    img = np.repeat(img, 4, axis=0); h, w, _ = img.shape
    raw = b"".join(b"\x00" + img[r].tobytes() for r in range(h))
    ch = lambda tg, d: struct.pack(">I", len(d)) + tg + d + struct.pack(">I", zlib.crc32(tg + d) & 0xffffffff)
    png = b"\x89PNG\r\n\x1a\n" + ch(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + ch(b"IDAT", zlib.compress(raw, 9)) + ch(b"IEND", b"")
    open(fn, "wb").write(png)
    return base64.b64encode(png).decode()

out = {}
for name, fn, starts in (("dac", "dac128.npy", None), ("pll20", "pf20.npy", "periodic"), ("pll400", "pf400.npy", "periodic")):
    x = load(fn); n = len(x)
    if starts == "periodic":
        s0 = align_periodic(x); sw = list(range(s0, n - P + 1, P))
    else:  # DAC: the up halves of the detected pairs (ana2.py: 13885, 334058), refined
        sw = []
        for c in (13885, 334058):
            sw.append(max(((dechirp_pk(x[s:s + P])[0], s) for s in range(c - 16, c + 17)))[1])
    pk = []; offs = []
    acc = np.zeros(P // B - 1, complex)
    for s in sw:
        d, f0, _ = dechirp_pk(x[s:s + P]); pk.append(d); offs.append(f0)
    off = float(np.median(offs))
    for s in sw:
        z = x[s:s + P] * np.exp(-1j * ramp_ph) * np.exp(-2j * np.pi * off * t / FS)
        b = z.reshape(-1, B).sum(1)
        acc += b[1:] * np.conj(b[:-1])
    ferr = np.angle(acc) * FS / (2 * np.pi * B)        # Hz, vs the linear ramp, by time in the sweep
    tt = (np.arange(1, P // B) * B) / 16.0              # us
    inner = (tt > 20) & (tt < 1260)
    rms = float(np.sqrt(np.mean(ferr[inner] ** 2)))
    # spectrogram excerpt: 0.2 ms before a sweep start, 2.6 ms
    a = max(0, sw[0] - 3200) if name == "dac" else sw[0] - 3200 if sw[0] >= 3200 else sw[0] + P - 3200
    png = png_spec(x, a, a + 2600 * 16, f"spec_{name}.png")
    sel = (tt >= 300) & (tt <= 420)
    out[name] = {"sweeps": len(sw), "pk": [round(v, 1) for v in pk], "pk_med": round(float(np.median(pk)), 1),
                 "off_khz": round(off / 1e3, 1), "rms_khz": round(rms / 1e3, 1),
                 "zoom": [[round(float(a_), 2), round(float(b_) / 1e3, 1)] for a_, b_ in zip(tt[sel], ferr[sel])],
                 "png": png}
    print(f"{name}: {len(sw)} sweeps, dechirped peak over median {np.median(pk):.1f} dB (each {', '.join(f'{v:.1f}' for v in pk[:8])}), "
          f"offset {off/1e3:+.1f} kHz, frequency error vs the linear ramp rms {rms/1e3:.1f} kHz")
json.dump(out, open("viz2.json", "w"))
