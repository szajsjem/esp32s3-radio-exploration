"""lbk.py: DAC->ADC loopback via the FE tone generator on COM6 (RF stays in RX mode)."""
import re, sys, time, json, numpy as np, serial
from lfl import op, cmd
r = op("COM6"); r.write(b"\x03\r"); time.sleep(0.4)
N = 1 << 16; FS = 16e6
def grab():
    cmd(r, "stream 16 1 3", 20)
    r.reset_input_buffer(); r.write(f"hexd 0 {N}\r".encode())
    buf = bytearray(); last = time.monotonic()
    while True:
        d = r.read(1 << 20)
        if d: buf += d; last = time.monotonic()
        if bytes(buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > 10: raise SystemExit("hexd stalled")
    iq = np.zeros(N, np.complex64)
    for ln in re.sub(rb"\x1b\[[0-9;]*[A-Za-z]", b"", bytes(buf)).decode("latin1").split("\n"):
        m = re.match(r"\s*H(\d+) ([0-9a-f]+)", ln)
        if m:
            v = np.frombuffer(bytes.fromhex(m.group(2)), np.int8).reshape(-1, 2).astype(np.float32)
            i0 = int(m.group(1)); iq[i0:i0 + len(v)] = v[:, 0] + 1j * v[:, 1]
    return iq
def spec(iq, label, ref=None):
    x = iq - iq.mean(); W = 4096; w = np.hanning(W); S = 0
    for s in range(0, N - W + 1, W // 2): S = S + np.abs(np.fft.fft(x[s:s + W] * w)) ** 2
    S = np.fft.fftshift(S); f = np.fft.fftshift(np.fft.fftfreq(W, 1 / FS)); db = 10 * np.log10(S / np.median(S))
    k = np.argsort(db)[::-1]; pk = []
    for i in k:
        if abs(f[i]) < 40e3: continue
        if all(abs(i - j) > 6 for j in pk): pk.append(i)
        if len(pk) == 6: break
    rms = float(np.sqrt(np.mean(np.abs(iq) ** 2))); dc = iq.mean()
    print(f"{label:34s} rms {rms:5.1f} DC {dc.real:+6.1f}{dc.imag:+6.1f}j  med {10*np.log10(np.median(S)):5.1f} dB  peaks " +
          " ".join(f"{f[i]/1e3:+7.0f}k/{db[i]:4.1f}" for i in pk))
    return db, f
def rd(a): return int(re.search(r"R [0-9a-f]{8}: ([0-9a-f]{8})", cmd(r, f"rd {a:x}")).group(1), 16)
def wr(a, v, m=0xffffffff): return cmd(r, f"wr {a:x} {v:x} {m:x}").strip().splitlines()[1]
def i2cr(b, reg): return int(re.search(rf" {reg}=([0-9a-f]+)", cmd(r, f"i2cr {b} {reg} 1")).group(1), 16)
def i2cw(b, reg, v): cmd(r, f"i2cw {b} {reg} {v:x}")
def pbus(row, col, v=None): return cmd(r, f"pbus {row} {col}" + (f" {v:x}" if v is not None else "")).strip().splitlines()[1]
def reset():
    r.rts = True; time.sleep(0.1); r.rts = False; time.sleep(2.5); r.reset_input_buffer()
