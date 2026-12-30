"""pnx.py OUT.jsonl GAIN REPS cfg1 cfg2 ... : COM6 RX loop registers via i2cw, COM7 CW 1 s burst, 2^16 capture, PSD around tone"""
import sys, re, json, time, numpy as np
from lfl import Rig, cmd
out, gain, reps, cfgs = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4:]
rig = Rig(amp=511, freq=2450)
print(cmd(rig.t, f"gain {gain}").strip().splitlines()[1])
N = 1 << 16; FS = 16e6
def grab():
    o = cmd(rig.r, "stream 16 1 3", 20)
    rig.r.reset_input_buffer(); rig.r.write(f"hexd 0 {N}\r".encode())
    buf = bytearray(); last = time.monotonic()
    while True:
        d = rig.r.read(1 << 20)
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
EDGES = [1e3, 3e3, 10e3, 30e3, 100e3, 200e3, 400e3, 700e3, 1.2e6, 2e6]
def psd(iq):
    x = iq - iq.mean(); W = 8192; w = np.hanning(W); S = 0
    for s in range(0, N - W + 1, W // 2): S = S + np.abs(np.fft.fft(x[s:s + W] * w)) ** 2
    S = S / (np.sum(w ** 2) * FS)            # power per Hz
    f = np.fft.fftfreq(W, 1 / FS); k = int(np.argmax(np.where(np.abs(f - 1.55e6) < 100e3, S, 0)))
    pc = S[(k + np.arange(-4, 5)) % W].sum() * FS / W
    res = {"tone_khz": f[k] / 1e3, "c_n0": 10 * np.log10(pc / np.median(S))}
    for a, b in zip(EDGES[:-1], EDGES[1:]):
        m = (np.abs(f - f[k]) >= a) & (np.abs(f - f[k]) < b) & (np.abs(f) > 30e3) & (np.abs(f + f[k]) > 50e3)
        res[f"{a/1e3:g}-{b/1e3:g}k"] = round(10 * np.log10(np.median(S[m]) / pc), 2)
    return res
with open(out, "a") as fo:
    for rep in range(reps):
        for cfg in cfgs:
            cmd(rig.r, "freq 2450")
            for it in ([] if cfg == "-" else cfg.split(",")):
                b, r, v = it[:2], int(it[2:4], 16), it[4:6]
                o = cmd(rig.r, f"i2cw {b} {r} {int(v, 16)}")
            rig.burst(1000); iq = grab(); cmd(rig.r, "freq 2450")
            res = psd(iq); res.update(cfg=cfg, gain=gain, rep=rep)
            fo.write(json.dumps(res) + "\n"); fo.flush()
            print(cfg, " ".join(f"{k}={v:.1f}" if isinstance(v, float) else f"{k}={v}" for k, v in res.items() if k not in ("cfg",)))
