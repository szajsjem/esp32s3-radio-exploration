"""pncp.py OUT REPS cfg...: RX (COM6 chirp_corr) phase noise around a CW tone from COM7 (hacklora_tx cw 1500, step 8,
1 s bursts, 10x period), per RX register config "62r4=37,62r8=40" or "-"."""
import sys, re, json, time, numpy as np
sys.path.insert(0, "C:/mega/Projects/modem/esp32s3-radio-exploration/scripts"); sys.path.insert(0, "C:/mega/Projects/modem/hacklora-esp32-s3/tools")
from lfl import op, cmd
from hl import Board
out, reps, cfgs = sys.argv[1], int(sys.argv[2]), sys.argv[3:]
r = op("COM6"); r.write(b"\x03\r"); time.sleep(0.3)
t = Board("COM7")
print(t.cmd("freq 2450", until=r"^freq \d+:", timeout=3)[-1]); print(t.cmd("gain 8", until=r"^gain \d+:", timeout=3)[-1])
print(t.cmd("amp 300", until=r"^amp \d+:", timeout=3)[-1])
N = 1 << 16; FS = 16e6
def grab():
    cmd(r, "stream 16 1 3", 20)
    r.reset_input_buffer(); r.write(f"hexd 0 {N}\r".encode()); buf = bytearray(); last = time.monotonic()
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
EDGES = [1e3, 3e3, 10e3, 30e3, 100e3, 200e3, 400e3, 700e3]
def psd(iq):
    x = iq - iq.mean(); W = 8192; w = np.hanning(W); S = 0
    for s in range(0, N - W + 1, W // 2): S = S + np.abs(np.fft.fft(x[s:s + W] * w)) ** 2
    S = S / (np.sum(w ** 2) * FS); f = np.fft.fftfreq(W, 1 / FS)
    k = int(np.argmax(np.where(np.abs(f - 1.55e6) < 150e3, S, 0)))
    pc = S[(k + np.arange(-4, 5)) % W].sum() * FS / W
    res = {"tone_khz": round(f[k] / 1e3, 1), "c_n0": round(10 * np.log10(pc / np.median(S)), 1)}
    for a, b in zip(EDGES[:-1], EDGES[1:]):
        m = (np.abs(f - f[k]) >= a) & (np.abs(f - f[k]) < b) & (np.abs(f) > 30e3) & (np.abs(f + f[k]) > 50e3)
        res[f"{a/1e3:g}-{b/1e3:g}k"] = round(10 * np.log10(np.median(S[m]) / pc), 1)
    return res
last = 0.0
with open(out, "a") as fo:
    for rep in range(reps):
        for cfg in cfgs:
            cmd(r, "freq 2450")
            for it in ([] if cfg == "-" else cfg.split(",")):
                b, rv = it.split("r"); reg, v = rv.split("=")
                cmd(r, f"i2cw {b} {int(reg)} {int(v, 16)}")
            wait = last + 11.0 - time.monotonic()
            if wait > 0: time.sleep(wait)
            t.s.write(b"cw 1500 1000\r"); last = time.monotonic(); time.sleep(0.25)
            iq = grab(); cmd(r, "freq 2450")
            res = psd(iq); res.update(cfg=cfg, rep=rep); fo.write(json.dumps(res) + "\n"); fo.flush()
            print(f"{cfg:28s} " + " ".join(f"{k}={v}" for k, v in res.items() if k not in ("cfg", "rep")), flush=True)
print(t.cmd("gain 0", until=r"^gain \d+:", timeout=3)[-1])
