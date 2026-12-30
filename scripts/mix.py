"""mix.py: look for a direct (unmixed) RF path. COM6 receive-only at 2450 MHz; states kill the LO path or force single
RX power bits off in the pbus (vendor xpd_rx_on: row0 col1 = 0x184, row1 col1 = 0x189). Per state: COM7 CW (2451.5 MHz,
gain 0, 1 s), then quiet, then the 433 module carrier (<=800 ms; chirp_tx enforces 10% duty).
Lines: mixed CW +1.554 MHz; direct-sampled CW alias (80 MS/s, then 16 MS/s drop) +-3.554 MHz; 433.92 alias +-1.92 MHz."""
import sys, json, time, re, numpy as np
from lfl import Rig, cmd
from cap6 import grab, i2cr, i2cw, FS
out = open(sys.argv[1], "a")
rig = Rig(amp=511, freq=2450); r, t = rig.r, rig.t
print(cmd(t, "gain 0").strip().splitlines()[1])
last_ook = [0.0]
def ook(ms=800):
    while True:
        o = cmd(t, f"ook carrier {ms}")
        m = re.search(r"resting, (\d+) ms left", o)
        if not m: break
        time.sleep(int(m.group(1)) / 1000 + 0.2)
    if not re.search(r"ook carrier: 0", o): raise RuntimeError(o)
    time.sleep(0.03)
def meas(iq):
    x = iq - iq.mean(); n = len(x); P = np.abs(np.fft.fft(x * np.hanning(n))) ** 2; f = np.fft.fftfreq(n, 1 / FS)
    med = np.median(P)
    def line(fr, w=3e3): return float(10 * np.log10(P[np.abs(f - fr) <= w].max() / med))
    I, Q = x.real, x.imag; c = float(np.corrcoef(I, Q)[0, 1]) if I.std() > 0 and Q.std() > 0 else float("nan")
    return dict(mix=line(1554e3), dp=line(3554e3), dm=line(-3554e3), o433p=line(1920e3, 15e3), o433m=line(-1920e3, 15e3),
                med=float(10 * np.log10(med)), rms=float(np.sqrt(np.mean(np.abs(iq) ** 2))), dci=float(iq.real.mean()),
                dcq=float(iq.imag.mean()), sdi=float(I.std()), sdq=float(Q.std()), cIQ=c)
v65, v623 = i2cr(r, 65, 0), i2cr(r, 62, 3)
print(f"live 65:0={v65:02x} 62:3={v623:02x}")
def normal(): cmd(r, "pbmode 0"); i2cw(r, 65, 0, v65); i2cw(r, 62, 3, v623); cmd(r, "freq 2450")
def setup(st):
    normal()
    if st == "lo65b5": i2cw(r, 65, 0, v65 & ~0x20)
    elif st == "lo65b2": i2cw(r, 65, 0, v65 | 0x04)
    elif st == "pll62b5": i2cw(r, 62, 3, v623 & ~0x20)
    elif st.startswith("pb"):
        cmd(r, "pbmode 1"); cmd(r, "pbmode 2")
        if st != "pb":
            row, val = int(st[2]), int(st[4:], 16)      # pbR=VAL
            cmd(r, f"pbus {row} 1 {val:x}")
STATES = sys.argv[2].split(",")
for st in STATES:
    setup(st); res = {}
    rig.burst(1000); res["cw"] = meas(grab(r))
    res["quiet"] = meas(grab(r))
    ook(800); res["ook"] = meas(grab(r))
    normal()
    out.write(json.dumps(dict(st=st, **res)) + "\n"); out.flush()
    q = res["quiet"]
    print(f"{st:10s} quiet rms {q['rms']:5.1f} sd {q['sdi']:5.1f}/{q['sdq']:5.1f} corrIQ {q['cIQ']:+.2f} med {q['med']:5.1f} | "
          f"CW mix {res['cw']['mix']:5.1f} (q {q['mix']:4.1f}) direct {res['cw']['dp']:4.1f}/{res['cw']['dm']:4.1f} (q {q['dp']:4.1f}/{q['dm']:4.1f}) | "
          f"433 {res['ook']['o433p']:4.1f}/{res['ook']['o433m']:4.1f} (q {q['o433p']:4.1f}/{q['o433m']:4.1f})", flush=True)
normal()
