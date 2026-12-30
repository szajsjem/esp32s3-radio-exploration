"""mix2.py: try to stop the LO (VCO/PLL/divider off or overdriven) and look for the 'switch stuck on' signature:
RF/LNA noise still reaching baseband with I and Q correlated or one-sided, and envelope (IM2) pickup of a keyed carrier.
COM6 receive-only. COM7: CW 2451.5 MHz gain 0 1 s; 433 module square-keyed 25 kHz <=800 ms (10% duty enforced)."""
import sys, json, time, re, numpy as np
from lfl import Rig, cmd
from cap6 import grab, i2cr, i2cw, FS
out = open(sys.argv[1], "a")
rig = Rig(amp=511, freq=2450); r, t = rig.r, rig.t
cmd(t, "gain 0")
def ook_sq(hz=25000, ms=800):
    while True:
        o = cmd(t, f"ook sq {hz} {ms}"); m = re.search(r"resting, (\d+) ms left", o)
        if not m: break
        time.sleep(int(m.group(1)) / 1000 + 0.2)
    if not re.search(r"ook sq: 0", o): raise RuntimeError(o)
    time.sleep(0.03)
def bandp(P, f, a, b): m = (np.abs(f) >= a) & (np.abs(f) < b); return float(np.median(P[m]))
def meas(iq):
    x = iq - iq.mean(); n = len(x); I, Q = x.real, x.imag; w = np.hanning(n); f = np.fft.fftfreq(n, 1 / FS)
    P = np.abs(np.fft.fft(x * w)) ** 2; PI = np.abs(np.fft.fft(I * w)) ** 2; PQ = np.abs(np.fft.fft(Q * w)) ** 2
    ok = np.abs(f) > 40e3; k = int(np.argmax(np.where(ok, P, 0))); kim = (n - k) % n; med = np.median(P)
    c = float(np.corrcoef(I, Q)[0, 1]) if I.std() > 0 and Q.std() > 0 else float("nan")
    env = {h: (float(10*np.log10(PI[np.abs(f - h) <= 600].max() / np.median(PI))), float(10*np.log10(PQ[np.abs(f - h) <= 600].max() / np.median(PQ))))
           for h in (25e3, 75e3, 125e3)} if I.std() > 0 else {}
    return dict(sdi=float(I.std()), sdq=float(Q.std()), cIQ=c, dci=float(iq.real.mean()), dcq=float(iq.imag.mean()),
                med=float(10*np.log10(med + 1e-12)), shape=float(10*np.log10((bandp(P, f, 2e5, 1e6) + 1e-12) / (bandp(P, f, 5e6, 7.5e6) + 1e-12))),
                pk_f=float(f[k]), pk=float(10*np.log10(P[k] / (med + 1e-12))), img=float(10*np.log10((P[kim] + 1e-12) / (P[k] + 1e-12))),
                pkI=float(10*np.log10(PI[k] / (np.median(PI) + 1e-12))), pkQ=float(10*np.log10(PQ[k] / (np.median(PQ) + 1e-12))),
                env={f"{int(h/1e3)}k": v for h, v in env.items()})
v65, v623, v630 = i2cr(r, 65, 0), i2cr(r, 62, 3), i2cr(r, 63, 0)
print(f"live 65:0={v65:02x} 62:3={v623:02x} 63:0={v630:02x}")
def normal():
    cmd(r, "losplit 0"); i2cw(r, 65, 0, v65); i2cw(r, 62, 3, v623); i2cw(r, 63, 0, v630); cmd(r, "freq 2450")
def setup(st):
    normal()
    if st == "vco62b5": i2cw(r, 62, 3, v623 & ~0x20)
    elif st == "syn63b4": i2cw(r, 63, 0, v630 & ~0x10)
    elif st == "lo65b6": i2cw(r, 65, 0, v65 & ~0x40)
    elif st == "lo65b5": i2cw(r, 65, 0, v65 & ~0x20)
    elif st.startswith("div"):
        cmd(r, "losplit 2900"); o = cmd(r, f"freq {st[3:]}"); return o.strip().splitlines()[1]
    return ""
for st in sys.argv[2].split(","):
    note = setup(st); res = {}
    rig.burst(1000); res["cw"] = meas(grab(r))
    res["quiet"] = meas(grab(r))
    ook_sq(); res["sq"] = meas(grab(r))
    normal()
    out.write(json.dumps(dict(st=st, note=note, **res)) + "\n"); out.flush()
    q, c, s = res["quiet"], res["cw"], res["sq"]
    print(f"{st:10s} {note[:28]:28s} quiet sd {q['sdi']:4.1f}/{q['sdq']:4.1f} r {q['cIQ']:+.2f} med {q['med']:5.1f} shape {q['shape']:+5.1f} | "
          f"CW pk {c['pk_f']/1e3:+8.1f}k {c['pk']:4.1f}dB img {c['img']:+5.1f} I/Q {c['pkI']:4.1f}/{c['pkQ']:4.1f} | "
          f"433sq env " + " ".join(f"{k}:{v[0]:.0f}/{v[1]:.0f}" for k, v in s["env"].items()) +
          "  (quiet " + " ".join(f"{v[0]:.0f}/{v[1]:.0f}" for v in q["env"].values()) + ")", flush=True)
normal()
