"""vun.py: RX LO pushed past the pull range with SDM-only writes (cap code from `freq 2450` kept). COM7 CW at F7+1.5 MHz.
Locked: tone at F7+1.5-(2450+d). Pinned: tone stays put. Receive-only on COM6; COM7 in band, gain 0, <=1 s bursts."""
import sys, json, time
from lfl import Rig, cmd
from cap6 import *
out = open(sys.argv[1], "a"); F7 = int(sys.argv[2]); deltas = [float(v) for v in sys.argv[3].split(",")]
reps = int(sys.argv[4]) if len(sys.argv) > 4 else 1
rig = Rig(amp=511, freq=2450); r = rig.r
print(cmd(rig.t, f"freq {F7}").strip().splitlines()[1]); print(cmd(rig.t, "gain 0").strip().splitlines()[1])
for rep in range(reps):
    for d in deltas:
        cmd(r, "freq 2450")
        w0 = i2cr(r, 63, 3) << 16 | i2cr(r, 63, 4) << 8 | i2cr(r, 63, 5)
        w1 = (w0 + round(d * 1e6 * 65536 / 30e6)) & 0xffffff
        for k, sh in ((3, 16), (4, 8), (5, 0)): i2cw(r, 63, k, (w1 >> sh) & 0xff)
        time.sleep(0.01); st = (i2cr(r, 62, 12) >> 2) & 3
        rig.burst(1000); t0 = time.time(); caps = []
        for j in range(3):
            iq = grab(r); res = tone(iq); res["t"] = time.time() - t0; caps.append(res)
        rec = dict(d=d, F7=F7, w0=w0, w1=w1, st=st, rep=rep, wall=time.time(), caps=caps)
        out.write(json.dumps(rec) + "\n"); out.flush()
        exp = (F7 + 1.5 - 2450 - d) * 1e3
        print(f"d {d:+6.1f} st {st} expect {exp:+8.1f}k | " + " | ".join(
            f"{c['f']/1e3:+9.2f}k {c['db']:4.1f}dB c{c['conc']:.2f} fm {c['fm_rms']/1e3:5.2f}/{c['fm_pp']/1e3:5.1f}k" for c in caps), flush=True)
cmd(r, "freq 2450")
