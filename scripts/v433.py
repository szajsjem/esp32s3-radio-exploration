"""v433.py LOG: confirm the forced-capacitance VCO edges with a real RF signal, the 433 module's crystal harmonics
(433.9115/32 MHz x n), keyed on COM7 in <= 2 s bursts (chirp_tx enforces 10 % duty). COM6 receives only.
Each point: vcof at one SDM target, carrier on and off; prints the 433 lines found at their predicted offsets."""
import re, sys, time, serial
LOG = sys.argv[1]
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
def opn(p):
    s = serial.Serial(); s.port = p; s.baudrate = 115200; s.timeout = 0.05; s.dtr = True; s.rts = False; s.open(); return s
rx, tx = opn("COM6"), opn("COM7")
lf = open(LOG, "a", encoding="utf-8")
def cmd(s, c, idle=20):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; last = time.monotonic()
    while True:
        d = s.read(4096)
        if d: buf += d; last = time.monotonic()
        if ansi.sub(b"", buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > idle: sys.exit(f"no prompt: {c}: {buf[-500:]!r}")
    t = ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", ""); lf.write(f">>> {c}\n{t}\n"); lf.flush(); return t
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
XT = 433.9115 / 32
fold = lambda k: ((k + 8000) % 16000) - 8000
# (label, losplit, vcof args)
P = [("div max-cap 1834.0", 0, "1860 17f 9f 1834000 1834000 1"),
     ("div max-cap 1838.0", 0, "1860 17f 9f 1838000 1838000 1"),
     ("div vendor  1834  ", 0, "1834 -1 -1 1834000 1834000 1"),
     ("dir max-cap 2201.0", 1842, "2232 17f 9f 2201000 2201000 1"),
     ("dir max-cap 2204.0", 1842, "2232 17f 9f 2204000 2204000 1"),
     ("dir vendor  2204  ", 1842, "2204 -1 -1 2204000 2204000 1"),
     ("dir min-cap 2840.0", 1842, "2700 000 80 2840000 2840000 1"),
     ("dir min-cap 2836.0", 1842, "2700 000 80 2836000 2836000 1"),
     ("dir vendor  2840  ", 1842, "2840 -1 -1 2840000 2840000 1")]
def meas(split, args):
    cmd(rx, f"losplit {split}")
    t = cmd(rx, "vcof " + args)
    m = re.search(r"vf (\d+) (\d) (\S+) (\S+) (\S+) (\S+) \|(.*)", t)
    v = [float(x) for x in m.group(7).split()]
    return int(m.group(1)), float(m.group(4)), float(m.group(6)), list(zip(v[0::2], v[1::2]))
def key():
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: return
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
on, off = {}, {}
for rep in range(2):
    for i in range(0, len(P), 3):
        chunk = P[i:i + 3]
        key(); t0 = time.monotonic()
        for lab, sp, a in chunk: on[(rep, lab)] = meas(sp, a)
        dt = time.monotonic() - t0
        if dt > 1.9: print(f"warning: chunk took {dt:.2f} s")
        time.sleep(max(0, 2.15 - dt))
        for lab, sp, a in chunk: off[(rep, lab)] = meas(sp, a)
for rep in range(2):
    for lab, sp, a in P:
        T, ca, cb, pk = on[(rep, lab)]; pk0 = off[(rep, lab)][3]
        exp = [fold((n * XT * 1000 - T)) for n in range(int(T / 1000 / XT) - 1, int(T / 1000 / XT) + 3)]
        exp = [e for e in exp if abs(e) < 7900]
        hit = [(k, d) for k, d in pk if any(abs(k - e) < 25 for e in exp)]
        hit0 = [(k, d) for k, d in pk0 if any(abs(k - e) < 25 for e in exp)]
        print(f"rep {rep} {lab}: comb {max(ca, cb):5.1f} dB | 433 lines expected at " + " ".join(f"{e:+.0f}" for e in exp)
              + " | carrier on: " + (" ".join(f"{k:+.0f}/{d:.0f}" for k, d in hit) or "none")
              + " | off: " + (" ".join(f"{k:+.0f}/{d:.0f}" for k, d in hit0) or "none")
              + " | on peaks " + " ".join(f"{k:+.0f}/{d:.0f}" for k, d in pk), flush=True)
cmd(tx, "ook off"); cmd(rx, "losplit 0"); cmd(rx, "vcoext 1"); cmd(rx, "freq 2450")
