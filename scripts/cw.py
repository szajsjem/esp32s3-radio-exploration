"""cw.py LOG OFF_KHZ MS cmd ...: one CW burst from COM7 (chirp_tx `cw`, ESP radio, 2.4 GHz, weakest power by default,
<= 1 s then 9x rest), COM6 commands run during it; '@off cmd' runs after the burst. Prints outputs."""
import re, sys, time
LOGF, OFF, MS = sys.argv[1], sys.argv[2], int(sys.argv[3]); CMDS = sys.argv[4:]
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
def cw():
    while True:
        t = cmd(tx, f"cw {OFF} {MS}")
        if re.search(r"cw \S+ kHz \S+ ms: 0", t): return time.monotonic()
        m = re.search(r"(\d+) ms left", t)
        if not m and "busy" not in t: raise RuntimeError(t)
        time.sleep((int(m.group(1)) if m else 200) / 1000 + 0.1)
t0 = None
for c in CMDS:
    if c.startswith("@off "):
        if t0: time.sleep(max(0, t0 + MS / 1000 + 0.05 - time.monotonic())); t0 = None
        out = cmd(rx, c[5:], idle=30)
    else:
        if t0 is None or time.monotonic() - t0 > MS / 1000 * 0.75: t0 = cw(); time.sleep(0.02)
        out = cmd(rx, c, idle=30)
        if time.monotonic() - t0 > MS / 1000: out += "\n[warning: ran past the CW burst]"
    print("\n".join(l for l in out.splitlines() if l.strip() and not l.startswith("lte>")), flush=True)
print(cmd(tx, "cwstat").strip().splitlines()[1])
