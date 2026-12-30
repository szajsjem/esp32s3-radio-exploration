"""keyed.py LOG cmd ... : run COM6 commands while the 433 module (COM7) is keyed, in <= 2 s carrier bursts
(10 % duty, enforced by chirp_tx); a command list longer than one burst is split. '@off cmd' runs with the carrier off.
Prints each command's output."""
import re, sys, time
LOGF = sys.argv[1]; CMDS = sys.argv[2:]
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
def key():
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: return time.monotonic()
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
t0 = None
for c in CMDS:
    if c.startswith("@off "):
        if t0 is not None: time.sleep(max(0, t0 + 2.1 - time.monotonic())); t0 = None
        out = cmd(rx, c[5:], idle=30)
    else:
        if t0 is None or time.monotonic() - t0 > 1.5: t0 = key()
        out = cmd(rx, c, idle=30)
        if time.monotonic() - t0 > 2.0: out += "\n[warning: ran past the 2 s burst]"
    print("\n".join(l for l in out.splitlines() if l.strip() and not l.startswith("lte>")), flush=True)
cmd(tx, "ook off")
