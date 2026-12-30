"""regscan.py LOG MHZ: capscan (VCO cap code vs window status) with each bit of the undocumented RF PLL registers flipped
(applied after the vendor tune, restored after); prints the in-window cap range against the baseline."""
import re, sys, time
LOGF, MHZ = sys.argv[1], int(sys.argv[2])
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx = opn("COM6"); rx.write(b"\x03\r"); time.sleep(0.3); rx.reset_input_buffer()
cmd(rx, "losplit 1842"); cmd(rx, f"freq {MHZ}")
regs = {}
for b, lst in (("62", [0, 3, 4, 6, 8, 9, 10, 11]), ("63", [1, 2, 6, 7])):
    t = cmd(rx, f"i2cr {b} 0 13")
    vals = dict((int(k), int(v, 16)) for k, v in re.findall(r"(\d+)=([0-9a-f]{2})", t))
    for r in lst: regs[(b, r)] = vals[r]
def scan(extra=""):
    t = cmd(rx, f"capscan {MHZ} -1 -1 {extra}".strip(), idle=20)
    m = re.search(r"(\d+) in window(?: \((\w+)\.\.(\w+)\))?", t)
    runs = re.findall(r"(\w{3})-(\w{3}):(\d)", t)
    return int(m.group(1)), m.group(2), m.group(3), runs
base = scan(); print(f"baseline {MHZ} MHz: {base[0]} in window {base[1]}..{base[2]}", flush=True)
for (b, r), v in regs.items():
    out = []
    for bit in range(8):
        nv = v ^ (1 << bit)
        n, lo, hi, runs = scan(f"{b} {r} {nv:02x}")
        same = (n, lo, hi) == base[:3]
        if not same:
            states = set(s for _, _, s in runs)
            out.append(f"b{bit}->{nv:02x}: {n} {lo}..{hi}" + (f" (all {states.pop()})" if n == 0 and len(states) == 1 else ""))
    print(f"{b}:{r} = {v:02x}: " + ("; ".join(out) if out else "no bit changes the window"), flush=True)
cmd(rx, "losplit 0"); cmd(rx, "freq 2450")
