"""dividers.py BLOCK REGS LOG: flip each bit of the given analog registers on COM6 (receive only), sweep the RF PLL with
the 433.91 MHz module on COM7 keyed (carrier) and off, and report tones that appear only with the carrier.
REGS like 0,1,2. The module runs <= 2 s bursts at <= 10 % duty (chirp_tx enforces it too)."""
import re, sys, time, serial, json

BLOCK, REGS, LOG = sys.argv[1], [int(x) for x in sys.argv[2].split(",")], sys.argv[3]
F0 = 433.9115           # MHz, from the 5th and 6th harmonics
SWEEP = "sweep 2236 2800 12 1 4"
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
log = open(LOG, "a", encoding="utf-8")

def opn(port):
    s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.05; s.dtr = True; s.rts = False; s.open()
    return s

def cmd(s, c, idle=15):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; t = time.monotonic()
    while not ansi.sub(b"", buf[-100:]).endswith(b"lte> "):
        d = s.read(8192); buf += d
        if time.monotonic() - t > idle: raise RuntimeError("no prompt for " + c)
    txt = ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", "")
    log.write(f">>> {c}\n{txt}\n"); log.flush()
    return txt

def parse(txt):
    out = {}
    for ln in txt.splitlines():
        p = ln.split()
        if len(p) >= 3 and p[0] == "sw":
            f, rc = int(p[1]), int(p[2]); pk = [(float(p[i]), float(p[i + 1])) for i in range(3, len(p) - 1, 2)]
            out[f] = (rc, pk)
    return out

rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx):
    s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
cmd(rx, "losplit 1842")           # every sweep point on the direct PLL path
vals = {}
for r in REGS:
    t = cmd(rx, f"i2cr {BLOCK} {r} 1"); vals[r] = int(re.search(rf" {r}=([0-9a-f]+)", t).group(1), 16)
configs = [("base", None)] + [(f"{BLOCK}:{r} bit{b} -> {((vals[r] >> b) & 1) ^ 1}", (r, b)) for r in REGS for b in range(8)]

def apply(cfg):
    if cfg is None: return "ok"
    r, b = cfg; v = vals[r]
    return cmd(rx, f"ovr {BLOCK} {r} {0xff & ~(1 << b):x} {(~v) & (1 << b):x}").strip().splitlines()[-2]

def restore(cfg):
    if cfg is None: return
    r, b = cfg; cmd(rx, "ovr off"); cmd(rx, f"i2cw {BLOCK} {r} {vals[r]:x}"); cmd(rx, "freq 2450")

results = []
for i in range(0, len(configs), 2):
    pair = configs[i:i + 2]
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: break
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
    t_on = time.monotonic(); on = {}
    for name, cfg in pair:
        st = apply(cfg); on[name] = (st, parse(cmd(rx, SWEEP))); restore(cfg)
    on_dur = time.monotonic() - t_on
    time.sleep(max(0, 2.1 - on_dur))     # carrier has ended
    for name, cfg in pair:
        apply(cfg); off = parse(cmd(rx, SWEEP)); restore(cfg)
        st, onp = on[name]
        hits = []
        for f, (rc, pk) in onp.items():
            offp = off.get(f, (0, []))[1]
            for (k, d) in pk:
                if d < 12: continue
                if any(abs(k - k2) < 25 and d2 > d - 8 for (k2, d2) in offp): continue
                hits.append((f, rc, k, d))
        cands = []
        for (f, rc, k, d) in hits:
            for n in range(1, 8):
                lo = n * F0 - k / 1000
                cands.append((n, round(lo / f, 4)))
        results.append({"cfg": name, "ovr": st, "on_s": round(on_dur, 2), "hits": hits})
        print(f"{name:22s} {st:28s} hits {len(hits)}: " +
              "; ".join(f"{f} MHz{'' if rc == 0 else '(out)'} {k:+.1f} kHz {d:.0f} dB [LO/PLL n=1..6: " +
                        " ".join(f"{(n * F0 - k / 1000) / f:.4f}" for n in range(1, 7)) + "]" for (f, rc, k, d) in hits), flush=True)
cmd(rx, "losplit 0"); cmd(rx, "freq 2450"); cmd(tx, "ook off")
json.dump(results, open(LOG + ".json", "w"), indent=1)
