"""valsweep.py LOG MHZ BLK:REG ...: every value 0..255 of each analog register on COM6 (receive only), one tuning,
with the 433.91 MHz module on COM7 keyed (carrier, <= 2 s bursts, 10 % duty) and off. Flags values whose
carrier-only tones differ from the register's normal value (an LO change), tones at +-1911.5 kHz (433.9115 MHz
reaching the 80 MS/s ADC without mixing: 433.9115 - 5 * 80 = 33.91, folded by the 16 MS/s tap to 1.91), and dead
settings (noise median drop)."""
import re, sys, time, serial, json

LOG, MHZ, REGS = sys.argv[1], int(sys.argv[2]), [tuple(x.split(":")) for x in sys.argv[3:]]
ALIAS = 1911.5
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
log = open(LOG, "a", encoding="utf-8")

def opn(port):
    s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.05; s.dtr = True; s.rts = False; s.open()
    return s

def cmd(s, c, idle=15):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; t = time.monotonic()
    while not ansi.sub(b"", buf[-100:]).endswith(b"lte> "):
        buf += s.read(8192)
        if time.monotonic() - t > idle: raise RuntimeError("no prompt for " + c)
    txt = ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", "")
    log.write(f">>> {c}\n{txt}\n"); log.flush()
    return txt

def parse(txt):
    out = {}
    for ln in txt.splitlines():
        p = ln.split()
        if len(p) >= 5 and p[0] == "vs":
            out[int(p[1])] = (int(p[2]), int(p[3]), float(p[4]),
                              [(float(p[i]), float(p[i + 1])) for i in range(5, len(p) - 1, 2)])
    return out

def only_on(on, off):
    return [(k, d) for (k, d) in on if d >= 15 and not any(abs(k - k2) < 25 and d2 > d - 8 for (k2, d2) in off)]

rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx):
    s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
results = {}
for blk, reg in REGS:
    v0 = int(re.search(rf" {reg}=([0-9a-f]+)", cmd(rx, f"i2cr {blk} {reg} 1")).group(1), 16)
    on, off = {}, {}
    for lo in range(0, 256, 64):
        c = f"valsweep {blk} {reg} {lo} {lo + 63} {MHZ}"
        while True:
            t = cmd(tx, "ook carrier 2000")
            if "ook carrier: 0" in t: break
            m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
        t0 = time.monotonic(); on.update(parse(cmd(rx, c))); dt = time.monotonic() - t0
        if dt > 1.95: print(f"  warning: {blk}:{reg} chunk {lo} took {dt:.2f} s (carrier 2 s)", flush=True)
        time.sleep(max(0, 2.1 - dt))
        off.update(parse(cmd(rx, c)))
    base = only_on(on[v0][3], off[v0][3]); bmed = off[v0][2]
    flags = []
    for v in range(256):
        if v not in on or v not in off: flags.append((v, "missing")); continue
        oo = only_on(on[v][3], off[v][3])
        new = [(k, d) for (k, d) in oo if not any(abs(k - k2) < 25 for (k2, _) in base)]
        alias = [(k, d) for (k, d) in oo if abs(abs(k) - ALIAS) < 30]
        dead = off[v][2] < bmed - 4
        if new or alias or dead:
            flags.append((v, f"{v:02x} med {off[v][2] - bmed:+.1f} dB" + (" DEAD" if dead else "") +
                          (" ALIAS " + " ".join(f"{k:+.0f}/{d:.0f}" for k, d in alias) if alias else "") +
                          (" new " + " ".join(f"{k:+.0f}/{d:.0f}" for k, d in new) if new else "")))
    results[f"{blk}:{reg}"] = {"v0": v0, "base": base, "on": on, "off": off}
    strong = [f for f in flags if isinstance(f[1], str) and re.search(r"/(2[5-9]|[3-9]\d)", f[1].split("new")[-1] if "new" in f[1] else "")]
    print(f"{blk}:{reg} normal {v0:02x}, base carrier tones {' '.join(f'{k:+.0f}/{d:.0f}' for k, d in base)}; "
          f"{len(flags)} flagged, {sum('DEAD' in f[1] for f in flags)} dead, {sum('ALIAS' in f[1] for f in flags)} alias, "
          f"{len(strong)} with new tones >= 25 dB", flush=True)
    for v, txt in flags:
        if "ALIAS" in txt or v in [s[0] for s in strong]: print("   ", txt, flush=True)
cmd(tx, "ook off"); cmd(rx, "freq 2450")
json.dump(results, open(LOG + ".json", "w"))
