"""vscw.py LOG SPEC...: chirp_corr `valsweep` against the COM7 CW tone (chirp_tx `cw 1500`: ESP radio, 2451.5 MHz, weakest
power step, <= 1 s bursts then 9x rest), COM6 tuned to 2450 MHz (the tone at ~+1550.8 kHz). SPEC = blk:reg:all (256
values) or blk:reg:bits (the 8 single-bit flips of the normal value). Each burst starts with a control at the normal
value. Per value: tone level (dB over the median bin), LO shift (the tone elsewhere), noise median; flags against the
burst's control. Results to LOG.json."""
import re, sys, time, json, statistics
LOGF, SPECS = sys.argv[1], sys.argv[2:]
sys.argv = ["x", LOGF, "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
MHZ, TONE, MS, SPUR = 2450, 1550.8, 1000, (-2000.0, 6000.0, -6000.0, 2000.0, 4000.0, -4000.0)
cmd(rx, "losplit 0"); cmd(rx, f"freq {MHZ}")
t_burst = None
def cw():
    global t_burst
    while True:
        t = cmd(tx, f"cw 1500 {MS}")
        if re.search(r"cw \S+ kHz \S+ ms: 0", t): t_burst = time.monotonic(); time.sleep(0.02); return
        m = re.search(r"(\d+) ms left", t)
        if not m and "busy" not in t: raise RuntimeError(t)
        time.sleep((int(m.group(1)) if m else 200) / 1000 + 0.1)
def parse(t):
    out = {}
    for ln in t.splitlines():
        p = ln.split()
        if len(p) >= 5 and p[0] == "vs":
            pk = [(float(p[i]), float(p[i + 1])) for i in range(5, len(p) - 1, 2)]
            tone = max([d for k, d in pk if abs(k - TONE) < 40], default=0.0)
            other = [(k, d) for k, d in pk if abs(k - TONE) >= 40 and not any(abs(k - s) < 30 for s in SPUR) and d >= 20]
            out[int(p[1])] = dict(rc=int(p[2]), win=int(p[3]), med=float(p[4]), tone=tone, other=other)
    return out
def run(blk, reg, a, b):
    t = cmd(rx, f"valsweep {blk} {reg} {a} {b} {MHZ} 2", idle=30)
    if "restored" not in t: raise RuntimeError("valsweep failed: " + t[-300:])
    return parse(t)
PER = 0.016   # s a value (measured below)
results = {}
for spec in SPECS:
    blk, reg, kind = spec.split(":")
    reg = int(reg)
    v0 = int(re.search(rf"{reg}=([0-9a-f]{{2}})", cmd(rx, f"i2cr {blk} {reg} 1")).group(1), 16)
    vals = list(range(256)) if kind == "all" else [v0 ^ (1 << b) for b in range(8)]
    res, ctl = {}, []
    i = 0
    while i < len(vals):
        if t_burst is None or time.monotonic() - t_burst > 0.6: cw()
        c = run(blk, reg, v0, v0)[v0]; ctl.append(c)
        room = int((0.85 - (time.monotonic() - t_burst)) / PER)
        if room < 4: t_burst = None; continue
        chunk = vals[i:i + room]
        t0 = time.monotonic()
        if kind == "all":
            r = run(blk, reg, chunk[0], chunk[-1])
        else:
            r = {}
            for v in chunk:
                r.update(run(blk, reg, v, v))
                if time.monotonic() - t_burst > 0.9: break
        PER = max(0.012, min(0.06, (time.monotonic() - t0) / max(1, len(r)) * 1.15))
        if time.monotonic() - t_burst > 1.0:   # ran past the burst: redo what came after it
            r = {v: x for v, x in r.items() if v in chunk[:max(1, int(len(r) * 0.8))]}
        for v, x in r.items(): x["ctl"] = c; res[v] = x
        i += len([v for v in chunk if v in r]) if r else 0
        t_burst = None if time.monotonic() - t_burst > 0.6 else t_burst
    results[spec] = dict(v0=v0, res=res, ctl=ctl)
    ct = [c["tone"] for c in ctl]; cm = [c["med"] for c in ctl]
    flags = []
    for v, x in sorted(res.items()):
        c = x["ctl"]; why = []
        if x["tone"] < 15: why.append("NO TONE" + (" (moved? " + " ".join(f"{k:+.0f}/{d:.0f}" for k, d in x["other"]) + ")" if x["other"] else ""))
        elif abs(x["tone"] - c["tone"]) > 3: why.append(f"tone {x['tone'] - c['tone']:+.1f} dB")
        if abs(x["med"] - c["med"]) > 3: why.append(f"noise {x['med'] - c['med']:+.1f} dB")
        if x["other"] and x["tone"] >= 15: why.append("extra tones " + " ".join(f"{k:+.0f}/{d:.0f}" for k, d in x["other"]))
        if x["win"] != 1: why.append("PLL out of window")
        if why: flags.append(f"{v:02x}: " + ", ".join(why))
    print(f"{blk}:{reg} normal {v0:02x}, controls tone {min(ct):.1f}..{max(ct):.1f} dB, noise {min(cm):.1f}..{max(cm):.1f} dB; "
          f"{len(res)} values, {len(flags)} flagged", flush=True)
    for f in flags[:40]: print("   " + f, flush=True)
    if len(flags) > 40: print(f"   ... {len(flags) - 40} more", flush=True)
    if kind == "all" and len(res) == 256:
        for b in range(8):
            t1 = statistics.mean(res[v]["tone"] for v in range(256) if (v >> b) & 1); t0_ = statistics.mean(res[v]["tone"] for v in range(256) if not (v >> b) & 1)
            m1 = statistics.mean(res[v]["med"] for v in range(256) if (v >> b) & 1); m0 = statistics.mean(res[v]["med"] for v in range(256) if not (v >> b) & 1)
            if abs(t1 - t0_) > 1 or abs(m1 - m0) > 1: print(f"   bit{b}: tone {t1 - t0_:+.1f} dB, noise {m1 - m0:+.1f} dB (set vs clear, mean over values)", flush=True)
    json.dump(results, open(LOGF + ".json", "w"))
cmd(tx, "cwstat"); cmd(rx, "freq 2450")
