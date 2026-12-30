import re, time, serial, sys
sys.argv = ["x", "cf.log", "2450"]; exec(open("valsweep.py").read().split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
cases = [("64", 5, 0x82), ("64", 6, 0x55), ("64", 6, 0xf5), ("64", 9, 0x2d), ("64", 9, 0x31), ("64", 10, 0x0b), ("64", 10, 0xbd)]
norm = {5: 0x12, 6: 0x10, 9: 0x00, 10: 0xff}
for rep in range(2):
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: break
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
    on = {}
    t0 = time.monotonic()
    for b, r, v in cases + [("64", 5, 0x12)]: on[(r, v)] = parse(cmd(rx, f"valsweep {b} {r} {v} {v} 2450 2"))[v]
    time.sleep(max(0, 2.1 - (time.monotonic() - t0)))
    for b, r, v in cases + [("64", 5, 0x12)]:
        off = parse(cmd(rx, f"valsweep {b} {r} {v} {v} 2450 2"))[v]
        oo = only_on(on[(r, v)][3], off[3])
        print(f"rep {rep} 64:{r}={v:02x} carrier-only " + " ".join(f"{k:+.0f}/{d:.0f}" for k, d in oo) +
              f" | on {' '.join(f'{k:+.0f}/{d:.0f}' for k, d in on[(r, v)][3])} | off {' '.join(f'{k:+.0f}/{d:.0f}' for k, d in off[3])}", flush=True)
cmd(tx, "ook off"); cmd(rx, "freq 2450")
