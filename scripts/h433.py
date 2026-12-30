"""h433.py LOG: is the 433 module's carrier received at its 5th/6th harmonic? COM7 keys the carrier (<= 2 s, 10 %),
COM6 (receive only) tunes so the harmonic sits at a known offset, carrier on vs off, two LO settings each so a real
harmonic moves by the LO difference."""
import re, sys, time
exec(open("v433.py").read().split("XT = ")[0].split("rx, tx = opn")[0])
rx, tx = opn("COM6"), opn("COM7")
for s in (rx, tx): s.write(b"\x03\r"); time.sleep(0.3); s.reset_input_buffer()
FC = 433.9115
fold = lambda k: ((k + 8000) % 16000) - 8000
P = [(n, lo) for n in (5, 6) for lo in (int(n * FC) - 2, int(n * FC) + 2)]
def meas(lo):
    t = cmd(rx, f"tone {lo} 8")
    m = re.search(r"tone .*?;(.*)", t)
    return [(float(a), float(b)) for a, b in re.findall(r"([+-][0-9.]+) kHz\s+([0-9.]+) dB", m.group(1))]
def key():
    while True:
        t = cmd(tx, "ook carrier 2000")
        if "ook carrier: 0" in t: return
        m = re.search(r"(\d+) ms left", t); time.sleep((int(m.group(1)) if m else 1000) / 1000 + 0.2)
cmd(rx, "losplit 0")
for rep in range(2):
    key(); t0 = time.monotonic(); on = {p: meas(p[1]) for p in P}; dt = time.monotonic() - t0
    time.sleep(max(0, 2.15 - dt)); off = {p: meas(p[1]) for p in P}
    for n, lo in P:
        e = fold((n * FC - lo) * 1000)
        hit = [(k, d) for k, d in on[(n, lo)] if abs(k - e) < 60]; hit0 = [(k, d) for k, d in off[(n, lo)] if abs(k - e) < 60]
        new = [(k, d) for k, d in on[(n, lo)] if not any(abs(k - k0) < 20 for k0, _ in off[(n, lo)])]
        print(f"rep {rep} x{n} = {n*FC:.3f} MHz, LO {lo}: expect {e:+.0f} kHz | on {hit or '-'} | off {hit0 or '-'} | carrier-only peaks {new}", flush=True)
cmd(tx, "ook off"); cmd(rx, "freq 2450")
