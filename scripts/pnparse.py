import sys, re
tone = fl = None
for l in sys.stdin:
    m = re.search(r'tone at (\S+) kHz, ([\d.]+) dB over the median bin; floor (\S+)', l)
    if m: tone, fl = float(m.group(2)), float(m.group(3)); continue
    if l.strip().startswith('dBc/Hz'):
        v = re.findall(r'(\d+)-(\d+)k: (-?[\d.]+)/(-?[\d.]+)', l)
        print(f"tone {tone:5.1f} dB floor {fl:6.1f} dBc/Hz | " + " ".join(f"{a}-{b}k {float(x):.1f}/{float(y):.1f}" for a, b, x, y in v))
    elif 'warning' in l or 'cw:' in l or 'amp' in l: print(l.strip())
