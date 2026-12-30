from lbsetup import *
L = Loop(); L.tone(0x80)
try:
    for a in range(0x60033d00, 0x60033e00, 4):
        if a in (0x60033d5c, 0x60033d64): continue          # dump / DAC control: the probe drives these itself
        o = cmd(r, f"pokeprobe {a:x}", 30)
        lines = [l for l in o.splitlines() if l.startswith("  6003") or l.startswith("pokeprobe")]
        summ = lines[-1] if lines else o[-200:]
        m = re.search(r"(\d+) bits changed", summ)
        if m and int(m.group(1)) > 0:
            print("\n".join(lines), flush=True)
        else:
            print(f"{a:08x}: none ({re.search(r'= ([0-9a-f]+)', summ).group(1) if '=' in summ else '?'})", flush=True)
finally:
    L.close()
