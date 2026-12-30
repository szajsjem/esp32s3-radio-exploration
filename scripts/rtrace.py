import re, sys, json
t = {int(k): v[1] for k, v in json.load(open("phyfuns.json")).items()}
L = open("rom.dis").read().splitlines()
funcs = {}; cur = None
for l in L:
    m = re.match(r"^([0-9a-f]{8}) <([^>+]+)>:", l)
    if m: cur = m.group(2); funcs[cur] = []; continue
    if cur: funcs[cur].append(l)
def trace(lines):
    regs = {}; out = []
    for l in lines:
        m = re.search(r"\tl32r\s+(a\d+), [0-9a-f]+ <[^>]*> \(([0-9a-f]+)(?: <([^>+]+)[^>]*>)?\)", l)
        if m: regs[m.group(1)] = m.group(3) if m.group(3) == "rom_phyFuns" else "0x" + m.group(2)
        m = re.search(r"\tl32i(?:\.n)?\s+(a\d+), (a\d+), (\d+)$", l)
        if m:
            d, s, off = m.group(1), m.group(2), int(m.group(3))
            if regs.get(s) == "rom_phyFuns" and off == 0: regs[d] = "TAB"
            elif regs.get(s) == "TAB": regs[d] = t.get(off, f"tab+{off}")
            elif regs.get(s, "").startswith("0x6"): out.append(f"  LOAD [{regs[s]}+{off}]"); regs[d] = "?"
            else: regs[d] = "?"
        m = re.search(r"\tmovi(?:\.n)?\s+(a\d+), (-?(?:0x)?[0-9a-f]+)$", l)
        if m: regs[m.group(1)] = m.group(2)
        m = re.search(r"\tmov\.n\s+(a\d+), (a\d+)$", l)
        if m: regs[m.group(1)] = regs.get(m.group(2), m.group(2))
        m = re.search(r"\tcall8\s+[0-9a-f]+ <([^>]+)>", l)
        if m:
            out.append(f"{m.group(1)}({', '.join(regs.get(f'a{k}', '.') for k in range(10, 16))})")
            for k in range(10, 16): regs.pop(f"a{k}", None)
        m = re.search(r"\tcallx8\s+(a\d+)", l)
        if m:
            out.append(f"{regs.get(m.group(1),'?')}({', '.join(regs.get(f'a{k}', '.') for k in range(10, 16))})")
            for k in range(10, 16): regs.pop(f"a{k}", None)
        m = re.search(r"\ts32i(?:\.n)?\s+(a\d+), (a\d+), (\d+)$", l)
        if m and regs.get(m.group(2), "").startswith("0x6"): out.append(f"  STORE [{regs[m.group(2)]}+{m.group(3)}] <- {regs.get(m.group(1),'?')}")
    return out
for name in sys.argv[1:]:
    print("==", name)
    for x in trace(funcs.get(name, [])): print("   ", x)
