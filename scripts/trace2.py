import re, sys
L = open("libphy.dis").read().splitlines()
secs = []; cur = None
for l in L:
    m = re.match(r"^Disassembly of section (\S+):", l)
    if m: cur = {"name": m.group(1), "lines": []}; secs.append(cur); continue
    if cur: cur["lines"].append(l)
def trace(sec):
    lit = {}; litval = {}
    for l in sec["lines"]:
        m = re.match(r"^\s+([0-9a-f]+): R_XTENSA_32\t(\S+)", l)
        if m: lit[int(m.group(1), 16)] = m.group(2)
        m = re.match(r"^\s+([0-9a-f]+):\t([0-9a-f]{8}) \t?$", l)
        if m: litval[int(m.group(1), 16)] = m.group(2)
    regs = {}; out = []
    for l in sec["lines"]:
        m = re.search(r"\tl32r\s+(a\d+), ([0-9a-f]+) <", l)
        if m:
            o = int(m.group(2), 16); regs[m.group(1)] = lit.get(o, "0x" + litval.get(o, "?"))
        m = re.search(r"\tmovi(?:\.n)?\s+(a\d+), (-?(?:0x)?[0-9a-f]+)$", l)
        if m: regs[m.group(1)] = m.group(2)
        m = re.search(r"\tmov\.n\s+(a\d+), (a\d+)$", l)
        if m: regs[m.group(1)] = regs.get(m.group(2), m.group(2))
        m = re.search(r"\tcallx8\s+(a\d+)", l)
        if m:
            out.append(f"{regs.get(m.group(1),'?')}({', '.join(regs.get(f'a{k}', '.') for k in range(10, 16))})")
            for k in range(10, 16): regs.pop(f"a{k}", None)
        m = re.search(r"\ts32i(?:\.n)?\s+(a\d+), (a\d+), (\d+)$", l)
        if m and regs.get(m.group(2), "").startswith("0x6"):
            out.append(f"  STORE [{regs[m.group(2)]}+{m.group(3)}]")
    return out
for s in secs:
    if any(s["name"].endswith("." + w) for w in sys.argv[1:]):
        print("==", s["name"])
        for x in trace(s): print("   ", x)
