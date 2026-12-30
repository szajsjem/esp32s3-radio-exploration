import re, json, sys
t = {int(k): v[1] for k, v in json.load(open("phyfuns.json")).items()}
L = open("libphy.dis").read().splitlines()
fn = None; obj = None; funcs = {}; cur = None
for i, l in enumerate(L):
    m = re.match(r"^(\S+\.o):\s+file format", l)
    if m: obj = m.group(1); continue
    m = re.match(r"^[0-9a-f]{8} <([^>]+)>:", l)
    if m and not re.search(r"-0x[0-9a-f]+$", m.group(1)):
        cur = (obj, m.group(1)); funcs[cur] = []; continue
    if cur: funcs[cur].append(l)
def calls(lines):
    """table calls (offset -> name) and direct call8 targets, with recent movi args"""
    out = []; regs = {}; tabbase = set(); tabfn = {}
    for j, l in enumerate(lines):
        m = re.search(r"\tmovi(?:\.n)?\s+(a\d+), (-?(?:0x)?[0-9a-f]+)$", l)
        if m: regs[m.group(1)] = m.group(2)
        m = re.search(r"\tmov\.n\s+(a\d+), (a\d+)$", l)
        if m: regs[m.group(1)] = regs.get(m.group(2), m.group(2))
        if "R_XTENSA_32\tg_phyFuns" in l or "R_XTENSA_32\trom_phyFuns" in l:
            pass
        m = re.search(r"\tl32r\s+(a\d+),", l)
        if m and j + 1 < len(lines) and ("g_phyFuns" in lines[j + 1] or "phyFuns" in lines[j + 1]): tabbase.add(m.group(1))
        m = re.search(r"\tl32i(?:\.n)?\s+(a\d+), (a\d+), (\d+)$", l)
        if m:
            d, s, off = m.group(1), m.group(2), int(m.group(3))
            if s in tabbase and off == 0: tabbase.add(d + "*")
            elif s + "*" in tabbase and off in t: tabfn[d] = t[off]
        m = re.search(r"\tcallx8\s+(a\d+)", l)
        if m and m.group(1) in tabfn:
            out.append((tabfn[m.group(1)], [regs.get(f"a{k}", "?") for k in range(10, 16)])); regs = {}
        m = re.search(r"R_XTENSA_SLOT0_OP\s+(\S+)", l)
        if m and "call8" in lines[j - 1]:
            out.append((m.group(1), [regs.get(f"a{k}", "?") for k in range(10, 16)])); regs = {}
    return out
want = sys.argv[1:]
for (obj, name), lines in funcs.items():
    c = calls(lines)
    if any(w in name for w in want) or any(any(w == x[0] for w in want) for x in c):
        print(f"== {obj} {name}")
        for n, a in c: print("   ", n, " ".join(a))
