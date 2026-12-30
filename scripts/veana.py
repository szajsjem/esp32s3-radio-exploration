"""veana.py LOG...: re-analyse vcoedge logs. Locked = a comb line away from DC at >= 8 dB; the window is the longest
run allowing 1-step gaps; the rail is the VCO estimate from the strongest peak in the 4 steps past each window end."""
import re, sys, statistics
def rail(rows, edge_T, beyond):
    est = []
    for T, ok, pk in beyond[:4]:
        if pk: n = round((edge_T + pk[0]) / 8000); est.append(8000 * n - pk[0])
    est = [e for e in est if abs(e - edge_T) < 5000]
    if len(est) >= 3 and statistics.pstdev(est) < 400: return statistics.median(est)
    return None
for log in sys.argv[1:]:
    txt = open(log, encoding="utf-8").read()
    for blk in re.split(r">>> (?=vcof )", txt)[1:]:
        c = blk.split("\n", 1)[0]; w = c.split()
        head = re.search(r"vcof cal.*?\): (.*)", blk).group(1)
        rows = []
        for m in re.finditer(r"vf (\d+) (\d) (\S+) (\S+) (\S+) (\S+) \|(.*)", blk):
            T = int(m.group(1)); a, da, b, db = map(float, m.group(3, 4, 5, 6))
            ok = max([d for o, d in ((a, da), (b, db)) if abs(o) > 60]) >= 8
            rows.append((T, ok, [float(x) for x in m.group(7).split()][0::2]))
        best, i = (0, -1), 0
        while i < len(rows):
            if not rows[i][1]: i += 1; continue
            j = i
            while j + 1 < len(rows) and (rows[j + 1][1] or (j + 2 < len(rows) and rows[j + 2][1])): j += 1
            if rows[j][1] and j - i > best[1] - best[0]: best = (i, j)
            i = j + 1
        if best[1] < 0: print(f"{log}: {head:55s} no lock"); continue
        i, j = best; Ti, Tj = rows[i][0], rows[j][0]
        r_i = rail(rows, Ti, rows[:i][::-1]); r_j = rail(rows, Tj, rows[j + 1:])
        lo, hi = sorted((Ti, Tj)); rl, rh = (r_i, r_j) if Ti < Tj else (r_j, r_i)
        f = lambda r: f"{r/1000:8.2f}" if r else "    -   "
        print(f"{log}: {head:55s} locked {lo/1000:7.1f} - {hi/1000:7.1f} MHz ({hi/1000-lo/1000:4.0f}), rails {f(rl)} {f(rh)}")
