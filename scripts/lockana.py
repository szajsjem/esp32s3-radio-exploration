import json, sys
TH = 6
def edge(rows):
    last = None
    for i, (T, db) in enumerate(rows):
        if db >= TH: last = T; continue
        if i + 1 < len(rows) and rows[i + 1][1] < TH: return last
    return last
for l in open(sys.argv[1] if len(sys.argv) > 1 else "lock.jsonl"):
    r = json.loads(l); F = r["F"]
    lo, hi = edge(r["dn"]), edge(r["up"])
    w = (hi - lo) / 1000
    print(f"{F} {r['extra'] or 'vendor':10s} cap {r['cap'][0]} r2 {r['cap'][1]}: {(lo-F*1000)/1000:+.0f} .. {(hi-F*1000)/1000:+.0f} MHz, width {w:.0f}, "
          f"f^3 scaled to 2450: {w*(2450/F)**3:.1f}, min db in-lock {min(d for t,d in r['dn']+r['up'] if lo<=t<=hi):.0f}")
