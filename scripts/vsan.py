"""vsan.py JSON...: robust re-analysis of vscw.py results. Reference = median over each register's controls. Per value:
absolute tone level A = tone + noise median (dB), noise median N. Classes: LOST (no tone; moved to ... if a strong
tone shows elsewhere), OUT (PLL out of window), GAIN (A off by > 2 dB), NOISE (N up > 3 dB with A unchanged: the
episodic artefact unless it repeats), SPUR (new tones >= 20 dB)."""
import json, sys, statistics
for fn in sys.argv[1:]:
    d = json.load(open(fn))
    for spec, r in d.items():
        ctl = r["ctl"]; v0 = r["v0"]
        A0 = statistics.median(c["tone"] + c["med"] for c in ctl); N0 = statistics.median(c["med"] for c in ctl)
        out = []
        for v, x in sorted(r["res"].items(), key=lambda t: int(t[0])):
            v = int(v); A = x["tone"] + x["med"]; N = x["med"]; cl = []
            if x["tone"] < 15:
                cl.append("LOST" + (" moved " + " ".join(f"{k:+.0f}/{dd:.0f}" for k, dd in x["other"][:2]) if x["other"] else ""))
            else:
                if abs(A - A0) > 2: cl.append(f"GAIN {A - A0:+.1f}")
                if N - N0 > 3 and abs(A - A0) <= 2: cl.append(f"NOISE {N - N0:+.1f}")
                elif abs(N - N0) > 3: cl.append(f"N {N - N0:+.1f}")
                if x["other"]: cl.append("SPUR " + " ".join(f"{k:+.0f}/{dd:.0f}" for k, dd in x["other"][:3]))
            if x["win"] != 1: cl.append("OUT")
            if cl: out.append((v, cl))
        real = [(v, c) for v, c in out if not all(s.startswith("NOISE") for s in c)]
        print(f"{spec} normal {v0:02x} (ref tone {A0:.1f} dB abs, noise {N0:.1f}): {len(r['res'])} values, {len(real)} flagged, "
              f"{len(out) - len(real)} noise-only")
        for v, c in real[:24]: print(f"   {v:02x} (bit{(v ^ v0).bit_length() - 1 if bin(v ^ v0).count('1') == 1 else '-'}): " + ", ".join(c))
        if len(real) > 24: print(f"   ... {len(real) - 24} more")
