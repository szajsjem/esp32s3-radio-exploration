import json, numpy as np, collections
from fit2 import fit
E = json.load(open("scanE.jsonl.curves.json")); D = json.load(open("scanD.jsonl.curves.json"))
G1 = json.load(open("scanG2410.jsonl.curves.json")); G2 = json.load(open("scanG2475.jsonl.curves.json"))
t = np.array(E["t"]); FAST = "620437,620840,620ac0,620b68"
ser = [("vendor (r4=3f)", E["curves"]["-"], "--s1"), ("fastest: r4=37 r8=40 r10=c0 r11=68", E["curves"][FAST], "--s2"),
       ("slowest: r4[3:0]=8", D["curves"]["620438"], "--s3")]
fits = [fit(t, np.array(c)) for _, c, _ in ser]
# B: settle per nibble
rowsB = []
for nb in range(16):
    k = f"62043{nb:x}"; a = fit(t, np.array(D["curves"][k]))["settle5"]
    b = fit(t, np.array(D["curves"][k + ",620840"]))["settle5"]; rowsB.append((nb, a, b))
# C: phase noise
pc = collections.defaultdict(list); cf = None
for l in open("pn_curve.jsonl"):
    r = json.loads(l); pc[r["cfg"]].append(r["curve"]); cf = r["curve_f"]
cmap = {"-": 0, FAST: 1, "620408": 2}
pcur = {cmap[k]: np.median(np.array(v, float), axis=0) for k, v in pc.items()}
bands = collections.defaultdict(lambda: collections.defaultdict(list))
for l in open("pn_loop.jsonl"):
    r = json.loads(l)
    for k, v in r.items():
        if k.endswith("k") and "-" in k: bands[r["cfg"]][k].append(v)
BK = ["10-30k", "30-100k", "100-200k", "200-400k", "400-700k", "700-1200k", "1200-2000k"]
BC = ["-", FAST, "620437", "620430", "620408"]
BN = {"-": "vendor", FAST: "fastest combo", "620437": "r4=37", "620430": "r4=30", "620408": "r4=08"}
W, H, L, R, T, B = 640, 260, 52, 16, 12, 36
def sx(v, a, b): return L + (v - a) / (b - a) * (W - L - R)
def sy(v, a, b): return T + (b - v) / (b - a) * (H - T - B)
def axes(xt, xa, xb, yt, ya, yb, xl, yl, logx=False):
    f = (lambda v: sx(np.log10(v), np.log10(xa), np.log10(xb))) if logx else (lambda v: sx(v, xa, xb))
    s = ""
    for v, lab in yt:
        y = sy(v, ya, yb); s += f'<line x1="{L}" x2="{W-R}" y1="{y:.1f}" y2="{y:.1f}" stroke="var(--grid)" stroke-width="1"/><text x="{L-6}" y="{y+4:.1f}" text-anchor="end">{lab}</text>'
    for v, lab in xt:
        x = f(v); s += f'<text x="{x:.1f}" y="{H-B+16}" text-anchor="middle">{lab}</text><line x1="{x:.1f}" x2="{x:.1f}" y1="{H-B}" y2="{H-B+4}" stroke="var(--ink2)"/>'
    s += f'<line x1="{L}" x2="{W-R}" y1="{H-B}" y2="{H-B}" stroke="var(--ink2)"/>'
    s += f'<text x="{(L+W-R)/2}" y="{H-4}" text-anchor="middle">{xl}</text><text transform="translate(12,{(T+H-B)/2}) rotate(-90)" text-anchor="middle">{yl}</text>'
    return s, f
# panel A
sA, fx = axes([(v, f"{v:g}") for v in range(-2, 13, 2)], -2, 12, [(v, f"{v:+g}" if v else "0") for v in (-1, 0, 1, 1.5)], -1.2, 1.6, "time after the step (µs)", "normalised frequency")
m = (t >= -2) & (t <= 12); tA = t[m]
for i, (n, c, col) in enumerate(ser):
    c = np.array(c)[m]; pts = " ".join(f"{fx(a):.1f},{sy(b,-1.2,1.6):.1f}" for a, b in zip(tA, c))
    sA += f'<polyline fill="none" stroke="var({col})" stroke-width="2" stroke-linejoin="round" points="{pts}"/>'
sA += f'<rect class="hit" data-p="A" x="{L}" y="{T}" width="{W-L-R}" height="{H-T-B}" fill="transparent"/><line id="xhA" y1="{T}" y2="{H-B}" stroke="var(--ink2)" stroke-dasharray="3 3" visibility="hidden"/>'
dataA = {"t": [round(float(v), 3) for v in tA], "y": [[round(float(v), 3) for v in np.array(c)[m]] for _, c, _ in ser], "n": [s[0] for s in ser]}
# panel B: dot plot, rows = code
HB = 16 * 22 + 46; sB = ""
def bx(v): return 150 + (v - 0) / 8.5 * (W - 150 - 20)
for v in range(0, 9):
    x = bx(v); sB += f'<line x1="{x:.1f}" x2="{x:.1f}" y1="8" y2="{HB-34}" stroke="var(--grid)"/><text x="{x:.1f}" y="{HB-18}" text-anchor="middle">{v}</text>'
sB += f'<text x="{(150+W-20)/2}" y="{HB-2}" text-anchor="middle">settling time to within 5% of the step (µs)</text>'
note = {15: "vendor", 7: "fastest", 8: "slowest"}
for i, (nb, a, b) in enumerate(rowsB):
    y = 20 + i * 22
    sB += f'<text x="8" y="{y+4}" class="lab">r4[3:0] = {nb:x}{"  (" + note[nb] + ")" if nb in note else ""}</text>'
    sB += f'<line x1="{bx(min(a,b)):.1f}" x2="{bx(max(a,b)):.1f}" y1="{y}" y2="{y}" stroke="var(--ink2)" stroke-width="2"/>'
    sB += f'<circle cx="{bx(a):.1f}" cy="{y}" r="5" fill="var(--bg)" stroke="var(--ink)" stroke-width="2"><title>r4[3:0]={nb:x}, r8 bit 6 clear: {a:.2f} µs</title></circle>'
    sB += f'<circle cx="{bx(b):.1f}" cy="{y}" r="5" fill="var(--ink)" stroke="var(--bg)" stroke-width="2"><title>r4[3:0]={nb:x}, r8 bit 6 set: {b:.2f} µs</title></circle>'
# panel C
sC, fxc = axes([(v, l) for v, l in ((5e3, "5k"), (1e4, "10k"), (3e4, "30k"), (1e5, "100k"), (3e5, "300k"), (1e6, "1M"), (3e6, "3M"))], 4e3, 3e6,
               [(v, f"{v}") for v in (-100, -95, -90, -85, -80)], -102, -78, "offset from the tone (Hz)", "dBc/Hz", logx=True)
ff = np.array(cf, float); keep = ff >= 5e3
for i in range(3):
    c = pcur[i]; pts = " ".join(f"{fxc(a):.1f},{sy(b,-102,-78):.1f}" for a, b in zip(ff[keep], c[keep]))
    sC += f'<polyline fill="none" stroke="var({ser[i][2]})" stroke-width="2" stroke-linejoin="round" points="{pts}"/>'
sC += f'<rect class="hit" data-p="C" x="{L}" y="{T}" width="{W-L-R}" height="{H-T-B}" fill="transparent"/><line id="xhC" y1="{T}" y2="{H-B}" stroke="var(--ink2)" stroke-dasharray="3 3" visibility="hidden"/>'
dataC = {"t": [float(v) for v in ff[keep]], "y": [[round(float(v), 1) for v in pcur[i][keep]] for i in range(3)], "n": [s[0] for s in ser[:2]] + ["slow: r4=08"]}
lg = "".join(f'<span style="background:var({c})"></span>{n}' for n, _, c in ser)
tabA = "".join(f"<tr><td>{n}</td><td>{f['settle5']:.2f}</td><td>{f['a']:.2f}</td><td>{f['f']*1e3:.0f}</td></tr>" for (n, _, _), f in zip(ser, fits))
tabG = ""
for nm, G in (("2410 MHz", G1), ("2450 MHz", E), ("2475 MHz", G2)):
    tabG += f"<tr><td>{nm}</td><td>{fit(t, np.array(G['curves']['-']))['settle5']:.2f}</td><td>{fit(t, np.array(G['curves'][FAST]))['settle5']:.2f}</td></tr>"
tabB = "".join(f"<tr><td>{nb:x}{' (vendor)' if nb == 15 else ''}</td><td>{a:.2f}</td><td>{b:.2f}</td></tr>" for nb, a, b in rowsB)
tabC = "".join(f"<tr><td>{BN[c]}</td>" + "".join(f"<td>{np.median(bands[c][k]):.1f}</td>" for k in BK) + "</tr>" for c in BC)
html = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>RF PLL loop settings: step response and phase noise</title><style>
:root{{--ink:var(--foreground,#191919);--ink2:var(--muted-foreground,#666);--grid:var(--border,#e4e4e4);--bg:var(--background,#fff);--s1:#257de0;--s2:#f47230;--s3:#00b894}}
@media (prefers-color-scheme:dark){{:root{{--s1:#338ced;--s2:#e76624;--s3:#00a888}}}}
body{{font-size:14px;max-width:680px}} h2{{font-size:16px;margin:0 0 4px}} h3{{font-size:14px;margin:20px 0 2px}} p{{color:var(--ink2);margin:2px 0 6px}}
svg{{width:100%;height:auto;display:block;overflow:visible}} svg text{{fill:var(--ink2);font-size:12px}} .lab{{fill:var(--ink)}}
#tip{{position:absolute;pointer-events:none;background:var(--popover,var(--bg));border:1px solid var(--grid);padding:4px 8px;font-size:12px;display:none;border-radius:4px;color:var(--ink)}}
.lg{{font-size:13px;color:var(--ink)}} .lg span{{display:inline-block;width:14px;height:3px;vertical-align:middle;margin:0 4px 0 12px;border-radius:2px}} .lg span:first-child{{margin-left:0}}
.dot{{display:inline-block;width:9px;height:9px;border-radius:50%;border:2px solid var(--ink);vertical-align:middle;margin:0 4px 0 12px}}
table{{border-collapse:collapse;margin-top:6px}} td,th{{padding:3px 8px;border-bottom:1px solid var(--grid);text-align:right;font-size:13px}} td:first-child,th:first-child{{text-align:left}}
details{{margin-top:6px}} summary{{cursor:pointer;color:var(--ink2);font-size:13px}}
</style></head><body>
<h2>RF PLL loop settings on the COM6 receiver (2450 MHz)</h2>
<p>The receive LO's SDM word is stepped by ±250 kHz every 32 µs during a 33 ms capture of the COM7 CW tone. The 64 µs periods are folded coherently. Each curve is the measured LO frequency, normalised to −1 before the step and +1 after it.</p>
<div class="lg">{lg}</div>
<h3>Step response</h3><p>Vendor: 46% overshoot and 3.85 µs to settle. The fastest combination settles in 1.70 µs, 2.3× faster. The slowest code takes 7.6 µs.</p>
<svg viewBox="0 0 {W} {H}" role="img" aria-label="Step response of the receive PLL for three loop settings">{sA}</svg>
<details><summary>Table: damped-oscillation fit</summary><table><tr><th>setting</th><th>settle 5% (µs)</th><th>decay (1/µs)</th><th>ringing (kHz)</th></tr>{tabA}</table>
<table><tr><th>band check</th><th>vendor settle (µs)</th><th>fastest settle (µs)</th></tr>{tabG}</table></details>
<h3>Settling time by loop-speed code, 0x62 r4 bits 3:0</h3><p>Bits 2:0 speed the loop up, bit 3 slows it, and r8 bit 6 speeds up every code. Bits 7:4 have no effect.</p>
<div class="lg"><span class="dot" style="background:var(--bg);margin-left:0"></span>r8 bit 6 clear (vendor)<span class="dot" style="background:var(--ink)"></span>r8 bit 6 set</div>
<svg viewBox="0 0 {W} {HB}" role="img" aria-label="Settling time for each r4 loop-speed code">{sB}</svg>
<details><summary>Table</summary><table><tr><th>r4[3:0]</th><th>r8 b6 clear (µs)</th><th>r8 b6 set (µs)</th></tr>{tabB}</table></details>
<h3>Phase noise, both PLLs combined</h3><p>COM7 at power step 12, CW 1 s bursts, 3 captures each. The median spectrum around the tone is shown. A faster receive loop trades about 0.5 dB less noise at 100–200 kHz for about 1.2 dB more at 400–700 kHz. The slow code peaks at 100–200 kHz. All differences are ≤1.5 dB.</p>
<svg viewBox="0 0 {W} {H}" role="img" aria-label="Phase noise around the tone for three loop settings">{sC}</svg>
<details><summary>Table: dBc/Hz by offset band, median of 4 captures</summary><table><tr><th>setting</th>{"".join(f"<th>{k}</th>" for k in BK)}</tr>{tabC}</table></details>
<div id="tip"></div>
<script>
const D={{A:{json.dumps(dataA)},C:{json.dumps(dataC)}}};
const W={W},L={L},R={R},tip=document.getElementById('tip');
document.querySelectorAll('.hit').forEach(h=>{{
 const p=h.dataset.p,d=D[p],svg=h.ownerSVGElement,xh=document.getElementById('xh'+p);
 const xs=p=='A'?d.t.map(v=>L+(v+2)/14*(W-L-R)):d.t.map(v=>L+(Math.log10(v)-Math.log10(4e3))/(Math.log10(3e6)-Math.log10(4e3))*(W-L-R));
 h.addEventListener('mousemove',e=>{{
  const pt=svg.createSVGPoint();pt.x=e.clientX;pt.y=e.clientY;const q=pt.matrixTransform(svg.getScreenCTM().inverse());
  let k=0;for(let i=1;i<xs.length;i++)if(Math.abs(xs[i]-q.x)<Math.abs(xs[k]-q.x))k=i;
  xh.setAttribute('x1',xs[k]);xh.setAttribute('x2',xs[k]);xh.setAttribute('visibility','visible');
  const head=p=='A'?d.t[k].toFixed(2)+' µs':(d.t[k]>=1e6?(d.t[k]/1e6).toFixed(2)+' MHz':(d.t[k]/1e3).toFixed(0)+' kHz');
  tip.innerHTML='<b>'+head+'</b><br>'+d.n.map((n,i)=>'<span style="display:inline-block;width:10px;height:3px;background:var(--s'+(i+1)+');vertical-align:middle;margin-right:5px"></span>'+n+': '+(p=='A'?d.y[i][k].toFixed(2):d.y[i][k].toFixed(1)+' dBc/Hz')).join('<br>');
  tip.style.display='block';tip.style.left=(e.pageX+14)+'px';tip.style.top=(e.pageY+10)+'px';}});
 h.addEventListener('mouseleave',()=>{{tip.style.display='none';xh.setAttribute('visibility','hidden');}});
}});
</script></body></html>"""
open("C:/mega/Projects/modem/nomodem/docs/img/pll_loop.html", "w", encoding="utf-8").write(html)
print("ok", [round(f["settle5"], 2) for f in fits]); print(tabG)
