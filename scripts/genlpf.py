import json, numpy as np, collections
R = collections.defaultdict(dict)
for l in open("lbk6.jsonl"):
    d = json.loads(l)
    if d["tag"] == "rxlpf": R[d["code"]][d["f"]] = d["tot"]
fs = sorted(R[0]); ref = np.array([R[0][f] for f in fs])
CODES = [0x00, 0x18, 0x28, 0x30, 0x3e]
LIGHT = ["#84b9f3", "#519ced", "#257de0", "#1b64be", "#0e3d7e"]
DARK = ["#1757ac", "#2370cd", "#338ced", "#6aabf1", "#b6d5f8"]
rel = {c: np.array([R[c][f] for f in fs]) - ref for c in R}
W, H, L, Rm, T, B = 640, 300, 52, 16, 12, 36
YA, YB = -50, 5
def sx(v): return L + (v + 20) / 40 * (W - L - Rm)
def sy(v): return T + (YB - max(v, YA)) / (YB - YA) * (H - T - B)
s = ""
for v in range(-50, 1, 10):
    y = sy(v); s += f'<line x1="{L}" x2="{W-Rm}" y1="{y:.1f}" y2="{y:.1f}" stroke="var(--grid)"/><text x="{L-6}" y="{y+4:.1f}" text-anchor="end">{v}</text>'
for v in range(-20, 21, 4):
    x = sx(v); s += f'<text x="{x:.1f}" y="{H-B+16}" text-anchor="middle">{v:+d}</text><line x1="{x:.1f}" x2="{x:.1f}" y1="{H-B}" y2="{H-B+4}" stroke="var(--ink2)"/>'
for v in (-8, 8):
    x = sx(v); s += f'<line x1="{x:.1f}" x2="{x:.1f}" y1="{T}" y2="{H-B}" stroke="var(--ink2)" stroke-dasharray="2 4"/>'
s += f'<text x="{sx(0):.1f}" y="{T+12}" text-anchor="middle">16 MS/s Nyquist band</text>'
s += f'<line x1="{L}" x2="{W-Rm}" y1="{H-B}" y2="{H-B}" stroke="var(--ink2)"/>'
s += f'<text x="{(L+W-Rm)/2}" y="{H-4}" text-anchor="middle">tone offset from the LO (MHz)</text><text transform="translate(12,{(T+H-B)/2}) rotate(-90)" text-anchor="middle">level relative to code 00 (dB)</text>'
f_mhz = np.array(fs) / 1e6
for i, c in enumerate(CODES):
    pts = " ".join(f"{sx(a):.1f},{sy(b):.1f}" for a, b in zip(f_mhz, rel[c]))
    s += f'<polyline fill="none" stroke="var(--c{i})" stroke-width="2" stroke-linejoin="round" points="{pts}"/>'
s += f'<rect id="hit" x="{L}" y="{T}" width="{W-L-Rm}" height="{H-T-B}" fill="transparent"/><line id="xh" y1="{T}" y2="{H-B}" stroke="var(--ink2)" stroke-dasharray="3 3" visibility="hidden"/>'
data = {"f": [round(float(v), 4) for v in f_mhz], "y": [[round(float(v), 1) for v in rel[c]] for c in CODES], "n": [f"code {c:02x}" for c in CODES]}
lg = "".join(f'<span style="background:var(--c{i})"></span>code {c:02x}' for i, c in enumerate(CODES))
# table: crossings on + side
def cross(c, lvl):
    for f, v in zip(f_mhz, rel[c]):
        if f > 0.5 and v <= lvl: return f"{f:.1f}"
    return "&gt; 20"
tab = "".join(f"<tr><td>{c:02x}</td>" + "".join(f"<td>{cross(c, l)}</td>" for l in (-3, -10, -20, -30, -40)) +
              f"<td>{rel[c][list(f_mhz).index(8.75)]:.1f}</td></tr>" for c in sorted(R))
cv = ";".join(f"--c{i}:{LIGHT[i]}" for i in range(5)); cvd = ";".join(f"--c{i}:{DARK[i]}" for i in range(5))
html = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>RX low-pass response through the DAC→ADC loopback</title><style>
:root{{--ink:var(--foreground,#191919);--ink2:var(--muted-foreground,#666);--grid:var(--border,#e4e4e4);--bg:var(--background,#fff);{cv}}}
@media (prefers-color-scheme:dark){{:root{{{cvd}}}}}
body{{font-size:14px;max-width:680px}} h2{{font-size:16px;margin:0 0 4px}} p{{color:var(--ink2);margin:2px 0 6px}}
svg{{width:100%;height:auto;display:block;overflow:visible}} svg text{{fill:var(--ink2);font-size:12px}}
#tip{{position:absolute;pointer-events:none;background:var(--popover,var(--bg));border:1px solid var(--grid);padding:4px 8px;font-size:12px;display:none;border-radius:4px;color:var(--ink)}}
.lg{{font-size:13px;color:var(--ink)}} .lg span{{display:inline-block;width:14px;height:3px;vertical-align:middle;margin:0 4px 0 12px;border-radius:2px}} .lg span:first-child{{margin-left:0}}
table{{border-collapse:collapse;margin-top:6px}} td,th{{padding:3px 8px;border-bottom:1px solid var(--grid);text-align:right;font-size:13px}} td:first-child,th:first-child{{text-align:left}}
details{{margin-top:6px}} summary{{cursor:pointer;color:var(--ink2);font-size:13px}}
</style></head><body>
<h2>RX low-pass filter, 0x67 regs 4/5, measured through the DAC→ADC loopback</h2>
<p>The FE tone generator steps from −20 to +20 MHz in 625 kHz steps. The capture runs at 16 MS/s, so tones outside ±8 MHz (dotted lines) are read at their alias. Levels are relative to code 00, the boot value, which is flat within 2 dB out to ±20 MHz. Both regs set to the same code. Below −50 dB the curves are clipped to the axis.</p>
<div class="lg">{lg}</div>
<svg viewBox="0 0 {W} {H}" role="img" aria-label="Filter response for five low-pass codes">{s}</svg>
<details><summary>Table: first + side step at or below each level (MHz), all codes</summary><table><tr><th>code</th><th>−3 dB</th><th>−10 dB</th><th>−20 dB</th><th>−30 dB</th><th>−40 dB</th><th>at 8.75 MHz (dB)</th></tr>{tab}</table></details>
<div id="tip"></div>
<script>
const D={json.dumps(data)},W={W},L={L},R={Rm},tip=document.getElementById('tip'),h=document.getElementById('hit'),svg=h.ownerSVGElement,xh=document.getElementById('xh');
const xs=D.f.map(v=>L+(v+20)/40*(W-L-R));
h.addEventListener('mousemove',e=>{{
 const pt=svg.createSVGPoint();pt.x=e.clientX;pt.y=e.clientY;const q=pt.matrixTransform(svg.getScreenCTM().inverse());
 let k=0;for(let i=1;i<xs.length;i++)if(Math.abs(xs[i]-q.x)<Math.abs(xs[k]-q.x))k=i;
 xh.setAttribute('x1',xs[k]);xh.setAttribute('x2',xs[k]);xh.setAttribute('visibility','visible');
 tip.innerHTML='<b>'+(D.f[k]>0?'+':'')+D.f[k].toFixed(3)+' MHz</b><br>'+D.n.map((n,i)=>'<span style="display:inline-block;width:10px;height:3px;background:var(--c'+i+');vertical-align:middle;margin-right:5px"></span>'+n+': '+D.y[i][k].toFixed(1)+' dB').join('<br>');
 tip.style.display='block';tip.style.left=(e.pageX+14)+'px';tip.style.top=(e.pageY+10)+'px';}});
h.addEventListener('mouseleave',()=>{{tip.style.display='none';xh.setAttribute('visibility','hidden');}});
</script></body></html>"""
open("C:/mega/Projects/modem/nomodem/docs/img/rx_lpf.html", "w", encoding="utf-8").write(html)
print("ok", len(fs), [round(float(rel[c].min()),1) for c in CODES])
