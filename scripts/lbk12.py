import json
from lbsetup import *
def selraw_cfg(cfg, nw, ctrl=None):
    o = cmd(r, f"selraw {cfg:x} {nw}" + (f" {ctrl:x}" if ctrl else ""), 60)
    rate = float(re.search(r"([\d.]+) MS/s", o).group(1)) * 1e6
    w = np.zeros(nw, np.uint32)
    for m in re.finditer(r"W(\d+)((?: [0-9a-f]{8})+)", o):
        i0 = int(m.group(1)); v = [int(x, 16) for x in m.group(2).split()]; w[i0:i0 + len(v)] = v
    return w, rate
L = Loop(); store = {}
try:
    for F in (0x10, 0x80, None):
        L.tone(F)
        for cfg in (0x000c2040, 0x010c2040):
            for ctrl in (1 << 15, 0, 1 << 16):
                w, rate = selraw_cfg(cfg, 2048, ctrl); sent = int(np.sum(w == 0xa5a0055a))
                store[f"{F}_{cfg:x}_{ctrl:x}"] = (w.tolist(), rate)
                ww = w[w != 0xa5a0055a]
                print(f"tone {F} cfg {cfg:08x} ctrl {ctrl:06x}: {rate/1e6:7.3f} MS/s, unwritten {sent}, distinct {len(set(ww.tolist()))}, first " +
                      " ".join(f"{x:08x}" for x in ww[:10]), flush=True)
finally:
    L.close()
json.dump(store, open("lbk12.json", "w"))
