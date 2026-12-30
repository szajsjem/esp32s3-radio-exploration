"""scan.py PLAN OUT.jsonl [TAG]: runs a plan (json list of [cfg, flags]) with a baseline at the start of every burst,
as many configs as fit in the burst; requeues captures without the tone (snr < -10) up to 2 times; skips configs
already ok in OUT (resume)."""
import sys, json, time, os, lfl
plan = json.load(open(sys.argv[1])); out = sys.argv[2]
tag = sys.argv[3] if len(sys.argv) > 3 else ""
done = {}
if os.path.exists(out):
    for l in open(out):
        d = json.loads(l)
        if d.get("ok") and not d.get("base"):
            k = (d["cfg"], d["flags"]); done[k] = done.get(k, 0) + 1
queue = []
cnt = {}
for c, f in plan:
    k = (c, f); cnt[k] = cnt.get(k, 0) + 1
    if cnt[k] > done.get(k, 0): queue.append((c, f, 0))
print(f"{len(queue)} to run ({len(plan) - len(queue)} done before)", flush=True)
R = lfl.Rig()
log = open(out, "a")
nb = 0; t_start = time.time()
while queue:
    R.burst(); time.sleep(0.03); t0 = time.monotonic(); nb += 1
    first = True
    while queue and time.monotonic() - t0 < 0.80:
        c, f, tries = ("-", 0, 0) if first else queue.pop(0)
        try:
            d = R.lf(c, f)
        except Exception as e:
            print("ERR", c, e, flush=True); R.r.write(b"\x03\r"); time.sleep(1)
            if not first: queue.append((c, f, tries + 1))
            first = False; continue
        d["bt"] = time.monotonic() - t0; d["burst"] = nb; d["base"] = first; d["tag"] = tag
        ok = "snr" in d and float(d["snr"]) > -10
        d["ok"] = ok
        log.write(json.dumps(d) + "\n"); log.flush()
        if not ok and not first and tries < 2: queue.append((c, f, tries + 1))
        first = False
    if nb % 20 == 0:
        print(f"burst {nb}, left {len(queue)}, {time.time()-t_start:.0f} s", flush=True)
print("done", nb, time.time() - t_start, flush=True)
