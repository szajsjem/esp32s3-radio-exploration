"""wkey.py LOG [REPS]: key the Wi-Fi from this PC with UDP broadcast (the AP must send broadcast over the air at its
basic rate to every client) only while COM6 records `bpow 500`, and compare keyed vs idle captures at each LO:
2450 (2.4 GHz band, validation), 2760 (2 x LO = 5520), 1840 forced max cap (3 x LO = 5520), controls 2735 (5470) and
1856 forced (5568). About 250 packets/s x 1400 bytes (~2.8 Mb/s) during each keyed capture only. COM6 receives only."""
import re, sys, time, socket, threading, statistics, serial
LOG = sys.argv[1]; REPS = int(sys.argv[2]) if len(sys.argv) > 2 else 6
# LAN_IP: this PC's address on the Wi-Fi LAN; BCAST: that LAN's broadcast address
LAN_IP = sys.argv[3] if len(sys.argv) > 3 else "192.168.1.2"; BCAST = sys.argv[4] if len(sys.argv) > 4 else "192.168.1.255"
ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
s = serial.Serial(); s.port = "COM6"; s.baudrate = 115200; s.timeout = 0.05; s.dtr = True; s.rts = False; s.open()
lf = open(LOG, "a", encoding="utf-8")
def cmd(c, idle=30):
    s.reset_input_buffer(); s.write(c.encode() + b"\r"); buf = b""; last = time.monotonic()
    while True:
        d = s.read(4096)
        if d: buf += d; last = time.monotonic()
        if ansi.sub(b"", buf[-200:]).endswith(b"lte> "): break
        if time.monotonic() - last > idle: sys.exit(f"no prompt: {c}: {buf[-500:]!r}")
    t = ansi.sub(b"", buf).decode("utf-8", "replace").replace("\r", ""); lf.write(f">>> {c}\n{t}\n"); lf.flush(); return t
s.write(b"\x03\r"); time.sleep(0.4); s.reset_input_buffer()
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
sock.bind((LAN_IP, 0))
on = threading.Event(); sent = [0]
def sender():
    pkt = b"\x00" * 1400
    while True:
        on.wait(); t = time.perf_counter()
        while on.is_set():
            sock.sendto(pkt, (BCAST, 9)); sent[0] += 1
            t += 1 / 250; dt = t - time.perf_counter()
            if dt > 0: time.sleep(dt)
threading.Thread(target=sender, daemon=True).start()
CFG = [("2450 2.4G", ["losplit 0", "freq 2450"]), ("2760 2xLO", ["losplit 0", "freq 2760"]),
       ("2735 ctrl", ["losplit 0", "freq 2735"]), ("1840 3xLO", ["losplit 0", "vcohold 1860 17f 9f 1840000"]),
       ("1856 ctrl", ["losplit 0", "vcohold 1860 17f 9f 1856000"])]
def grab(keyed):
    if keyed: on.set(); time.sleep(0.05)
    t = cmd("bpow 500")
    on.clear()
    g = lambda r: re.search(r, t)
    return dict(mean=float(g(r"mean \S+ \((-?[\d.]+) dB")[1]), cv=float(g(r"sd/mean ([\d.]+)")[1]),
                o3=float(g(r"over \+3 dB ([\d.]+)%")[1]), bursts=int(g(r"bursts over \S+ dB: (\d+)")[1]),
                med=float(g(r"over median (\d+)")[1]), rc=int(g(r"rc (-?\d+)")[1]))
res = {c: {0: [], 1: []} for c, _ in CFG}
for rep in range(REPS):
    for c, setup in CFG:
        for x in setup: cmd(x)
        for keyed in ((0, 1) if rep % 2 else (1, 0)):
            res[c][keyed].append(grab(keyed))
    print(f"rep {rep} done, {sent[0]} packets sent so far", flush=True)
cmd("freq 2450")
print(f"{'LO':10s} {'metric':7s} {'idle':>22s} {'keyed':>22s}  diff/pooled sd")
for c, _ in CFG:
    for k in ("med", "mean", "cv", "o3", "bursts"):
        a = [r[k] for r in res[c][0]]; b = [r[k] for r in res[c][1]]
        sd = (statistics.pstdev(a) + statistics.pstdev(b)) / 2 or 1e-9
        f = lambda v: f"{statistics.mean(v):9.4f} ±{statistics.pstdev(v):8.4f}"
        print(f"{c:10s} {k:7s} {f(a):>22s} {f(b):>22s}  {(statistics.mean(b) - statistics.mean(a)) / sd:+6.1f}")
    print(f"{c:10s} rc     " + " ".join(str(r["rc"]) for r in res[c][0] + res[c][1]))
