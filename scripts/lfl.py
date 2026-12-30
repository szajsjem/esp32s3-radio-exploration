"""lfl.py: helpers for the lf scans. COM7 sends the CW reference (chirp_tx cw, <=1 s, 9x rest enforced there);
COM6 (chirp_corr) runs `lf` configs during each burst. Results appended as JSON lines."""
import re, time, json, serial, numpy as np

ansi = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
TONE = 1550.8


def op(port):
    s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.02; s.dtr = True; s.rts = False; s.open()
    return s


def cmd(s, c, idle=8.0):
    s.reset_input_buffer(); s.write(c.encode() + b"\r")
    buf = bytearray(); last = time.monotonic()
    while True:
        d = s.read(65536)
        if d: buf += d; last = time.monotonic()
        txt = ansi.sub(b"", bytes(buf))
        if txt.rstrip().endswith(b"lte>"): return txt.decode("latin1")
        if time.monotonic() - last > idle: raise RuntimeError("no prompt: " + c + " " + txt[-300:].decode("latin1"))


def parse_lf(txt):
    r = {}
    for ln in txt.splitlines():
        ln = ln.strip()
        if ln.startswith("LF "):
            for kv in ln[3:].split():
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    r[k] = v
        elif ln.startswith("LFP"):
            r["P"] = [int(v) for v in ln.split()[1:]]
        elif ln.startswith("LFA"):
            r["A"] = [int(v) for v in ln.split()[1:]]
        elif ln.startswith("LF capture") or ln.startswith("lf:"):
            r["err"] = ln
    return r


class Rig:
    def __init__(self, amp=511, freq=2450):
        self.r = op("COM6"); self.t = op("COM7")
        for s in (self.r, self.t):
            s.write(b"\x03\r"); time.sleep(0.2)
        print(cmd(self.r, f"freq {freq}").strip().splitlines()[1])
        print(cmd(self.t, "tx off").strip().splitlines()[0])
        print(cmd(self.t, f"amp {amp}").strip().splitlines()[0])
        self.last_burst = 0.0

    def burst(self, ms=1000):
        """start a CW burst; waits for the enforced rest (9x) since the previous one"""
        wait = self.last_burst + ms * 10 / 1000.0 + 0.3 - time.monotonic()
        if wait > 0: time.sleep(wait)
        for _ in range(5):
            o = cmd(self.t, f"cw 1500 {ms}")
            m = re.search(r"resting, (\d+) ms left", o)
            if not m: break
            time.sleep(int(m.group(1)) / 1000.0 + 0.2)
        else:
            raise RuntimeError("cw refused: " + o)
        if not re.search(r"cw 1500 kHz \d+ ms: 0", o):
            raise RuntimeError("cw: " + o)
        self.last_burst = time.monotonic()
        time.sleep(0.03)
        return o

    def lf(self, cfg="-", flags=0, half=250.0, tone=TONE):
        o = cmd(self.r, f"lf {tone} {half} {flags} {cfg}", 5.0)
        d = parse_lf(o)
        d["cfg"] = cfg; d["flags"] = flags; d["half"] = half; d["t"] = time.time()
        return d

    def run(self, items, ms=1000, per_burst_s=0.85, log=None):
        """items: list of (cfg, flags); runs as many as fit in each burst; returns results"""
        out = []; i = 0
        while i < len(items):
            self.burst(ms); t0 = time.monotonic()
            while i < len(items) and time.monotonic() - t0 < per_burst_s:
                cfg, fl = items[i]
                d = self.lf(cfg, fl)
                d["bt"] = time.monotonic() - t0
                out.append(d); i += 1
                if log:
                    log.write(json.dumps(d) + "\n"); log.flush()
        return out
