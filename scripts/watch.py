import time, serial.tools.list_ports as L
t = time.monotonic(); prev = None
while time.monotonic() - t < 12:
    cur = sorted(p.device for p in L.comports())
    if cur != prev: print("%.2f" % (time.monotonic() - t), cur); prev = cur
    time.sleep(0.05)
