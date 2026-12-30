import sys, time, serial
port = sys.argv[1]
s = serial.Serial(port, 115200, timeout=0.1); s.dtr = False; s.rts = True; time.sleep(0.2); s.rts = False; s.close()
buf = b""; t = time.monotonic()
while time.monotonic() - t < 15:
    try:
        s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.1; s.dtr = True; s.rts = False; s.open()
        break
    except Exception as e:
        time.sleep(0.05)
print("reopened after %.2f s" % (time.monotonic() - t))
t = time.monotonic()
while time.monotonic() - t < 10:
    buf += s.read(4096)
s.write(b"\r"); time.sleep(0.5); buf += s.read(4096)
print(len(buf)); print(buf.decode("utf-8", "replace")[-6000:])
