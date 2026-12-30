import sys, time, serial
port, secs, reset = sys.argv[1], float(sys.argv[2]), sys.argv[3] == "1"
s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.1; s.dtr = False; s.rts = False; s.open()
if reset:
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False; time.sleep(0.05)
s.write(b"\r")
t = time.monotonic(); buf = b""
while time.monotonic() - t < secs:
    buf += s.read(4096)
print(buf.decode("utf-8", "replace")[-4000:])
