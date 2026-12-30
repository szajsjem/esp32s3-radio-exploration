import sys, time, serial
port, secs = sys.argv[1], float(sys.argv[2])
s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.1; s.dtr = True; s.rts = False; s.open()
if len(sys.argv) > 3:   # USB-Serial-JTAG reset: RTS pulse with DTR low
    s.dtr = False; s.rts = True; time.sleep(0.2); s.rts = False; s.dtr = True
t = time.monotonic(); buf = b""
while time.monotonic() - t < secs:
    buf += s.read(4096)
    if b"lte> " in buf[-50:]: s.write(b"\r")
print(len(buf)); print(buf.decode("utf-8", "replace")[-5000:])
