import sys, time, serial
port, secs = sys.argv[1], float(sys.argv[2]); buf = b""; t = time.monotonic(); opens = 0
while time.monotonic() - t < secs:
    try:
        s = serial.Serial(); s.port = port; s.baudrate = 115200; s.timeout = 0.1; s.dtr = True; s.rts = False; s.open(); opens += 1
        s.write(b"\r")
        while time.monotonic() - t < secs: buf += s.read(4096)
    except Exception as e:
        time.sleep(0.05)
print("opens", opens, "bytes", len(buf)); print(buf.decode("utf-8", "replace")[-6000:])
