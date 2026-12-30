import sys, time
sys.argv = [sys.argv[0]] + sys.argv[1:]
from lfl import op, cmd
t = op("COM7"); t.write(b"\x03\r"); time.sleep(0.5)
for c in sys.argv[1:]:
    print(cmd(t, c).strip())
t.close()
