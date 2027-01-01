"""hl.py: a persistent serial session to a board running a lab shell (chirp_corr), for scripts that run many commands.

    from hl import Board
    rx = Board("COM6"); lines = rx.cmd("freq 2437", until=r"^freq", timeout=10)
"""
import re, time, serial


class Board:
    def __init__(self, port, baud=115200):
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, baud, 0.05
        self.s.dtr = False
        self.s.rts = False
        self.s.open()
        self.buf = b""
        self.s.write(b"\r")
        time.sleep(0.2)
        self.s.reset_input_buffer()

    def lines(self, timeout):
        """Lines as they come, until timeout seconds pass without the caller stopping."""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            self.buf += self.s.read(65536)
            while b"\n" in self.buf:
                l, self.buf = self.buf.split(b"\n", 1)
                l = l.decode(errors="replace").rstrip()
                if l:
                    yield l

    def cmd(self, c, until=None, timeout=5.0, echo=False):
        """Send c; collect lines until a line matches `until` (regex) or timeout. Returns the list of lines."""
        self.s.reset_input_buffer()
        self.buf = b""
        self.s.write(c.encode() + b"\r")
        out = []
        rx = re.compile(until) if until else None
        for l in self.lines(timeout):
            if echo:
                print(l, flush=True)
            out.append(l)
            if rx and rx.search(l):
                break
        return out

    def close(self):
        self.s.close()
