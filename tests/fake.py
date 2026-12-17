"""A fake robot on the other end of the serial line."""


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakeTransport:
    """Answers commands like the robot: echo, reply, Ctrl-Z.

    `replies` maps a command (or its first word) to reply text or a callable.
    Every command sent is kept in `sent`.
    """

    def __init__(self, replies=None, clock=None, chunk=7):
        self.replies = dict(replies or {})
        self.sent = []
        self.pending = b""
        self.clock = clock
        self.chunk = chunk          # deliver replies a few bytes at a time, like a UART
        self.closed = False

    def write(self, data):
        cmd = data.decode().strip()
        self.sent.append(cmd)
        r = self.replies.get(cmd, self.replies.get(cmd.split(" ")[0] if cmd else "", ""))
        if callable(r):
            r = r(cmd)
        self.pending += (cmd + "\r\n" + r.replace("\n", "\r\n") + "\r\n\x1a").encode()

    def read(self, timeout):
        if self.clock:
            self.clock.sleep(0.001)
        out, self.pending = self.pending[:self.chunk], self.pending[self.chunk:]
        return out

    def flush_input(self):
        self.pending = b""

    def close(self):
        self.closed = True


CHARGER = """Label,Value
FuelPercent,82
ConfidentOnFuel,0
ExtPwrPresent,1
VBattV,17.59
VExtV,18.33"""

DIGITAL_CLEAR = """Digital Sensor Name, Value
SNSR_DC_JACK_CONNECT,0
SNSR_DUSTBIN_IS_IN,1
SNSR_LEFT_WHEEL_EXTENDED,0
SNSR_RIGHT_WHEEL_EXTENDED,0
LSIDEBIT,0
LFRONTBIT,0
RSIDEBIT,0
RFRONTBIT,0"""


def scan_reply(dist=lambda a: 1500, err=lambda a: "0", hz="5.00"):
    rows = ["AngleInDegrees,DistInMM,Intensity,ErrorCodeHEX"]
    for a in range(360):
        d = dist(a)
        rows.append("%d,%d,%d,%s" % (a, d, 0 if d == 0 else 200, err(a)))
    rows.append("ROTATION_SPEED,%s" % hz)
    return "\n".join(rows)
