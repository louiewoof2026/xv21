"""Serial link to a Neato XV robot: send one command, read its reply.

Every reply the robot sends ends with a Ctrl-Z byte (0x1A). Stopping the
read there makes a command take ~20 ms; waiting for the line to go quiet
instead costs ~0.6 s per command, which is too slow to watch the bumpers
while driving.
"""
import glob
import os
import sys
import time

EOT = b"\x1a"
BAUD = 115200
NEATO_VID = 0x2108          # application firmware; 0x0471:0xDF55 is the DFU bootloader


class LinkError(OSError):
    """The serial link failed or the robot went away (sleep, USB drop)."""


class PySerialTransport:
    """Cross-platform transport on pyserial (Windows, Linux, macOS)."""

    def __init__(self, port, baud=BAUD):
        import serial  # optional dependency
        self.port = port
        self.s = serial.Serial(port, baud, timeout=0, write_timeout=1)
        self.s.dtr = True
        self.s.rts = True

    def write(self, data):
        self.s.write(data)

    def read(self, timeout):
        end = time.monotonic() + timeout
        while True:
            n = self.s.in_waiting
            if n:
                return self.s.read(n)
            if time.monotonic() >= end:
                return b""
            time.sleep(0.005)

    def flush_input(self):
        self.s.reset_input_buffer()

    def close(self):
        self.s.close()


class TermiosTransport:
    """Standard-library transport for Linux (e.g. a Raspberry Pi without pyserial)."""

    def __init__(self, port, baud=BAUD):
        import termios
        self._termios = termios
        self.port = port
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        a = termios.tcgetattr(self.fd)
        a[0] = 0
        a[1] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[3] = 0
        a[4] = a[5] = getattr(termios, "B%d" % baud)
        termios.tcsetattr(self.fd, termios.TCSANOW, a)

    def write(self, data):
        os.write(self.fd, data)

    def read(self, timeout):
        import select
        r, _, _ = select.select([self.fd], [], [], timeout)
        return os.read(self.fd, 8192) if r else b""

    def flush_input(self):
        self._termios.tcflush(self.fd, self._termios.TCIFLUSH)

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


def open_transport(port):
    try:
        import serial  # noqa: F401
        return PySerialTransport(port)
    except ImportError:
        if sys.platform.startswith("linux"):
            return TermiosTransport(port)
        raise LinkError("pyserial is required on this platform: pip install pyserial")


def find_ports():
    """Serial ports that look like a Neato, best guess first."""
    try:
        from serial.tools import list_ports
        found = [p.device for p in list_ports.comports() if p.vid == NEATO_VID]
        if found:
            return found
    except ImportError:
        pass
    return sorted(glob.glob("/dev/ttyACM*"))


class Link:
    """One command at a time over a transport.

    The robot's USB device can drop and come back under a new name mid-run
    (seen on Linux: ttyACM0 -> ttyACM1, the board did not reset). Pass
    `port=None` to `reopen()` to take whichever Neato port appears.
    """

    def __init__(self, transport, now=time.monotonic):
        self.t = transport
        self.now = now

    @classmethod
    def open(cls, port=None):
        if port is None:
            ports = find_ports()
            if not ports:
                raise LinkError("no Neato serial port found (is the robot awake? press Start)")
            port = ports[0]
        return cls(open_transport(port))

    def command(self, text, timeout=5.0, idle=0.6):
        """Send `text`, return the reply without the echoed command or Ctrl-Z.

        `idle` is a fallback only: the read normally ends at Ctrl-Z.
        """
        self.t.flush_input()            # a late reply to an earlier command must not be read as this one's
        self.t.write((text + "\n").encode())
        buf = b""
        start = last = self.now()
        while self.now() - start < timeout:
            chunk = self.t.read(0.05)
            if chunk:
                buf += chunk
                last = self.now()
                if buf.rstrip().endswith(EOT):
                    break
            elif buf and self.now() - last > idle:
                break
        out = buf.decode(errors="replace").replace("\x1a", "").replace("\r", "")
        lines = out.split("\n")
        if lines and lines[0].strip() == text.strip() and text.strip():
            lines = lines[1:]
        return "\n".join(lines).strip("\n")

    def table(self, text, **kw):
        """Run a Get* command whose reply is `Label,Value` rows; return a dict."""
        return parse_table(self.command(text, **kw))

    def reopen(self, port=None, wait=5.0, sleep=time.sleep):
        self.t.close()
        end = self.now() + wait
        while self.now() < end:
            ports = [port] if port else find_ports()
            for p in ports:
                try:
                    self.t = open_transport(p)
                    self.command("", timeout=1)
                    return True
                except OSError:
                    pass
            sleep(0.2)
        return False

    def close(self):
        self.t.close()


def parse_table(reply):
    out = {}
    for line in reply.splitlines():
        if line.count(",") == 1:
            k, v = line.split(",", 1)
            out[k.strip()] = v.strip()
    return out
