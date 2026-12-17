"""The robot: sensors, TestMode, LIDAR and wheels, with the safety rules built in.

Things that are easy to get wrong on this robot (all measured on hardware):

* `SetMotor` REPLACES the move in progress; it does not queue. The new
  distance counts from where the wheels are now. To drive continuously,
  re-send a bounded move several times a second.
* A 0-distance `SetMotor` is rejected, so it stops nothing. The only real
  stop is disabling both wheels and enabling them again (`halt()`).
* In TestMode the robot does not protect itself: no drop or bumper
  reflexes. Nothing moves unless commanded, but anything commanded moves.
"""
import time
from contextlib import contextmanager

from .lidar import parse_scan
from .link import Link
from .lock import PortLock

BUMPERS = ("LSIDEBIT", "LFRONTBIT", "RSIDEBIT", "RFRONTBIT")
WHEEL_DROPS = ("SNSR_LEFT_WHEEL_EXTENDED", "SNSR_RIGHT_WHEEL_EXTENDED")


class SafetyError(RuntimeError):
    """Refused: the command could move the robot and a precondition failed."""


class ReplyError(RuntimeError):
    """The robot's reply was missing or unreadable."""


class Robot:
    """Talk to one XV robot.

    `floor_confirmed=True` is your statement that a person has checked the
    robot is on the floor with nothing to fall off. Without it, nothing that
    can move the wheels is sent.
    """

    def __init__(self, link, floor_confirmed=False, sleep=time.sleep, now=time.monotonic):
        self.link = link
        self.floor_confirmed = floor_confirmed
        self.sleep, self.now = sleep, now
        self.in_test_mode = False
        self.lidar_on = False
        self.lock = None

    @classmethod
    def open(cls, port=None, lock_path=None, floor_confirmed=False):
        lock = PortLock(lock_path).acquire()
        try:
            r = cls(Link.open(port), floor_confirmed=floor_confirmed)
        except Exception:
            lock.release()
            raise
        r.lock = lock
        r.link.command("")       # clear anything half-typed
        return r

    def close(self):
        try:
            self.link.close()
        finally:
            if self.lock:
                self.lock.release()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # --- read-only: safe at any time ------------------------------------
    def version(self):
        return self.link.command("GetVersion")

    def charger(self):
        return self._table("GetCharger", "VBattV")

    def digital(self):
        return self._table("GetDigitalSensors")

    def analog(self):
        return self._table("GetAnalogSensors")

    def motors(self):
        return self._table("GetMotors")

    def error(self):
        """Stored error text, '' if none."""
        return self.link.command("GetErr").strip()

    def battery_volts(self):
        """VBattV. FuelPercent is a guess until ConfidentOnFuel is 1."""
        return float(self.charger()["VBattV"])

    def tripped(self, ignore=()):
        """Bumper and wheel-drop bits that are set."""
        d = self.digital()
        if not d:
            raise ReplyError("GetDigitalSensors reply unreadable")
        return [b for b in BUMPERS + WHEEL_DROPS if b not in ignore and d.get(b, "0") == "1"]

    def wheel_positions(self):
        """(left_mm, right_mm) odometer. Counters may reset when TestMode ends."""
        m = self.motors()
        try:
            return float(m["LeftWheel_PositionInMM"]), float(m["RightWheel_PositionInMM"])
        except (KeyError, ValueError):
            raise ReplyError("GetMotors reply unreadable")

    def wheel_load(self):
        """(left %, right %). Only meaningful DURING a move (reads 0 after).
        Not a stall signal on its own: thick rugs read 80-100 % in normal driving."""
        m = self.motors()
        try:
            return int(m["LeftWheel_Load%"]), int(m["RightWheel_Load%"])
        except (KeyError, ValueError):
            raise ReplyError("GetMotors reply unreadable")

    def _table(self, cmd, required=None):
        t = self.link.table(cmd)
        if required and required not in t:
            raise ReplyError("%s reply unreadable (port contention or noise?)" % cmd)
        return t

    # --- TestMode and LIDAR ---------------------------------------------
    @contextmanager
    def test_mode(self):
        """TestMode for the duration of the block. On the way out, always:
        stop the wheels, stop the turret, leave TestMode (retrying once
        through a reopened port if the USB link dropped)."""
        self.link.command("TestMode On")
        self.in_test_mode = True
        try:
            yield self
        finally:
            self._restore()

    def _restore(self):
        for attempt in range(2):
            try:
                self.link.command("SetMotor LWheelDisable RWheelDisable", timeout=1, idle=0.1)
                self.link.command("SetMotor LWheelEnable RWheelEnable", timeout=1, idle=0.1)
                if self.lidar_on:
                    self.link.command("SetLDSRotation Off")
                    self.lidar_on = False
                self.link.command("TestMode Off")
                self.in_test_mode = False
                return
            except OSError:
                if attempt or not self.link.reopen():
                    raise

    def lidar_start(self):
        self._need_test_mode("SetLDSRotation")
        self.link.command("SetLDSRotation On")
        self.lidar_on = True

    def lidar_stop(self):
        if self.lidar_on:
            self.link.command("SetLDSRotation Off")
            self.lidar_on = False

    def scan(self):
        self._need_test_mode("GetLDSScan")
        return parse_scan(self.link.command("GetLDSScan", timeout=15, idle=0.9))

    def wait_lidar_ready(self, timeout=12.0, settle=5.0, clean_needed=2, min_points=60):
        """After lidar_start(): wait until scans are live and real.
        Never trusts a scan before `settle` seconds (the turret replays its old
        scan), then needs `clean_needed` scans in a row with few warm-up rows.
        Returns the last good scan, or None on timeout."""
        start = self.now()
        clean = 0
        while self.now() - start < timeout:
            self.sleep(0.3)
            s = self.scan()
            if self.now() - start < settle:
                continue
            clean = clean + 1 if s.usable(min_points) and s.warming < 10 else 0
            if clean >= clean_needed:
                return s
        return None

    # --- motion: floor only ---------------------------------------------
    def drive(self, left_mm, right_mm, speed):
        """Start a move. REPLACES any move in progress, measured from the
        wheels' current position. Returns at once; poll while it runs."""
        self._need_floor("SetMotor")
        self._need_test_mode("SetMotor")
        left_mm, right_mm, speed = int(left_mm), int(right_mm), int(speed)
        if left_mm == 0 and right_mm == 0:
            raise ValueError("a 0-distance move is rejected by the robot; use halt() to stop")
        if not 0 < speed <= 350:
            raise ValueError("speed must be 1-350 mm/s")
        self.link.command("SetMotor LWheelDist %d RWheelDist %d Speed %d" % (left_mm, right_mm, speed),
                          timeout=1, idle=0.2)

    def halt(self):
        """Stop the wheels now: disable both, then re-enable them.
        Safe to call at any time, including when nothing is moving."""
        self.link.command("SetMotor LWheelDisable RWheelDisable", timeout=1, idle=0.1)
        self.link.command("SetMotor LWheelEnable RWheelEnable", timeout=1, idle=0.1)

    def guarded_move(self, left_mm, right_mm, speed, poll=0.15, extra_s=2.5, ignore=()):
        """drive() and watch the bumpers and wheel drops until the move should
        be done. Halts and returns the tripped bits on contact, else []."""
        t = self.tripped(ignore)
        if t:
            raise SafetyError("sensors already tripped: %s" % t)
        self.drive(left_mm, right_mm, speed)
        end = self.now() + max(abs(left_mm), abs(right_mm)) / speed + extra_s
        while self.now() < end:
            t = self.tripped(ignore)
            if t:
                self.halt()
                return t
            self.sleep(poll)
        return []

    def _need_floor(self, what):
        if not self.floor_confirmed:
            raise SafetyError("%s can move the robot: open it with floor_confirmed=True "
                              "only after a person has checked it is on the floor" % what)

    def _need_test_mode(self, what):
        if not self.in_test_mode:
            raise SafetyError("%s only works in TestMode: use `with robot.test_mode():`" % what)
