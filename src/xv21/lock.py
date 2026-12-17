"""One process on the serial port at a time.

Two programs reading the same port steal each other's replies: a bumper
watcher left running once garbled a drive's LIDAR scan. Every program that
talks to the robot should hold this lock.
"""
import os
import tempfile


class PortBusy(RuntimeError):
    pass


class PortLock:
    def __init__(self, path=None):
        self.path = path or os.path.join(tempfile.gettempdir(), "xv21-serial.lock")
        self.f = None

    def acquire(self):
        self.f = open(self.path, "a+")
        try:
            try:
                import fcntl
                fcntl.flock(self.f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except ImportError:
                import msvcrt
                self.f.seek(0)
                msvcrt.locking(self.f.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            self.f.close()
            self.f = None
            raise PortBusy("another process holds the robot's serial port (%s)" % self.path)
        return self

    def release(self):
        if self.f:
            self.f.close()   # closing the file drops the lock on both platforms
            self.f = None

    def __enter__(self):
        return self.acquire()

    def __exit__(self, *exc):
        self.release()
