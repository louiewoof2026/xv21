"""Roll forward smoothly until the way closes, then stop. Floor only.

    python examples/cruise.py --on-floor [--seconds 20] [--speed 200]

Shows the continuous-drive pattern: SetMotor REPLACES the move in progress,
so every cycle re-sends "go min(LOOKAHEAD, free - buffer)". The robot never
pauses between moves and never travels past what the latest scan saw.
Also watches the wheels: commanded straight, a growing left/right difference
means one side is held by something the bumper and LIDAR missed.
"""
import argparse
import sys
import time

from xv21 import Robot, free_along

LOOKAHEAD = 600     # mm each re-sent move asks for
WATCH_S = 0.6       # s window for the wheel check
CURVE_MM = 30       # L/R difference over the window that means one side is held
STALL_MM = 25       # less progress than this over the window = stalled


def cruise(r, seconds, speed):
    stop_buf = 200 + speed * 0.4          # mm always kept free beyond the commanded end
    hist, start, last_d, bad = [], time.monotonic(), 0, 0
    while time.monotonic() - start < seconds:
        t = r.tripped()
        if t:
            r.halt()
            return "contact %s" % t
        now = time.monotonic()
        lw, rw = r.wheel_positions()
        hist.append((now, lw, rw))
        while now - hist[0][0] > WATCH_S:
            hist.pop(0)
        if now - start > 1.0 and now - hist[0][0] > WATCH_S * 0.7:
            dl, dr = lw - hist[0][1], rw - hist[0][2]
            if abs(dl - dr) > CURVE_MM:
                r.halt()
                return "one wheel held (L %+.0f R %+.0f mm)" % (dl, dr)
            if last_d >= 150 and max(dl, dr) < STALL_MM:
                r.halt()
                return "stalled"
        s = r.scan()
        if not s.usable():
            bad += 1
            if bad >= 2:            # the move in force still ends inside the last good scan
                r.halt()
                return "LIDAR blind"
            continue
        bad = 0
        free = free_along(s.valid, 0)
        if free is None or free - stop_buf < 60:
            r.halt()
            return "way ahead closed (free %s mm)" % (None if free is None else int(free))
        last_d = int(min(LOOKAHEAD, free - stop_buf))
        r.drive(last_d, last_d, speed)
    r.halt()
    return "time up"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--on-floor", action="store_true")
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--speed", type=int, default=200)
    ap.add_argument("--port")
    a = ap.parse_args()
    if not a.on_floor:
        sys.exit("refusing: this drives the robot. Check it is on the floor, then add --on-floor.")
    with Robot.open(a.port, floor_confirmed=True) as r:
        if r.battery_volts() < 14.8:
            sys.exit("battery too low")
        with r.test_mode():
            r.lidar_start()
            if r.wait_lidar_ready() is None:
                sys.exit("LIDAR never came up")
            print(cruise(r, a.seconds, a.speed))


if __name__ == "__main__":
    main()
