"""xv21 command line.

  xv21 ports                        list serial ports that look like a Neato
  xv21 info | charger | sensors | motors | err      read-only, safe any time
  xv21 get <Get... command>         any read-only Get* / Help command, raw reply
  xv21 scan [--csv FILE]            TestMode + LIDAR, prints 8 sectors; nothing moves
  xv21 move <mm> [--speed S] --on-floor     straight move, LIDAR- and bumper-guarded
  xv21 turn <deg> [--speed S] --on-floor    in-place turn (+ = clockwise), sweep-checked

--on-floor is your statement that a person has checked the robot is on the
floor with nothing to fall off. move/turn refuse to run without it.
"""
import argparse
import sys

from . import geometry
from .lidar import sectors
from .link import find_ports
from .robot import Robot, SafetyError


def _print_table(t):
    for k, v in t.items():
        print("%-28s %s" % (k, v))


def _print_scan(s):
    print("LIDAR %s Hz, %d of 360 degrees returning" % (s.rotation_hz, len(s.valid)))
    for name, d, a, n in sectors(s.valid):
        if d is None:
            print("  %-11s no returns" % name)
        else:
            print("  %-11s nearest %5d mm at %3d deg  (%d returns)" % (name, d, a, n))


def main(argv=None):
    ap = argparse.ArgumentParser(prog="xv21", description=__doc__.split("\n")[0])
    ap.add_argument("--port", help="serial port (default: auto-detect)")
    ap.add_argument("--lock", help="lock file shared by every program using this port")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("ports", "info", "charger", "sensors", "motors", "err"):
        sub.add_parser(name)
    g = sub.add_parser("get")
    g.add_argument("command", nargs="+")
    sc = sub.add_parser("scan")
    sc.add_argument("--csv")
    for name, unit in (("move", "mm"), ("turn", "deg")):
        m = sub.add_parser(name)
        m.add_argument("amount", type=float, help=unit)
        m.add_argument("--speed", type=int, default=100)
        m.add_argument("--on-floor", action="store_true")
        if name == "turn":
            m.add_argument("--mm-per-deg", type=float, default=geometry.MM_PER_DEG_HARD)
    a = ap.parse_args(argv)

    if a.cmd == "ports":
        for p in find_ports():
            print(p)
        return 0
    if a.cmd == "get":
        raw = " ".join(a.command)
        if not (raw.startswith("Get") or raw.startswith("Help")):
            print("refusing: `get` only sends Get* and Help commands", file=sys.stderr)
            return 2
    if a.cmd in ("move", "turn") and not a.on_floor:
        print("refusing: %s moves the robot. Check it is on the floor, then add --on-floor." % a.cmd,
              file=sys.stderr)
        return 2

    with Robot.open(a.port, a.lock, floor_confirmed=getattr(a, "on_floor", False)) as r:
        if a.cmd == "info":
            print(r.version())
        elif a.cmd == "charger":
            _print_table(r.charger())
        elif a.cmd == "sensors":
            _print_table(r.digital())
        elif a.cmd == "motors":
            _print_table(r.motors())
        elif a.cmd == "err":
            print(r.error() or "(no error stored)")
        elif a.cmd == "get":
            print(r.link.command(raw))
        else:
            return _with_lidar(r, a)
    return 0


def _with_lidar(r, a):
    print("battery %.2f V" % r.battery_volts())
    moving = a.cmd in ("move", "turn")
    if moving:
        t = r.tripped()
        if t:
            print("refusing: sensors already tripped: %s" % t, file=sys.stderr)
            return 3
    with r.test_mode():
        r.lidar_start()
        s = r.wait_lidar_ready()
        if s is None:
            print("LIDAR never produced a clean scan (belt? warm-up?)", file=sys.stderr)
            return 3
        _print_scan(s)
        if a.cmd == "scan":
            if a.csv:
                with open(a.csv, "w") as f:
                    f.write(s.to_csv())
            return 0
        if a.cmd == "move":
            if a.amount < 0:
                print("note: the LIDAR sees behind, but reverse moves should stay short")
            blk = geometry.path_block(s.valid, a.amount)
            if blk:
                print("refusing: something %d mm away at %d deg is in the path" % (blk[1], blk[0]),
                      file=sys.stderr)
                return 3
            lw = rw = int(a.amount)
        else:
            near = geometry.turn_conflicts(s.valid, a.amount)
            if near:
                ang, d = min(near, key=lambda k: k[1])
                print("refusing: %d mm at %d deg is inside the turn's sweep" % (d, ang), file=sys.stderr)
                return 3
            lw, rw = geometry.turn_wheel_mm(a.amount, a.mm_per_deg)
        try:
            hit = r.guarded_move(lw, rw, a.speed)
        except SafetyError as e:
            print("refusing: %s" % e, file=sys.stderr)
            return 3
        if hit:
            print("CONTACT: %s. Halted." % hit)
            return 4
        print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
