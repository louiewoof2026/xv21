"""xv21: talk to a Neato XV-series robot vacuum over its USB serial port.

Unofficial. Not affiliated with or endorsed by Neato Robotics.
"""
from .geometry import XV, Body, free_along, path_block, turn_conflicts, turn_wheel_mm
from .lidar import Scan, parse_scan, sectors, xy
from .link import Link, LinkError, find_ports
from .lock import PortBusy, PortLock
from .robot import ReplyError, Robot, SafetyError

__version__ = "0.1.0"

__all__ = [
    "Robot", "SafetyError", "ReplyError", "Link", "LinkError", "find_ports",
    "PortLock", "PortBusy", "Scan", "parse_scan", "sectors", "xy",
    "Body", "XV", "path_block", "turn_conflicts", "free_along", "turn_wheel_mm",
]
