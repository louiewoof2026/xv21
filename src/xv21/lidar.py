"""GetLDSScan parsing.

Reply format: 360 rows `AngleInDegrees,DistInMM,Intensity,ErrorCodeHEX`
then `ROTATION_SPEED,<Hz>`. Angle 0 is the front of the robot and angles
run counter-clockwise (seen from above).
"""
import math
from dataclasses import dataclass, field

MAX_RANGE_MM = 5000        # the LDS is a ~5 m sensor; 17 m readings are reflections
NO_RETURN = "8035"         # dist 0: nothing came back. Never a 0 mm hit.
# For the first ~4.5 s after spin-up the turret answers with rows carrying
# these codes. It also replays its LAST scan from before it was switched off,
# so an early scan can look perfect and be stale.
WARMUP = {"8050", "8080"}


@dataclass
class Scan:
    rows: dict = field(default_factory=dict)   # angle -> (dist_mm, intensity, err_hex)
    rotation_hz: float = None

    @property
    def valid(self):
        """angle -> distance for returns worth using. Silence is NOT free space."""
        return {a: d for a, (d, _i, e) in self.rows.items()
                if 0 < d <= MAX_RANGE_MM and e != NO_RETURN}

    @property
    def warming(self):
        return sum(1 for (_d, _i, e) in self.rows.values() if e in WARMUP)

    def usable(self, min_points=60):
        return self.rotation_hz is not None and len(self.valid) >= min_points

    def to_csv(self):
        lines = ["angle,dist_mm,intensity,err"]
        for a in sorted(self.rows):
            d, i, e = self.rows[a]
            lines.append("%d,%d,%d,%s" % (a, d, i, e))
        return "\n".join(lines) + "\n"


def parse_scan(reply):
    s = Scan()
    for line in reply.splitlines():
        p = [x.strip() for x in line.split(",")]
        if p[0] == "ROTATION_SPEED" and len(p) > 1:
            try:
                s.rotation_hz = float(p[1])
            except ValueError:
                pass
        elif len(p) == 4 and p[0].isdigit():
            try:
                s.rows[int(p[0])] = (int(p[1]), int(p[2]), p[3].upper())
            except ValueError:
                continue
    return s


def xy(angle_deg, dist_mm):
    """robot frame, origin at the LIDAR: x forward, y to the robot's left."""
    r = math.radians(angle_deg)
    return dist_mm * math.cos(r), dist_mm * math.sin(r)


SECTORS = [("front", 330, 30), ("front-left", 30, 75), ("left", 75, 105),
           ("rear-left", 105, 150), ("rear", 150, 210), ("rear-right", 210, 255),
           ("right", 255, 285), ("front-right", 285, 330)]


def sectors(valid):
    """[(name, nearest_mm or None, at_angle or None, returns)] for 8 sectors."""
    out = []
    for name, lo, hi in SECTORS:
        angs = [a for a in valid if (lo <= a < hi if lo < hi else a >= lo or a < hi)]
        if angs:
            a = min(angs, key=lambda k: valid[k])
            out.append((name, valid[a], a, len(angs)))
        else:
            out.append((name, None, None, 0))
    return out
