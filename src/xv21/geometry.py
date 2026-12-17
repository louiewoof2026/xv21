"""Clearance checks against a LIDAR scan, for the XV's D-shaped body.

The XV is square at the front and round at the back. Turning in place, the
square front corners swing out past the round back, so a turn can clip
something the robot's footprint was clear of. Check the whole sweep.

Body numbers are from one XV-21 and approximate; the axle position in
particular was inferred, not measured. Measure your own.
"""
import math
from dataclasses import dataclass

from .lidar import xy


@dataclass
class Body:
    front_edge: float = 200   # mm, LIDAR centre to front bumper (the LIDAR sits at the rear)
    rear_edge: float = 120    # mm, LIDAR centre to rear edge
    half_width: float = 165   # mm
    axle_x: float = 45        # mm, wheel axle (turn centre) ahead of the LIDAR centre. INFERRED.
    rear_radius: float = 170  # mm, axle to the round back

    @property
    def axle_to_front(self):
        return self.front_edge - self.axle_x

    def contains(self, x, y, grow=0.0):
        """(x, y) axle-centred, x forward: inside the footprint grown by `grow`?"""
        if x >= 0:
            return x <= self.axle_to_front + grow and abs(y) <= self.half_width + grow
        return math.hypot(x, y) <= self.rear_radius + grow


XV = Body()

# Wheel DIFFERENTIAL (left minus right, mm) per degree of in-place turn.
# Surface-dependent: wheels scrub on pile. Measured with the LIDAR, not odometry.
MM_PER_DEG_HARD = 4.26     # laminate
MM_PER_DEG_CARPET = 5.56   # thick carpet (a different unit)


def turn_wheel_mm(deg, mm_per_deg=MM_PER_DEG_HARD):
    """(left_mm, right_mm) for an in-place turn; + deg = clockwise from above."""
    mm = int(round(abs(deg) * mm_per_deg / 2))
    return (mm, -mm) if deg > 0 else (-mm, mm)


def path_block(valid, mm, body=XV, margin=120, side_margin=40):
    """Nearest (angle, dist) inside the corridor a straight move of `mm`
    (+ forward / - back) sweeps, or None. Uses only what the scan saw."""
    worst = None
    for a, d in valid.items():
        x, y = xy(a, d)
        if abs(y) > body.half_width + side_margin:
            continue
        if mm > 0:
            inside = body.front_edge <= x <= body.front_edge + mm + margin
        else:
            inside = -body.rear_edge + mm - margin <= x <= -body.rear_edge
        if inside and (worst is None or d < worst[1]):
            worst = (a, d)
    return worst


def turn_conflicts(valid, deg, body=XV, margin=40, step=3):
    """Points the body would hit turning `deg` (+ = clockwise) in place.

    Rotates the footprint in `step`-degree increments. Points already inside
    the body are ignored (the robot itself, or a sensor artefact the
    straight-path check owns). A point already inside the margin may stay
    where it is, but the turn must not bring it closer.
    """
    hits = []
    steps = max(1, int(abs(deg) // step))
    for a, d in valid.items():
        x, y = xy(a, d)
        x -= body.axle_x
        if body.contains(x, y, 0):
            continue
        m = margin
        while m > 0 and body.contains(x, y, m):
            m -= 5
        for i in range(1, steps + 1):
            k = math.radians(deg * i / steps)   # robot turns clockwise by k -> point turns CCW in the robot frame
            xr = x * math.cos(k) - y * math.sin(k)
            yr = x * math.sin(k) + y * math.cos(k)
            if body.contains(xr, yr, m):
                hits.append((a, d))
                break
    return hits


def free_along(valid, heading_deg, body=XV, side_margin=60, min_returns=4, window=12):
    """Free travel (mm from the front bumper) along a heading (+ = left),
    or None if that direction is blind (too few returns near it).
    Blind is unknown, never clear."""
    h0 = heading_deg % 360
    near = sum(1 for a in valid if min(abs(a - h0), 360 - abs(a - h0)) <= window)
    if near < min_returns:
        return None
    h = math.radians(heading_deg)
    best = float(5000)
    for a, d in valid.items():
        x, y = xy(a, d)
        xr = x * math.cos(h) + y * math.sin(h)
        yr = -x * math.sin(h) + y * math.cos(h)
        if xr > 0 and abs(yr) <= body.half_width + side_margin:
            best = min(best, xr)
    return best - body.front_edge
