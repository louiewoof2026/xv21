import math

from xv21 import XV, free_along, parse_scan, path_block, sectors, turn_conflicts, turn_wheel_mm

from fake import scan_reply


def polar(x, y):
    """robot-frame point (LIDAR origin, x fwd, y left) -> (angle, dist)"""
    return int(round(math.degrees(math.atan2(y, x)))) % 360, int(round(math.hypot(x, y)))


def test_parse_scan_filters_no_return_and_long_range():
    s = parse_scan(scan_reply(dist=lambda a: 0 if a < 100 else (16991 if a == 200 else 1200),
                              err=lambda a: "8035" if a < 100 else "0"))
    assert s.rotation_hz == 5.0
    assert len(s.rows) == 360
    assert 50 not in s.valid and 200 not in s.valid
    assert len(s.valid) == 259
    assert s.usable()


def test_sectors_report_nearest():
    s = parse_scan(scan_reply(dist=lambda a: 400 if a == 0 else 2000))
    front = dict((n, (d, a)) for n, d, a, _ in sectors(s.valid))["front"]
    assert front == (400, 0)


def test_path_block_sees_object_in_corridor_only():
    ahead = dict([polar(XV.front_edge + 250, 0)])
    beside = dict([polar(XV.front_edge + 250, XV.half_width + 200)])
    assert path_block(ahead, 300) is not None
    assert path_block(ahead, 50) is None            # beyond move + margin
    assert path_block(beside, 300) is None


def test_turn_catches_front_corner_swing():
    # a post just outside the left side, near the front corner: the corner
    # does not touch it standing still, but sweeps through it turning left
    ax = XV.axle_x
    p = dict([polar(ax + 60, XV.half_width + 55)])
    assert turn_conflicts(p, -45)          # left (counter-clockwise) turn
    far = dict([polar(1500, 0)])
    assert not turn_conflicts(far, 90)


def test_turn_ignores_points_on_the_robot():
    on_body = dict([polar(XV.axle_x + 50, 0)])
    assert not turn_conflicts(on_body, 90)


def test_free_along_blind_is_none():
    s = parse_scan(scan_reply(dist=lambda a: 0 if a > 300 or a < 60 else 1000,
                              err=lambda a: "8035" if a > 300 or a < 60 else "0"))
    assert free_along(s.valid, 0) is None
    wall = parse_scan(scan_reply(dist=lambda a: 1000 if (a < 30 or a > 330) else 3000))
    f = free_along(wall.valid, 0)
    assert 700 <= f <= 800


def test_turn_wheel_mm_sign():
    assert turn_wheel_mm(90, 4.0) == (180, -180)       # clockwise: left wheel forward
    assert turn_wheel_mm(-90, 4.0) == (-180, 180)
