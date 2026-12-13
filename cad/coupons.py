"""Day-1 tolerance coupons. Print these first, measure, then update aether.yaml tolerances.

Each feature has notches on the front edge: 1 notch = first size, 2 notches = second size, and so on.
"""
from __future__ import annotations

from build123d import Align, Box, Cylinder, Part, Pos

from .params import P

BOT = (Align.CENTER, Align.CENTER, Align.MIN)


def _plate(length, width, thick) -> Part:
    return Box(length, width, thick, align=BOT)


def _notches(x: float, front_y: float, count: int, thick: float) -> Part:
    cut = None
    for i in range(count):
        n = Pos(x + (i - (count - 1) / 2) * 3.0, front_y, thick) * Box(1.6, 3.0, 1.2, align=(Align.CENTER, Align.CENTER, Align.MAX))
        cut = n if cut is None else cut + n
    return cut


def _row(sizes, pitch, make_feature, width, thick, extra=0.0) -> Part:
    length = pitch * len(sizes) + extra
    plate = _plate(length, width, thick)
    x0 = -pitch * (len(sizes) - 1) / 2
    for i, s in enumerate(sizes):
        x = x0 + i * pitch
        plate = make_feature(plate, x, s)
        plate -= _notches(x, -width / 2 + 1.5, i + 1, thick)
    return plate


def bearing_coupon(b, steps=(0.0, 0.1, 0.2, 0.3)) -> Part:
    """Blind pockets at bearing OD + step, with a smaller through hole to push the bearing out."""
    thick = b.width + 1.5
    pitch = b.od + 8

    def feat(plate, x, step):
        plate -= Pos(x, 2, thick - b.width) * Cylinder((b.od + step) / 2, b.width, align=BOT)
        plate -= Pos(x, 2, 0) * Cylinder((b.od - 4) / 2, thick, align=BOT)
        return plate

    return _row(steps, pitch, feat, b.od + 12, thick)


def axle_coupon(b, sizes) -> Part:
    """Printed pegs at several diameters to find the right press fit into a bearing's inner ring."""
    pitch = b.id + 8
    thick = 3.0

    def feat(plate, x, d):
        return plate + Pos(x, 2, thick) * Cylinder(d / 2, b.width + 1, align=BOT)

    return _row(sizes, pitch, feat, b.id + 12, thick)


def insert_coupon() -> Part:
    """Heat-set insert holes (blind) on the back row, M3 clearance and M2 tap holes on the front row."""
    insert = [3.8, 4.0, 4.2, 4.4, 4.6]
    thick = 7.0
    pitch = 12.0
    plate = _plate(pitch * len(insert), 34, thick)
    x0 = -pitch * (len(insert) - 1) / 2
    for i, d in enumerate(insert):
        x = x0 + i * pitch
        plate -= Pos(x, 8, thick - P.fasteners.m3_insert_depth) * Cylinder(d / 2, P.fasteners.m3_insert_depth, align=BOT)
        plate -= _notches(x, -17 + 1.5, i + 1, thick)
    small = [3.2, 3.4, 3.6, 1.6, 1.7, 1.8]
    sp = pitch * len(insert) / len(small)
    s0 = -sp * (len(small) - 1) / 2
    for i, d in enumerate(small):
        plate -= Pos(s0 + i * sp, -5, 0) * Cylinder(d / 2, thick, align=BOT)
    return plate


def gear_bore_coupon(sizes=(31.6, 31.7, 31.8, 31.9)) -> Part:
    """Bosses to find a snug slip fit inside the 32 mm gear bore."""
    pitch = 38.0
    thick = 3.0

    def feat(plate, x, d):
        boss = Cylinder(d / 2, P.gears.thickness_estimate, align=BOT) - Cylinder(10, P.gears.thickness_estimate, align=BOT)
        return plate + Pos(x, 2, thick) * boss

    return _row(sizes, pitch, feat, 44, thick)


def servo_gauge(clearance: float) -> Part:
    """Open cradle that the servo should drop into snugly. Print 0.2, 0.3 and 0.4 mm versions."""
    w, l, _ = P.servo.body
    wall, floor, height = 3.0, 2.0, 15.0
    outer = Box(w + clearance + 2 * wall, l + clearance + 2 * wall, floor + height, align=BOT)
    pocket = Pos(0, 0, floor) * Box(w + clearance, l + clearance, height, align=BOT)
    window = Box(w - 6, l - 10, floor, align=BOT)  # lets you push the servo back out
    n = round((clearance - 0.1) / 0.1)
    marks = _notches(0, -(l + clearance + 2 * wall) / 2 + 1.5, n, floor + height)
    return outer - pocket - window - marks


def all_parts() -> dict[str, Part]:
    b = P.bearings
    return {
        "coupon_bearing_608": bearing_coupon(b.b608),
        "coupon_bearing_6806": bearing_coupon(b.b6806),
        "coupon_axle_608": axle_coupon(b.b608, [b.b608.id + d for d in (-0.15, -0.10, -0.05, 0.0)]),
        "coupon_axle_6806": axle_coupon(b.b6806, [b.b6806.id + d for d in (-0.15, -0.10, -0.05, 0.0)]),
        "coupon_inserts_screws": insert_coupon(),
        "coupon_gear_bore": gear_bore_coupon(),
        "gauge_servo_0p2": servo_gauge(0.2),
        "gauge_servo_0p3": servo_gauge(0.3),
        "gauge_servo_0p4": servo_gauge(0.4),
    }
