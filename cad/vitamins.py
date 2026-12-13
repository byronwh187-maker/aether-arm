"""Bought parts ("vitamins") as simple envelopes for fit checks and renders. Not printed."""
from __future__ import annotations

from build123d import Align, Box, Cylinder, Part, Pos

from .params import P


def sts3215() -> Part:
    """Servo body with spline at +Z, spline offset along +Y by spline_offset_y."""
    w, l, h = P.servo.body
    body = Box(w, l, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    spline = Pos(0, P.servo.spline_offset_y, h) * Cylinder(
        P.servo.spline_od / 2, 4, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    return body + spline


def bearing(b) -> Part:
    ring = Cylinder(b.od / 2, b.width, align=(Align.CENTER, Align.CENTER, Align.MIN))
    hole = Cylinder(b.id / 2, b.width, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return ring - hole


def gear_blank(teeth: int, bore: float = 0.0) -> Part:
    """Gear envelope at outside diameter (module * (teeth + 2))."""
    od = P.gears.module * (teeth + 2)
    t = P.gears.thickness_estimate
    g = Cylinder(od / 2, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    if bore:
        g -= Cylinder(bore / 2, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return g


def pinion40() -> Part:
    return gear_blank(P.gears.pinion.teeth)


def wheel80() -> Part:
    return gear_blank(P.gears.wheel.teeth, P.gears.wheel.bore)
