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
    """goBILDA 2303 steel pinion, teeth DOWN: tooth face (with the 11 x 3 mm recess underneath) then the hub on top.
    z = 0 is the bottom tooth face."""
    pn, m = P.gears.pinion, P.gears.module
    od = m * (pn.teeth + 2)
    g = Cylinder(od / 2, pn.face, align=(Align.CENTER, Align.CENTER, Align.MIN))
    g += Pos(0, 0, pn.face) * Cylinder(pn.hub_od / 2, pn.hub_length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    g -= Cylinder(pn.recess[0] / 2, pn.recess[1], align=(Align.CENTER, Align.CENTER, Align.MIN))
    g -= Cylinder(P.gears.servo_shaft.shaft_d / 2, pn.face + pn.hub_length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return g


def pinion_height() -> float:
    """Bottom tooth face to hub top."""
    return P.gears.pinion.face + P.gears.pinion.hub_length


def rexshaft(length: float) -> Part:
    """goBILDA 8mm REX servo shaft, cut to `length` (head bottom to cut end). z = 0 is the head bottom (on the spline)."""
    s = P.gears.servo_shaft
    part = Cylinder(s.head_od / 2, s.head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    part += Pos(0, 0, s.head_h) * Cylinder(s.shaft_d / 2, length - s.head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return part


def wheel80() -> Part:
    """goBILDA 2302 aluminum 80T: thin web flush with the bottom face, thicker toothed rim. z = 0 is the flush face."""
    w, m = P.gears.wheel, P.gears.module
    od = m * (w.teeth + 2)
    rim_id = od - 2 * w.rim_radial
    t = P.gears.thickness_estimate
    g = Cylinder(od / 2, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    g -= Pos(0, 0, w.web) * Cylinder(rim_id / 2, t - w.web, align=(Align.CENTER, Align.CENTER, Align.MIN))
    g -= Cylinder(w.bore / 2, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return g
