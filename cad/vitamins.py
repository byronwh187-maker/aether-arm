"""Bought parts ("vitamins") as simple envelopes for fit checks and renders. Not printed."""
from __future__ import annotations

from build123d import Align, Box, Cylinder, Part, Pos

from .params import P


def servo_shift() -> float:
    """The joint plates were laid out with the spline spline_offset_y from the servo centre; the datasheet says
    shape.spline_y. Pockets and the vitamin shift the body by this much so the spline still lands on the pinion axis."""
    return P.servo.shape.spline_y - P.servo.spline_offset_y


def sts3215() -> Part:
    """STS3215 from the datasheet drawing: stepped case, far-end block and output idler boss underneath, label strip,
    spline boss and spline on top. z = 0 is the flat bottom rim; the spline sits at y = +spline_offset_y."""
    S = P.servo.shape
    B = (Align.CENTER, Align.CENTER, Align.MIN)
    hw, hl = S.width / 2, S.length / 2
    far = Pos(0, (-hl + S.out_step_y) / 2, 0) * Box(S.width, S.out_step_y + hl, S.far_height, align=B)
    out = Pos(0, (S.out_step_y + hl) / 2, S.out_bottom) * Box(S.width, hl - S.out_step_y, S.out_top - S.out_bottom, align=B)
    body = far + out
    body += Pos(0, (-hl + 0.7 + 3.6) / 2, S.far_height) * Box(S.top_strip[0], 3.6 + hl - 0.7, S.top_strip[1], align=B)
    bw, bl, bd, by = S.block
    body += Pos(0, by, -bd) * Box(bw, bl, bd, align=B)
    body += Pos(0, S.spline_y, -S.idler_boss[1]) * Cylinder(S.idler_boss[0] / 2, S.idler_boss[1] + S.out_bottom, align=B)
    body += Pos(0, S.spline_y, S.out_top - 0.1) * Cylinder(S.spline_boss[0] / 2, S.spline_boss[1] - S.out_top + 0.1, align=B)
    body += Pos(0, S.spline_y, S.spline_boss[1]) * Cylinder(P.servo.spline_od / 2, S.spline_top - S.spline_boss[1], align=B)
    return Pos(0, -servo_shift(), 0) * body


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
