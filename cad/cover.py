"""Joint covers (ADR-038): one plain shell per joint on the back of the shoulder and elbow plates. Each hides the top hat, the
window over the motor's plugs and the motor sled's bolts, and comes off with 3 screws. The back is open, so it goes on
over wires that are already plugged in.

Frame: z = 0 is the plate's back face, +z points outward (toward the viewer), x runs from the joint to the motor.
Prints face down, no supports."""
from __future__ import annotations

import math

from build123d import Align, Cone, Cylinder, FontStyle, Part, Pos, Rot, Text, chamfer, extrude
from shapely.geometry import Point, box

from . import organic as og
from .params import P

BOT = (Align.CENTER, Align.CENTER, Align.MIN)
CV, F, R = P.cover, P.fasteners, P.hub.retainer
SCREWS = [(CV.screw_circle_r, a) for a in (60, 180, 300)]


def _xy(r, a):
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


def _cyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=BOT)


def outline(which: str):
    """A pebble: the joint's circle and the motor bay under one taut skin."""
    x0, x1, y0, y1 = CV.bay
    r = CV.bay_r
    p = Point(0, 0).buffer(CV.joint_r, quad_segs=64).union(box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, quad_segs=64))
    if which == "elbow":                                         # runs on over the cable slot in the upper arm
        x, y, rr = CV.elbow_tail
        p = p.union(Point(x, y).buffer(rr, quad_segs=64))
    return p.convex_hull


def cover(which: str) -> Part:
    h, w, t = CV.height, CV.wall, CV.roof
    o = outline(which)
    c = og.prism(o, h)
    c = chamfer(c.faces().sort_by().last.edges(), CV.edge)
    inner = o.buffer(-w, quad_segs=64)
    k = CV.edge - w * 0.6                                        # follow the outside chamfer so the wall stays even
    hollow = og.prism(inner, h - t - k + 1, -1)
    hollow += chamfer(og.prism(inner, h - t + 1, -1).faces().sort_by().last.edges(), k)
    c -= hollow
    for r, a in SCREWS:                                          # screw towers down to the plate, clear of the turning hat
        x, y = _xy(r, a)
        c += _cyl(CV.post_r, 0, h - 0.2, x, y)
    c -= _cyl(R.flange_r + 0.6, -1, R.gap + R.flange_t + 0.5)
    for r, a in SCREWS:                                          # M3 x 10 countersunk, head 5.4 off the plate, in a neat well
        x, y = _xy(r, a)
        c -= _cyl(F.m3_clearance / 2, -1, h, x, y)
        c -= Pos(x, y, 3.8) * Cone(1.6, 3.2, 1.6, align=BOT)
        c -= _cyl(3.2, 5.4, h + 1, x, y)
    if which == "shoulder":                                      # wires come up from the turntable
        nw, nh, k2 = CV.notch
        x1, yc = CV.bay[1], CV.notch_y
        prof = [(yc - nw / 2, -1), (yc + nw / 2, -1), (yc + nw / 2, nh - k2), (yc + nw / 2 - k2, nh), (yc - nw / 2 + k2, nh), (yc - nw / 2, nh - k2)]
        from build123d import Plane, Polyline, make_face
        c -= Pos(x1 - 8, 0, 0) * extrude(Plane.YZ * make_face(Polyline(*prof, close=True)), amount=20)
    # one fine line round the face, and the name
    g = CV.groove
    c -= og.prism(o.buffer(-g[0], quad_segs=64), 2, h - g[2]) - og.prism(o.buffer(-g[0] - g[1], quad_segs=64), 4, h - g[2] - 1)
    c -= Pos(*CV.name_xy, h - g[2]) * Rot(0, 0, 90) * extrude(Text("AETHER", font_size=CV.name_size, font_style=FontStyle.BOLD), amount=2)
    return c


def all_parts() -> dict[str, Part]:
    return {"cover_shoulder": cover("shoulder"), "cover_elbow": cover("elbow")}
