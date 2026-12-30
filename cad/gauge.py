"""Joint gauge (ADR-037): the cover over the top hat on the back of the shoulder and elbow plates.

The top hat turns with the joint and the plate does not, so the hat drives a real gear train: a sun gear clicks into the
hat's diamond windows, turns six planets on the cover's keeper, and carries a pointer that shows the joint angle.
No power, no wiring. The joint's cable leaves the hollow bore through a channel under a 'steam pipe'.

Frame: z = 0 is the plate's back face, +z points outward (toward the viewer), x is the plate's x (toward the servo)."""
from __future__ import annotations

import math

from bd_warehouse.gear import SpurGear
from build123d import (
    Align,
    Axis,
    Box,
    Circle,
    Cone,
    Cylinder,
    FontStyle,
    Part,
    Plane,
    Polyline,
    Pos,
    Rectangle,
    Rot,
    Text,
    extrude,
    make_face,
    revolve,
)

from .params import P

BOT = (Align.CENTER, Align.CENTER, Align.MIN)
GA, F, R = P.gauge, P.fasteners, P.hub.retainer
ZF = R.gap + R.flange_t                                   # outer face of the hat's flange
SCREWS = [(P.medallion.screw_circle_r, a) for a in (60, 180, 300)]


def pol(r, a):
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


def cyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=BOT)


def ring(r0, r1, z0, z1):
    return Pos(0, 0, z0) * extrude(Circle(r1) - Circle(r0), amount=z1 - z0)


def gear(teeth, z0, z1):
    return Pos(0, 0, (z0 + z1) / 2) * SpurGear(module=GA.module, tooth_count=teeth, pressure_angle=20, thickness=z1 - z0)


def _channel(z0, z1, w=None, r1=40.0):
    return Pos(0, -(w or GA.channel) / 2, z0) * Box(r1, w or GA.channel, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))


def keeper() -> Part:
    """Back frame: 3 screw posts, rim wall, web with the six planet pins. Solid under the web (sparse infill), so it prints back face down with no support."""
    r0, r1 = GA.rim
    z0, z1 = GA.web
    k = ring(r0, r1, 0, GA.lens[0]) + ring(17.3, r0 + 0.5, 0, z1)
    for a in GA.lugs:
        k += cyl(2.8, 0, GA.lens[0], *pol(GA.lug_r, a))
    for r, a in SCREWS:
        k += cyl(3.9, 0, 5.4, *pol(r, a))
    k -= cyl(R.flange_r + 0.6, -1, z0 - 0.1) + Pos(0, 0, z0 - 0.2) * Cone(R.flange_r + 0.6, 17.0, 1.0, align=BOT)      # over the hat's flange
    g = revolve(Plane.XZ * make_face(Polyline((20.0, -1), (27.7, -1), (27.7, 0.1), (24.5, 3.3), (23.2, 3.3), (20.0, 0.1), close=True)), Axis.Z)
    for q, a in SCREWS:
        g -= cyl(5.4, -2, 5, *pol(q, a))
    k -= g                                                 # lightening groove from behind, 45 deg roof
    for a in GA.planet_angles:
        k += cyl(GA.pin_d / 2, z1 - 0.5, GA.gear[1], *pol(GA.orbit, a)) + cyl(GA.pin_d / 2 + 0.9, z1 - 0.5, GA.gear[0] - 0.05, *pol(GA.orbit, a))
    for r, a in SCREWS:
        x, y = pol(r, a)
        k -= cyl(F.m3_clearance / 2, -1, 9, x, y)
        k -= Pos(x, y, 3.8) * Cone(1.6, 3.2, 1.6, align=BOT)          # M3 x 10 countersunk
        k -= cyl(3.2, 5.4, 9, x, y)
    for a in GA.lugs:
        k -= cyl(F.m2_tap / 2, GA.lens[0] - 7.5, GA.lens[0] + 1, *pol(GA.lug_r, a))
    return k


def _window_v():
    """z (this frame) of the corner of the hat's diamond windows nearest the flange; the sides open at 45 deg from it."""
    from .arm import RET_REACH
    rim_h = P.hub.axle_length - P.bearings.b6806.width + R.clamp_gap
    fl_bot = RET_REACH + R.gap - rim_h - R.floor                     # as cad/rig.axle_retainer
    zc, d = (fl_bot - 1.5) / 2 + 0.5, min(R.window, fl_bot - 4.0)
    return R.gap - (zc - d / 2)


def _tang() -> Part:
    """One snap tang on the +x side (ADR-037 rev. 2). A flat blade, not a curved one: a curved strip is far stiffer and puts
    all the strain at its base. It starts deep, at the gear's underside, is thickest there and thins toward the barb, and
    runs into the gear through a large radius on the stretched (outer) side."""
    p, g0 = GA.plug, GA.gear[0]
    v0 = _window_v()
    h, tip = p.half, v0 - p.half - p.lead - 0.6
    zb = v0 - p.v_top                                        # underside of the barb: the blade flexes from here to the root
    xo0, xo1, t0, t1, r = p.root_x, p.blade_x, p.root_t, p.tip_t, p.root_r
    n, hh = 14, p.root_h

    def edge(x_of, rr, out):
        """Side line of the blade with an elliptical flare (rr wide, hh tall) added at the root: smooth, no kink."""
        q = []
        for i in range(n + 1):
            u = math.sin(math.pi / 2 * i / n)                    # points bunch up where the flare turns fastest
            z = g0 - hh * (1 - math.cos(math.pi / 2 * i / n))
            q.append((x_of(z) + out * rr * (1 - u), z))
        return q
    slope = (xo1 - xo0) / (g0 - zb)
    outer = edge(lambda z: xo0 + slope * (g0 - z), r, 1)
    tt = (t0 - t1) / (g0 - zb)
    inner = edge(lambda z: xo0 + slope * (g0 - z) - t0 + tt * (g0 - z), p.root_ri, -1)
    pts = [(outer[0][0], g0 + 0.3), *outer, (xo1, zb), (xo1, tip), (xo1 - t1, tip), (xo1 - t1, zb), *reversed(inner), (inner[0][0], g0 + 0.3)]
    blade = extrude(Plane.XZ * make_face(Polyline(*pts, close=True)), amount=h, both=True)
    v = make_face(Polyline((-h, tip), (h, tip), (h, v0 - h - 0.1), (1.4, v0 - 1.5), (-1.4, v0 - 1.5), (-h, v0 - h - 0.1), close=True))
    rb = p.barb_r
    barb = (Pos(xo1 - 0.5, 0, 0) * extrude(Plane.YZ * v, amount=6)) & (
        cyl(rb, tip + p.lead, zb) + Pos(0, 0, zb) * Cone(rb, rb - p.v_top, p.v_top, align=BOT) +            # 45 deg ramp: prints without support
        Pos(0, 0, tip) * Cone(rb - p.lead * 0.5, rb, p.lead, align=BOT))          # gentle lead-in
    # keep the root's outer corners out of the planets' space (their tips reach r 13.25, their undersides g0)
    return blade + barb - ring(13.0, 18.0, g0 - 0.3, g0 + 2)


def _sun_body(teeth: bool = True) -> Part:
    g0, g1 = GA.gear
    p, z0 = GA.plug, ZF + 0.1
    s = (gear(GA.sun, g0, g1) if teeth else cyl(12.75, g0, g1)) + cyl(12.0, z0, g0 + 0.5)
    s += cyl(15.6, z0, z0 + 0.4) + Pos(0, 0, z0 + 0.4) * Cone(15.6, 13.4, g0 - z0 - 0.4, align=BOT)       # seat on the hat's flange
    for a in (30, 150, 270):                                # open the seat round each tang, up to the gear's underside
        s -= Rot(0, 0, a) * Pos(p.root_x - p.root_t - p.root_ri - 0.1, 0, z0 - 1) * Box(9, 2 * p.half + 1.2, g0 - z0 + 1, align=(Align.MIN, Align.CENTER, Align.MIN))
    s -= cyl(7.0, z0 - 1, 40)
    return s - cyl(p.spigot_r + 0.05, g1 - 3.2, g1 + 1)


def sun() -> Part:
    """Sun gear. Three spring tangs go up the hat's tube and click into its diamond windows; the V sides of barb and
    window centre each other, so there is no play. Prints front face down, tangs up."""
    s = _sun_body()
    for a in (30, 150, 270):                                # the hat's windows, seen from outside
        s += Rot(0, 0, a) * _tang()
    return s


def planet() -> Part:
    g0, g1 = GA.gear
    p = gear(GA.planet, 0, g1 - g0) - cyl(GA.pin_d / 2 + 0.2, -1, 9)
    return p - Pos(3.35, 0, g1 - g0 - 0.6) * Cylinder(0.7, 1, align=BOT)      # a dot, so the spin is easy to see


def pointer() -> Part:
    """Pointer disc: friction fit in the sun's bore (turn it by hand to set zero), covers the planets' inner teeth."""
    z0, z1 = GA.disc
    q = GA.plug.spigot_r
    d = cyl(15.6, z0, z1) + cyl(q, GA.gear[1] - 3.0, z0 + 0.1)
    for i in range(6):                                     # crush ribs: snug, still turns by hand
        d += cyl(0.45, GA.gear[1] - 2.6, z0 + 0.1, *pol(q - 0.28, 60 * i))
    d -= cyl(7.0, 0, z1 + 1)
    web = Circle(13.9) - Circle(9.9)
    for i in range(6):
        web -= Rot(0, 0, 60 * i) * Pos(12, 0) * Rectangle(8, 2.2)
    d -= Pos(0, 0, z0 - 0.5) * extrude(web, amount=z1 - z0 + 1)
    a = make_face(Polyline((-14, 2.6), (-20, 1.5), (-25.6, 0), (-20, -1.5), (-14, -2.6), close=True))
    d += Pos(0, 0, z0) * extrude(a, amount=z1 - z0)
    return d


def bezel() -> Part:
    """Brass dial: engraved degree scale, four lugs, a seat for the window. Prints face down."""
    r1 = GA.bezel_r
    z0, z1 = GA.lens[0], GA.top
    b = ring(GA.view_r, r1, z0, z1)
    for a in GA.lugs[1:-1]:
        b += cyl(3.8, z0, z1, *pol(GA.lug_r, a))
    b -= cyl(GA.lens_r + 0.2, z0 - 1, GA.lens[1] + 0.1)
    y = GA.lug_r * math.sin(math.radians(GA.lugs[0])) + 3.8                 # the pipe's foot fills this gap in the dial
    b -= _channel(z0 - 1, z1 + 1, 2 * y)
    for a in GA.lugs[1:-1]:
        b -= cyl(1.2, z0 - 1, z1 + 1, *pol(GA.lug_r, a))
    for d in range(-130, 131, 10):
        big = d % 90 == 0 or abs(d) == 45
        if any(abs((180 + d - a + 180) % 360 - 180) < 7 for a in GA.lugs[1:-1]):
            continue
        ln = 2.6 if big else 1.6
        b -= Rot(0, 0, 180 + d) * Pos(GA.view_r + ln / 2 - 0.1, 0, z1 - 0.5) * Box(ln, 0.9 if big else 0.6, 1, align=BOT)
    for d in (-90, -45, 0, 45, 90):
        b -= Rot(0, 0, 180 + d) * Pos(GA.view_r + 4.8, 0, z1 - 0.5) * Rot(0, 0, -90 - d) * extrude(Text(str(abs(d)), font_size=3.8, font_style=FontStyle.BOLD), amount=1)
    return b


def lens() -> Part:
    """Clear window, also the floor of the wire channel: it keeps the wires (and fingers) out of the gears."""
    return cyl(GA.lens_r, *GA.lens) - cyl(9.4, 0, 20)


def pipe() -> Part:
    """Steam pipe: a tunnel for the joint's cable, from a domed cap over the bore out past the rim. Its foot fills the
    gap in the dial and takes two of the six screws. Prints open side down, no support."""
    z0 = GA.lens[1] + 0.05
    w, n, L = GA.channel / 2, 1.4, GA.bezel_r + 3.0

    def prof(h, k):
        return Plane.YZ * make_face(Polyline((-h, 0), (-h, k), (-h * 0.55, k + h * 0.45), (h * 0.55, k + h * 0.45), (h, k), (h, 0), close=True))

    def up(z, shape):
        return Pos(0, 0, z0 + z) * shape
    o = up(0, extrude(prof(w + n, 2.6), amount=L)) + up(0, Cylinder(10.6, 3.0, align=BOT)) + up(3.0, Cone(10.6, 4.4, 6.2, align=BOT))
    o += up(9.1, Cylinder(3.0, 1.0, align=BOT)) + up(10.0, Cone(3.0, 1.8, 1.2, align=BOT))
    for x, d in ((14.5, 2.2), (L - 2.4, 2.4)):                       # collars
        o += Pos(x, 0, z0) * extrude(prof(w + n + 0.9, 3.0), amount=d)
    for sy in (-1, 1):
        x, y = pol(GA.lug_r, sy * GA.lugs[0])
        o += cyl(3.5, z0, z0 + 2.6, x, y) + Pos(x, sy * (abs(y) / 2 + 3), z0) * Box(6.4, abs(y) - 6, 2.6, align=BOT)
    y = GA.lug_r * math.sin(math.radians(GA.lugs[0])) + 3.6
    o += ring(GA.view_r, GA.bezel_r, z0, GA.top) & Pos(GA.bezel_r, 0, 0) * Box(24, 2 * y, 60)      # closes the dial
    i = up(-0.1, extrude(prof(w, 2.6), amount=L + 1)) + up(-0.1, Cylinder(9.2, 2.8, align=BOT)) + up(2.6, Cone(9.2, 3.0, 6.2, align=BOT))
    o -= i
    for sy in (-1, 1):
        o -= cyl(1.2, 0, 30, *pol(GA.lug_r, sy * GA.lugs[0]))
    return o


def assembly(angle: float = 0.0) -> dict[str, Part]:
    """All parts in place; angle = joint angle in degrees, positive as seen turning from outside."""
    out = {"keeper": keeper(), "sun": Rot(0, 0, angle) * sun(), "pointer": Rot(0, 0, angle) * pointer(), "bezel": bezel(), "lens": lens(), "pipe": pipe()}
    pl, n = planet(), GA.sun / GA.planet
    for i, a in enumerate(GA.planet_angles):
        x, y = pol(GA.orbit, a)
        out[f"planet{i}"] = Pos(x, y, GA.gear[0]) * Rot(0, 0, a * (1 + n) + 180 + 180 / GA.planet - n * angle) * pl
    return out


def all_parts() -> dict[str, Part]:
    return {"keeper": keeper(), "sun": sun(), "planet": planet(), "pointer": pointer(), "bezel": bezel(), "lens": lens(), "pipe": pipe()}
