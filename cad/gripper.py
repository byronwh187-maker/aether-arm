"""Wrist bracket and gripper v2 (ADR-030): centred parallel jaws, two racks on one pinion.

Gripper frame: x = 0 on the wrist-roll horn face, +X forward along the roll axis, Y = jaw travel, Z = across.
The gripper servo stands on the base with its spline on the roll axis, so the pinion turns on the roll axis and the
two racks (at z = +-pitch radius) move the jaws equally apart: the grip centre never leaves the roll axis.

Load path: finger -> 2 M3 -> rack -> dovetail rail + floor key -> deck -> 4 corner columns -> base -> roll horn.
The gripper servo only carries its own drive torque. Jaw B is jaw A turned 180 deg about X: same prints, two of each.
"""
from __future__ import annotations

import math
from functools import cache

from bd_warehouse.gear import SpurGear
from build123d import (
    Align,
    Box,
    Circle,
    Cone,
    Cylinder,
    Part,
    Plane,
    Polyline,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    extrude,
    make_face,
)

from . import organic as og
from .params import P

BOT = (Align.CENTER, Align.CENTER, Align.MIN)
F, T, SS, HN, GR, WR = P.fasteners, P.tolerances, P.servo.shape, P.horn, P.gripper, P.wrist
XP = Rot(0, 90, 0)                                   # local +z -> world +X
BC = -SS.spline_y                                    # servo body centre in y, spline at y = 0
PL, PW = SS.length + T.slip_fit, SS.width + T.slip_fit


def _xcyl(r: float, x0: float, x1: float, y: float = 0.0, z: float = 0.0) -> Part:
    return Pos(x0, y, z) * XP * Cylinder(r, x1 - x0, align=BOT)


def _xbox(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN,) * 3)


def servo_horn() -> Part:
    """The metal disc horn on its servo: z = 0 at the face the link sits on, disc below, centre-screw head above."""
    h = Pos(0, 0, -HN.disc) * Cylinder(HN.od / 2, HN.disc, align=BOT) + Cylinder(HN.centre_head[0] / 2, HN.centre_head[1], align=BOT)
    for i in range(HN.bolts):
        h -= Rot(0, 0, 45 + 90 * i) * Pos(HN.bolt_circle / 2, 0, -HN.disc) * Cylinder(1.25, HN.disc, align=BOT)
    h -= Pos(0, 0, -HN.disc) * Cylinder(P.servo.spline_od / 2 + 0.05, SS.spline_top - (HN.face - HN.disc), align=BOT)
    return h - Pos(0, 0, -HN.disc) * Cylinder(SS.spline_boss[0] / 2 + 0.05, max(0.05, SS.spline_boss[1] - (HN.face - HN.disc)), align=BOT)


def horn_cuts(under_head: float, top: float, centre_through: float = 0.0) -> Part:
    """Cuts for a link on the horn (z = 0 = horn face): 4 M3 with counterbored heads `under_head` above the horn, and
    a pocket for the centre screw's head, so the link sits flat on the metal."""
    c = Cylinder(HN.centre_head[0] / 2 + 0.6, HN.centre_head[1] + 0.5, align=BOT)
    if centre_through:
        c += Cylinder(centre_through, top, align=BOT)
    for i in range(HN.bolts):
        at = Rot(0, 0, 45 + 90 * i) * Pos(HN.bolt_circle / 2, 0, 0)
        c += at * Cylinder(F.m3_clearance / 2, top, align=BOT)
        c += at * Pos(0, 0, under_head) * Cylinder(HN.head_bore / 2, top - under_head, align=BOT)
    return c


# ---------------- wrist bracket (pitch horn -> roll servo) ----------------
WB_ZC = WR.plate + WR.servo_lift + PW / 2            # roll axis above the pitch horn face
WB_RIM = WR.rim_x                                    # roll servo's bottom rim plane
ROLL_FACE = WB_RIM + HN.face                         # roll horn face, from the pitch axis


def wrist_bracket() -> Part:
    """Pitch horn at the origin, +Z away from the servo. The roll servo lies on the raised floor, spline +X.
    ADR-030: M3 horn screws clear of the back wall, floor 7.5 under the servo, side walls up to the servo's middle,
    gussets from the back wall to the hub."""
    t, w, wt = WR.plate, WR.wall, WR.back_wall
    xw = WB_RIM - wt
    x1 = WB_RIM + SS.out_top - 2
    yo0, yo1 = BC - PL / 2 - w, BC + PL / 2 + w
    foot = Pos((xw + x1) / 2, (yo0 + yo1) / 2) * Rectangle(x1 - xw, yo1 - yo0)
    fan = make_face(Polyline((-9, yo1 - 1), (xw + 1, yo1), (xw + 1, yo0), (-9, -21), close=True))
    part = og.plate(og.smooth(Circle(17) + foot + fan, concave=8, convex=4), t)
    part += Pos(xw, yo0, 0) * Box(x1 - xw, yo1 - yo0, t + WR.servo_lift, align=(Align.MIN,) * 3)
    z0 = t + WR.servo_lift
    # cradle: back wall full height (factory screws), side walls to just past the servo's middle
    part += Pos(xw, yo0, 0) * Box(wt, yo1 - yo0, z0 + PW + 1, align=(Align.MIN,) * 3)
    for y in (yo0, yo1 - w):
        part += Pos(xw, y, 0) * Box(x1 - xw, w, z0 + WR.side_h, align=(Align.MIN,) * 3)
    # gussets behind the back wall, outside the horn-screw heads
    for y in WR.gusset_y:
        g = make_face(Polyline((xw + 1, t - 1), (xw + 1, z0 + PW - 2), (xw - 3, z0 + PW - 6), (-8, t + 2), (-8, t - 1), close=True))
        part += Pos(0, y + 1.75, 0) * extrude(Plane.XZ * g, amount=3.5)
    # servo space, its far-end block and idler boss, cable window, 4 factory screws from behind
    part -= Pos(WB_RIM, BC - PL / 2, z0) * Box(80, PL, 60, align=(Align.MIN,) * 3)
    bw, bl, bd, by = SS.block
    part -= Pos(WB_RIM - bd - 0.5, BC + by, WB_ZC) * Box(bd + 0.6, bl + 1, bw + 1, align=(Align.MIN, Align.CENTER, Align.CENTER))
    part -= Pos(WB_RIM - SS.idler_boss[1] - 0.5, 0, WB_ZC) * XP * Cylinder(SS.idler_boss[0] / 2 + 0.6, 9, align=BOT)
    part -= Pos(xw - 1, BC + SS.connectors_y - 1, WB_ZC) * Box(wt + 2, 11, 2 * P.sled.rim_clear, align=(Align.MIN, Align.CENTER, Align.CENTER))
    sc = P.sled.servo_screw
    for hx, hy in SS.screw_holes:
        for s in (-1, 1):
            part -= Pos(xw - 25, BC + hy, WB_ZC + s * hx) * XP * Cylinder(sc.head / 2, 25 + wt - sc.under_head, align=BOT)
            part -= Pos(xw - 1, BC + hy, WB_ZC + s * hx) * XP * Cylinder(sc.clearance / 2, wt + 2, align=BOT)
    return part - horn_cuts(WR.under_head, 40)


# ---------------- gripper stack (x from the roll horn face) ----------------
X_RIM = GR.base_t + GR.rim_lift                      # gripper servo's bottom rim
X_HORN = X_RIM + HN.face                             # gripper servo's horn face
X_DECK = X_RIM + SS.far_height + 0.2                 # deck underside (wall tops)
X_FLOOR = X_DECK + GR.deck_t                         # rack sliding floor
RC = GR.slide_clear
X_R0, X_R1 = X_FLOOR + RC, X_FLOOR + RC + GR.rack_h
PR = GR.pinion_module * GR.pinion_teeth / 2          # pinion pitch radius = rack offset from the roll axis
X_COVER = X_R1 + RC
X_BOSS = X_COVER + GR.cover_t + 0.5                  # finger seat on the rack (runs just over the cover)
X_TIP = X_BOSS + GR.foot_t + GR.jaw_length
Z_RB = PR + 1.25 * GR.pinion_module + GR.backlash    # rack body starts (tooth root)
Z_FS = Z_RB + GR.screw_in                            # finger screw line
Z_RO, Z_RF = Z_FS + 3.6, Z_FS + 5.8                  # rack outer face, dovetail foot
Z_WALL = Z_RF + RC + GR.rail_w
COLS = [(y, s * (PW / 2 + GR.wall + 2.2)) for y in GR.column_y for s in (1, -1)]
KEY_Z, KEY_W, KEY_H = Z_RB + 3.4, 3.6, 1.6           # floor key: holds the rack true sideways


def gripper_base() -> Part:
    """Boxed servo housing in one print, flat back on the bed. 8 mm solid disc on the roll horn (4 M3 x 8 with 4.5 mm
    under the heads), webs out to four corner columns, walls round the servo: a closed box once the deck is on."""
    w = GR.wall
    yc = BC
    box = Pos(yc, 0) * RectangleRounded(PL + 2 * w, PW + 2 * w, 4)
    out = box + Circle(GR.disc_r + 2)
    for y, z in COLS:
        out += Pos(y, z) * Circle(GR.column_r)
    out = og.smooth(out, concave=5, convex=0)
    part = extrude(Plane.YZ * out, amount=X_DECK)
    # inside: servo pocket down to its rim; below that a 3 mm cable space, leaving the horn disc, rim ledge and bosses
    part -= _xbox(X_RIM, X_DECK + 1, yc - PL / 2, yc + PL / 2, -PW / 2, PW / 2)
    low = _xbox(GR.base_t, X_RIM + 0.01, yc - PL / 2 + 2.2, yc + PL / 2 - 2.2, -PW / 2 + 2.2, PW / 2 - 2.2)
    low -= _xcyl(GR.disc_r, 0, 20)
    far = SS.screw_holes[1]
    for s in (-1, 1):
        low -= _xcyl(4.6, 0, 20, yc + far[1], s * far[0])
        low -= _xbox(0, X_RIM - SS.block[2] - 0.4, yc + far[1], -6, s * 7.6 - 1.2, s * 7.6 + 1.2)          # ribs: far screws -> horn disc
    bw, bl, bd, by = SS.block                                                       # raised block under the servo's far end
    low += _xbox(X_RIM - bd - 0.4, X_RIM + 0.01, yc + by - bl / 2 - 0.5, yc + by + bl / 2 + 0.5, -bw / 2 - 0.5, bw / 2 + 0.5)
    part -= low
    part -= _xcyl(SS.idler_boss[0] / 2 + 0.8, 0, X_RIM + 1)                         # idler boss + horn centre screw
    part -= XP * horn_cuts(GR.under_head, X_RIM + 1)
    # cable window straight behind the sockets (between the ribs), and a side exit in the far wall
    y_c = yc + SS.connectors_y - 2.0
    part -= _xbox(-1, X_RIM + 0.01, y_c - 6.5, y_c + 3.4, -P.sled.rim_clear, P.sled.rim_clear)
    part -= _xbox(GR.base_t, X_RIM + 3, yc - PL / 2 - w - 5, yc - PL / 2 + 3, -4.5, 4.5)
    # far pair of factory screws, from the back (reachable past the roll servo); the rails' deck holds the other end
    sc = P.sled.servo_screw
    for s in (-1, 1):
        at = (yc + far[1], s * far[0])
        part -= _xcyl(sc.clearance / 2, -1, X_RIM + 1, *at) + _xcyl(sc.head / 2, -1, X_RIM - sc.under_head, *at)
    for y, z in COLS:
        part -= _xcyl(F.m3_insert_hole / 2, X_DECK - F.m3_insert_depth - 2, X_DECK + 1, y, z)
    # lightening + cooling: triangles in the long walls (45 deg sides print unsupported)
    ya, yb = GR.column_y[0] + 5.0, GR.column_y[1] - 5.0
    x0, x1 = X_RIM + 3.5, X_DECK - 4.5
    win = None
    n = 3
    step = (yb - ya) / n
    for i in range(n):
        u = ya + i * step
        for tri in ([(u + 1.8, x0), (u + step - 1.8, x0), (u + step / 2, x1 - 1.0)],):
            f = og.smooth(make_face(Polyline(*[(b, a) for a, b in tri], close=True)), 0, 1.5)
            win = f if win is None else win + f
    part -= Pos(0, 0, -40) * extrude(win, amount=80)
    return part


def _rack_section(grow: float = 0.0):
    """Rack cross-section in (z, x): dovetail foot on the outer edge only."""
    return [(Z_RB, X_R0), (Z_RF, X_R0), (Z_RF, X_R0 + 1.6), (Z_RO, X_R0 + 1.6 + Z_RF - Z_RO), (Z_RO, X_R1), (Z_RB, X_R1)]


def gripper_deck() -> Part:
    """Rail deck: closes the servo box, carries both racks. Dovetail rails outside, a floor key under each rack, two posts
    for the pinion cover. Prints flat with no supports."""
    hy = GR.rail_len / 2
    plate = og.smooth(RectangleRounded(2 * hy, 2 * Z_WALL, 5), 0, 0)
    part = Pos(X_DECK, 0, 0) * extrude(Plane.YZ * plate, amount=GR.deck_t)
    x_top = X_R1 - 1.0
    c = RC
    # rail wall with a 45 deg inward hook over the rack's foot
    prof = [(Z_WALL, X_FLOOR - 0.5), (Z_WALL, x_top), (Z_RO + c, x_top), (Z_RO + c, X_R0 + 1.6 + Z_RF - Z_RO + 1.4 * c),
            (Z_RF + c, X_R0 + 1.6 + 0.4 * c), (Z_RF + c, X_FLOOR - 0.5)]
    face = Plane.ZX * make_face(Polyline(*prof, close=True))              # local x -> Z, local y -> X, normal -> Y
    rail = Pos(0, -hy, 0) * extrude(face, amount=2 * hy)
    rail &= Pos(X_DECK, 0, 0) * extrude(Plane.YZ * plate, amount=40)
    key = _xbox(X_FLOOR - 0.5, X_FLOOR + KEY_H, -hy + 1, hy - 1, KEY_Z - KEY_W / 2, KEY_Z + KEY_W / 2)
    half = rail + key
    part += half + Rot(180, 0, 0) * half
    part -= _xcyl(HN.od / 2 + 1.0, X_DECK - 1, X_FLOOR + 1)
    st_w, st_h = SS.top_strip
    part -= _xbox(X_DECK - 1, X_DECK + st_h + 0.1, BC - PL / 2, 0, -st_w / 2 - 0.5, st_w / 2 + 0.5)
    for y in (-GR.post_y, GR.post_y):
        part += _xcyl(GR.post_r, X_FLOOR - 0.5, X_COVER, y) + Pos(X_FLOOR - 0.01, y, 0) * XP * Cone(GR.post_r + 1.5, GR.post_r, 1.5, align=BOT)
        part -= _xcyl(1.3, X_COVER - 8, X_COVER + 1, y)
    for y, z in COLS:                                                       # flush countersunk M3 under the racks
        part -= _xcyl(F.m3_clearance / 2, X_DECK - 1, X_FLOOR + 5, y, z)
        part -= Pos(X_FLOOR - 1.9, y, z) * XP * Cone(F.m3_clearance / 2, 3.3, 1.7, align=BOT)
        part -= _xcyl(3.3, X_FLOOR - 0.2, X_FLOOR + 5, y, z)
    return part


def gripper_rack() -> Part:
    """One jaw's rack (z > 0 side), y = 0 at the grip face, tail toward -Y. Teeth in the print plane, so they are strong
    and accurate; finger seat on top with 2 M3 inserts. Two identical prints."""
    m, tail, head = GR.pinion_module, GR.rack_tail, GR.foot_l
    body = Pos(0, -tail, 0) * extrude(Plane.ZX * make_face(Polyline(*_rack_section(), close=True)), amount=tail + head)
    pitch, ha, tw = math.pi * m, m, math.tan(math.radians(20))
    z_p = PR + GR.backlash
    teeth = None
    for i in range(-int(tail // pitch) - 1, 3):
        yc = (i + 0.5) * pitch
        if yc - pitch / 2 < -tail:
            continue
        zr, zt = Z_RB + 0.3, z_p - ha
        wr, wt = pitch / 4 + (zr - z_p) * tw, pitch / 4 - ha * tw
        q = make_face(Polyline((yc - wr, zr), (yc - wt, zt), (yc + wt, zt), (yc + wr, zr), close=True))
        s = Pos(X_R0, 0, 0) * extrude(Plane.YZ * q, amount=GR.rack_h)
        teeth = s if teeth is None else teeth + s
    part = body + teeth
    seat = _xbox(X_R1 - 1, X_BOSS, 0, head, GR.cover_w / 2 + 0.5, Z_RO)
    part += seat
    part -= _xbox(X_R0 - 1, X_R0 - RC + KEY_H + 0.3, -tail - 1, head + 1, KEY_Z - KEY_W / 2 - RC, KEY_Z + KEY_W / 2 + RC)
    for y in GR.foot_screws:
        part -= _xcyl(F.m3_insert_hole / 2, X_BOSS - F.m3_insert_depth, X_BOSS + 1, y, Z_FS)
    return part


@cache
def gripper_pinion() -> Part:
    """26T module 1 pinion straight on the disc horn: 4 M3 x 6 (supplied) with sunk heads and 3.2 mm of gear under them.
    Axis +Z here, z = 0 on the horn. Big enough that the M3 heads sit inside the tooth roots."""
    hubh = X_R0 - X_HORN - 0.1
    g = SpurGear(module=GR.pinion_module, tooth_count=GR.pinion_teeth, pressure_angle=20, thickness=GR.rack_h)
    zmin = g.bounding_box().min.Z
    p = Pos(0, 0, hubh - zmin) * g + Cylinder(HN.od / 2, hubh + 0.5, align=BOT)
    return p - horn_cuts(GR.pinion_under_head, 30, centre_through=1.8)


def gripper_cover() -> Part:
    """Brass pinion cover: keeps fingers off the mesh and holds the racks' inner edges down. 2 M3 x 8 countersunk into the posts, flush: the fingers pass just over it."""
    f = RectangleRounded(2 * (GR.post_y + 5), GR.cover_w, 5)
    c = Pos(X_COVER, 0, 0) * extrude(Plane.YZ * f, amount=GR.cover_t)
    for i in range(8):
        a = math.radians(45 * i + 22.5)
        c -= _xcyl(2.2, 0, 100, 9.0 * math.cos(a), 9.0 * math.sin(a))
    for y in (-GR.post_y, GR.post_y):
        c -= _xcyl(F.m3_clearance / 2, 0, 100, y)
        c -= Pos(X_COVER + GR.cover_t - 1.9, y, 0) * XP * Cone(F.m3_clearance / 2, 3.35, 1.7, align=BOT)   # flush heads
        c -= _xcyl(3.35, X_COVER + GR.cover_t - 0.2, 100, y)
    return c


def gripper_finger() -> Part:
    """Jaw A's finger, grip face at y = 0. Bolts to the rack seat with 2 M3 x 8. Tapered with the bending moment, truss web,
    a rib up to the screw foot, V-grooves for round things. Prints on its side; swap it without touching the drive."""
    zf = GR.jaw_width / 2
    x0, xa = X_BOSS, X_BOSS + GR.foot_t
    L = GR.jaw_length
    root, tip = GR.foot_l, GR.tip_t
    back = [(xa + L * k / 10, tip + (root * 0.72 - tip) * math.sqrt(1 - k / 10)) for k in range(11)]
    prof = make_face(Polyline((x0, 0), (xa + L, 0), *reversed(back), (xa, root), (x0, root), close=True))
    prof = og.smooth(prof, concave=5, convex=1.5)
    body = Pos(0, 0, -zf) * extrude(prof, amount=2 * zf)
    # truss web behind a 4.5 mm grip skin
    web = prof - Pos(xa + L / 2, 0) * Rectangle(L + 60, 2 * 2.6)
    win = og.truss_windows(web, xa + 1.5, xa + L * 0.80, bays=2, member=2.6, chord=2.4, depth=2 * zf + 4, z0=-zf - 1, round_r=1.0)
    if win is not None:
        body -= win
    # screw foot reaching over to the rack, with a rib in the finger's plane between the two screws
    foot = _xbox(x0, xa, 0, root, zf - 1, Z_RO)
    y_r = sum(GR.foot_screws) / 2
    rib = make_face(Polyline((xa - 1, zf - 0.5), (xa + 17, zf - 0.5), (xa + 1.5, Z_RO), (xa - 1, Z_RO), close=True))
    foot += Pos(0, y_r + 2.0, 0) * extrude(Plane.XZ * rib, amount=4.0)
    part = body + foot
    for y in GR.foot_screws:
        part -= _xcyl(F.m3_clearance / 2, x0 - 1, xa + 1, y, Z_FS)
        part -= _xcyl(3.1, x0 + 3.2, xa + 30, y, Z_FS)
    # grip: one V across (upright round things) and one along (rods held lengthwise)
    v = Rot(0, 0, 45) * Box(2.8, 2.8, 60)
    part -= Pos(xa + L * 0.55, 0, 0) * v
    part -= Pos(xa + L * 0.5 + 6, 0, 0) * Rot(0, 90, 0) * Rot(0, 0, 45) * Box(2.8, 2.8, L)
    return part


def mesh_angle(q: float) -> float:
    """Pinion angle (deg about +X) that meshes with jaw A at travel q, for this gear's tooth phase."""
    return _phase() - math.degrees(q / PR)


@cache
def _phase() -> float:
    ref = XP * gripper_pinion()
    rack = gripper_rack()
    best = min(((sum(s.volume for s in ((Rot(k * 360 / GR.pinion_teeth / 24, 0, 0) * ref) & rack).solids())), k) for k in range(24))
    return best[1] * 360 / GR.pinion_teeth / 24


def jaw_parts(opening: float) -> dict[str, Part]:
    q = opening / 2
    a = Pos(0, q, 0)
    b = Rot(180, 0, 0) * a
    return {"gripper_rack_a": a * gripper_rack(), "gripper_finger_a": a * gripper_finger(),
            "gripper_rack_b": b * gripper_rack(), "gripper_finger_b": b * gripper_finger()}
