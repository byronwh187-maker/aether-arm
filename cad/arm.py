"""Aether Arm v0 structure: geared base, shoulder, elbow, forearm, wrist and gripper.

Design idea: one *geared joint module* (bearing tower + 6806 + printed hub + 80T gear + coupler, driven by an
STS3215 + 40T pinion on a sliding sled) is reused for the base, shoulder and elbow. Links bolt flat onto the
module's output coupler. Wrist pitch, wrist roll and gripper are direct-drive STS3215s.

Module local frame: plate normal +Z, plate bottom at z = 0, output axis = local Z through the origin,
servo spline axis at local (+center_distance, 0).
Zero pose: upper arm vertical, forearm horizontal pointing +X, gripper pointing +X.
"""
from __future__ import annotations

import math

from bd_warehouse.gear import SpurGear
from build123d import (
    Align,
    Box,
    Circle,
    Cone,
    Cylinder,
    Location,
    Part,
    Plane,
    Polyline,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    SlotCenterToCenter,
    extrude,
    revolve,
    Axis,
    loft,
    make_face,
    mirror,
)

from shapely.ops import unary_union

from . import gripper as gp
from . import organic as og
from . import pod
from .params import P
from .rig import axle_retainer, clamp_ring, hub, servo_sled
from .vitamins import bearing, pinion40, pinion_height, rexshaft, servo_shift, sts3215, wheel80

BOT = (Align.CENTER, Align.CENTER, Align.MIN)
M, G, T, F, H = P.module, P.gears, P.tolerances, P.fasteners, P.hub
B6 = P.bearings.b6806
SW, SL, SH = P.servo.body
SOFF = P.servo.spline_offset_y

# ---- module Z stack (local) ----
Z_SERVO = M.plate_thickness + M.sled_floor
Z_GEAR = Z_SERVO + SH + M.pinion_gap
Z_FLANGE = Z_GEAR - H.flange_thickness
Z_BEARING_TOP = Z_FLANGE - 1.0
Z_GEAR_TOP = Z_GEAR + G.thickness_estimate        # top of the 80T rim and the pinion teeth
Z_COUPLER_BOT = Z_GEAR + G.wheel.web               # coupler drops into the rim pocket and clamps the thin web
Z_HUB_TOP = Z_GEAR + pinion_height()               # steel pinion hub top (teeth down, hub up)
Z_SHAFT_SEAT = Z_SERVO + P.servo.shape.spline_boss[1]   # REX shaft head seats on the servo's spline boss
SHAFT_LEN = Z_HUB_TOP - Z_SHAFT_SEAT               # REX servo shaft after cutting it flush with the hub top
Z_COUPLER_TOP = Z_GEAR_TOP + M.coupler_thickness
Z_RET_FLOOR = Z_BEARING_TOP - B6.width - (H.retainer.floor + H.axle_length - B6.width + H.retainer.clamp_gap)  # ADR-027 cup floor underside
Z_RETAINER = -H.retainer.gap                       # ADR-027 top hat: flange top face, just off the plate's back face
RET_REACH = Z_BEARING_TOP - B6.width               # bearing underside above the plate's back face
MED_SPACER = H.retainer.medallion_spacer           # medallions stand off the back face over the flange
CD = G.center_distance
SLED_W = SW + T.slip_fit + 2 * P.test_rig.sled_wall
SLED_L = SL + T.slip_fit + 2 * P.test_rig.sled_wall
BOLT_DY = SLED_L / 2 - 7


def _slot(length, width, depth):
    from build123d import SlotCenterToCenter
    return extrude(SlotCenterToCenter(length - width, width), amount=depth)


def module_features(plate: Part, cable_window: bool = False, back_features: bool = True) -> Part:
    """Add tower, bearing pocket, wire bore and sled slots to a plate whose bottom face is z = 0.
    cable_window: a slot in the tower wall (toward the servo) so cables leave the hollow joint inside the link.
    back_features: clearance holes for the gear-guard posts and insert holes for the medallion on the back face."""
    t = M.plate_thickness
    tower = Pos(0, 0, t) * Cylinder(M.tower_od / 2, Z_BEARING_TOP - t, align=BOT)
    part = plate + tower
    part -= Pos(0, 0, Z_BEARING_TOP - B6.width) * Cylinder((B6.od + T.bearing_pocket) / 2, B6.width, align=BOT)
    part -= Cylinder((B6.id + 4) / 2, Z_BEARING_TOP, align=BOT)
    for y in (-SOFF - BOLT_DY, -SOFF + BOLT_DY):
        part -= Pos(CD, y, 0) * _slot(P.test_rig.slot_length, F.m3_clearance, t)
    if cable_window:
        part -= Pos(21, 0, t + 2) * Box(14, 10, 10, align=BOT)
    if back_features:
        for x, y in _guard_posts():
            part -= Pos(x, y, 0) * Cylinder(F.m3_clearance / 2, t, align=BOT)
        for x, y in _medallion_screws():
            part -= Pos(x, y, 0) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
    return part


# ---------------- gear guard and medallion (ADR-013) ----------------
GD = P.guard
MD = P.medallion
Z_GUARD = Z_GEAR - GD.skirt_below_gear
Z_LID = Z_GEAR_TOP + 0.8


def _guard_posts():
    return [(GD.post_circle * math.cos(math.radians(a)), GD.post_circle * math.sin(math.radians(a))) for a in (90, 180, 270)]


def _medallion_screws():
    r = MD.screw_circle_r
    return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in (60, 180, 300)]


def _guard_inner():
    tip_w = G.module * (G.wheel.teeth + 2) / 2 + GD.clearance
    tip_p = G.module * (G.pinion.teeth + 2) / 2 + GD.clearance
    return og.smooth(Circle(tip_w) + Pos(CD, 0) * Circle(tip_p), concave=10, convex=0)


def guard_lobes():
    """Plate lobes under the guard posts (added to a module plate's outline)."""
    out = None
    for x, y in _guard_posts():
        c = Pos(x, y) * Circle(GD.post_r + 3)
        out = c if out is None else out + c
    return out


def _guard_whole() -> Part:
    """Gear guard drum: skirt + lid ring around the 80T gear and pinion mesh (the pinch point), carried by three
    posts from the module plate. M3 screws come up through the plate into pilots in the posts.
    Dec 23 (ADR-029): split at the lid plane into a ring (posts + skirt) and a lid, because a one-piece guard can't go
    on: its lid ring is smaller than the gear and its posts sat under the gear rim."""
    t = M.plate_thickness
    inner = _guard_inner()
    outer = og.offset(inner, GD.wall)
    g = Pos(0, 0, Z_GUARD) * extrude(outer - inner, amount=Z_LID - Z_GUARD)
    g += Pos(0, 0, Z_LID) * extrude(outer - Circle(M.coupler_od / 2 + 1.2), amount=GD.lid)
    # the steel pinion hub rises through the lid: slot (the sled slides to set mesh) + chimney around the set screw
    travel = P.test_rig.slot_length - F.m3_clearance
    hole = Pos(CD, 0) * SlotCenterToCenter(travel, G.pinion.hub_od + 2 * GD.clearance)
    chim = og.offset(hole, GD.wall)
    z_chim = Z_COUPLER_TOP - 0.6
    g += Pos(0, 0, Z_LID) * extrude(chim, amount=z_chim - Z_LID)
    g -= Pos(0, 0, Z_LID - 0.01) * extrude(hole, amount=z_chim - Z_LID + 0.02)
    # standoff posts (ADR-023): load-following taper from the screw foot to the skirt, a flared root that spreads
    # into the skirt, and a pilaster that carries on up the outside of the skirt and fuses with the lid
    PS = GD.post
    # gear clearance: nothing inside the skirt from gear_gap BELOW the gear face upward (the posts' flares used to touch
    # the underside of the gear rim, ADR-029)
    keep_out = Pos(0, 0, Z_GEAR - GD.gear_gap) * extrude(inner, amount=Z_LID - Z_GEAR + GD.gear_gap + GD.lid + 1)
    for x, y in _guard_posts():
        h_foot = PS.foot_h                                                         # stays slim where the plate's rim wraps it
        h_col = Z_GUARD - PS.flare_h - t - h_foot
        post = Pos(x, y, t) * Cylinder(GD.post_r, h_foot + 0.01, align=BOT)
        post += Pos(x, y, t + h_foot) * Cone(GD.post_r, PS.root_r, h_col, align=BOT)      # no step: taper starts at the foot
        post += Pos(x, y, t + h_foot + h_col) * Cone(PS.root_r, PS.flare_r, PS.flare_h, align=BOT)
        post += Pos(x, y, Z_GUARD - 0.01) * Cylinder(PS.flare_r, Z_LID + GD.lid - Z_GUARD, align=BOT)
        post -= keep_out
        g += post
        g -= Pos(x, y, t) * Cylinder(PS.screw_pilot / 2, PS.screw_depth, align=BOT)     # M3 threads straight in (no insert)
    return g


def _guard_lid_screws():
    r = GD.lid_screw_r
    return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in (90, 180, 270)]


def gear_guard() -> Part:
    """Guard ring (ADR-029): posts + skirt, everything below the lid plane. Fits BEFORE the gear: the gear drops in
    from above through the open top. 3 M3 x 12 from the back of the plate into the posts, as before; 3 pilots in the
    buttress tops take the lid screws."""
    g = _guard_whole() & (Pos(0, 0, Z_LID) * Box(400, 400, 400, align=(Align.CENTER, Align.CENTER, Align.MAX)))
    for x, y in _guard_lid_screws():
        g -= Pos(x, y, Z_LID - GD.lid_screw_depth) * Cylinder(GD.post.screw_pilot / 2, GD.lid_screw_depth + 0.01, align=BOT)
    return g


def gear_guard_lid() -> Part:
    """Guard lid (ADR-029): the lid ring and pinion chimney, with 3 bosses; 3 M3 x 10 down into the ring's buttresses.
    Goes on after the gear and coupler, before the link."""
    g = _guard_whole() & (Pos(0, 0, Z_LID) * Box(400, 400, 400, align=BOT))
    for x, y in _guard_lid_screws():
        g += Pos(x, y, Z_LID) * Cylinder(GD.lid_boss_r, GD.lid + GD.lid_boss_h, align=BOT)
        g -= Pos(x, y, Z_LID) * Cylinder(F.m3_clearance / 2, GD.lid + GD.lid_boss_h, align=BOT)
    return g


def _med_spacers() -> Part:
    """3 spacers under a medallion (ADR-027 top hat): they stand it off the back face over the retainer flange and leave
    the gaps between them open for the cables."""
    out = None
    for x, y in _medallion_screws():
        w = Pos(x, y, -MED_SPACER) * (Cylinder(H.retainer.spacer_od / 2, MED_SPACER, align=BOT) - Cylinder(F.m3_clearance / 2, MED_SPACER, align=BOT))
        out = w if out is None else out + w
    return out


def medallion_spacer_set() -> Part:
    """Six loose spacers (3 per medallion) on one print."""
    out = None
    for i in range(6):
        w = Pos(10 * (i % 3), 10 * (i // 3), 0) * (Cylinder(H.retainer.spacer_od / 2, MED_SPACER, align=BOT) - Cylinder(F.m3_clearance / 2, MED_SPACER, align=BOT))
        out = w if out is None else out + w
    return out


def medallion(cable_notch: bool = False) -> Part:
    """Brass end cap with a gear motif of our own: toothed rim, six spoke windows, raised hub ring.
    Covers the hollow joint bore on the back of a module plate (3 x M3 into inserts)."""
    t = MD.thickness
    m = Pos(0, 0, t / 2) * SpurGear(module=MD.module, tooth_count=MD.teeth, pressure_angle=20, thickness=t)
    m += Cylinder(9, t + 1, align=BOT) - Cylinder(6, t + 1, align=BOT)
    for i in range(6):
        a0, a1 = math.radians(60 * i + 8), math.radians(60 * i + 52)
        pts = [(10 * math.cos(a0 + (a1 - a0) * k / 4), 10 * math.sin(a0 + (a1 - a0) * k / 4)) for k in range(5)]
        pts += [(17 * math.cos(a1 - (a1 - a0) * k / 4), 17 * math.sin(a1 - (a1 - a0) * k / 4)) for k in range(5)]
        m -= Pos(0, 0, -1) * extrude(og.smooth(make_face(Polyline(*pts, close=True)), 0, 1.5), amount=t + 3)
    for x, y in _medallion_screws():
        m -= Pos(x, y, 0) * Cylinder(F.m3_clearance / 2, t, align=BOT)
        m -= Pos(x, y, t - 1.5) * Cylinder(3.1, 1.5, align=BOT)
    if cable_notch:
        m -= Pos(21, 0, 0) * Box(18, 10, t + 2, align=BOT)
    return m


BASE_PLATTER_SCREWS = (90.0, 210.0, 330.0)   # midway between the 6 clamp counterbores
BASE_PLATTER_R = 16.0


def coupler(tube_height: float = 0.0) -> Part:
    """Output coupler: clamps the 80T gear to the hub and gives links a bolt face (4 inserts on the top)."""
    h = Z_COUPLER_TOP - Z_COUPLER_BOT            # from the gear web up to the link face
    c = Cylinder(M.coupler_od / 2, h, align=BOT)
    top = h
    if tube_height:
        c += Pos(0, 0, top) * Cylinder(20, tube_height, align=BOT)
        top += tube_height
    c -= Cylinder(H.wire_bore / 2, top, align=BOT)
    for i in range(H.clamp_bolts):
        loc = Location((0, 0, 0), (0, 0, 360 / H.clamp_bolts * i))
        c -= loc * Pos(H.clamp_bolt_circle / 2, 0, 0) * Cylinder(F.m3_clearance / 2, h, align=BOT)
        # deep counterbore, open right through the top (and through the base tube, Dec 22 fix): M3 x 8 still
        c -= loc * Pos(H.clamp_bolt_circle / 2, 0, 2.8) * Cylinder(3.1, top - 2.8, align=BOT)
    if tube_height:
        # platter screws: 3 inserts in the tube top, between the clamp counterbores (ADR-024)
        for a in BASE_PLATTER_SCREWS:
            loc = Location((0, 0, 0), (0, 0, a))
            c -= loc * Pos(BASE_PLATTER_R, 0, top - F.m3_insert_depth) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
        return c
    r = M.link_bolt_circle / 2
    if not tube_height and h > 10:
        # lightening groove from below (ADR-011): keeps the web contact inside r 15 and the rim of the link face,
        # with solid bosses round the four link inserts
        groove = Cylinder(21.2, h - 4, align=BOT) - Cylinder(15.0, h - 4, align=BOT)
        for i in range(4):
            loc = Location((0, 0, 0), (0, 0, 45 + 90 * i))
            groove -= loc * Pos(r, 0, 0) * Cylinder(F.m3_insert_hole / 2 + 2.2, h, align=BOT)
        c -= groove
    for i in range(4):
        loc = Location((0, 0, 0), (0, 0, 45 + 90 * i))
        c -= loc * Pos(r, 0, top - F.m3_insert_depth) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
    return c


def _link_holes(part: Part, x: float, y: float = 0.0) -> Part:
    part -= Pos(x, y, 0) * Cylinder(H.wire_bore / 2, 50, align=BOT)
    for i in range(4):
        loc = Location((x, y, 0), (0, 0, 45 + 90 * i))
        part -= loc * Pos(M.link_bolt_circle / 2, 0, 0) * Cylinder(F.m3_clearance / 2, 50, align=BOT)
    return part


def _cradle(x: float, y_center: float, z0: float, height: float) -> Part:
    """Open servo cradle (servo spline +Z at (x, y_center + SOFF)), with zip-tie slots."""
    w, l = SS.width + T.slip_fit, SS.length + T.slip_fit
    y_center -= DSH
    c = Pos(x, y_center, z0) * Box(SW + T.slip_fit + 6, l + 6, height, align=BOT)   # outside unchanged (cover meets it)
    c -= Pos(x, y_center, z0) * Box(w, l, height, align=BOT)
    for dy in (-l / 4, l / 4):
        c -= Pos(x, y_center + dy, z0 + height / 2) * Box(w + 6, 4, 2.5)
    return c


# ---------------- servo seat (datasheet underside, Dec 22) ----------------
SS = P.servo.shape
DSH = servo_shift()                       # body centre sits this far toward -Y of the reference centre
SPLINE_TOP = SS.spline_top                # spline top above the case's bottom rim


def servo_pocket(height: float) -> Part:
    """Body-shaped pocket (slip fit) in the servo's own frame (rim at z = 0, spline at y = +SOFF)."""
    return Pos(0, -DSH, 0) * Box(SS.width + T.slip_fit, SS.length + T.slip_fit, height, align=BOT)


def servo_seat_cuts(floor: float) -> Part:
    """Cuts for a link floor whose top is the servo's bottom rim (servo frame, floor occupies -floor < z < 0): reliefs for
    the output idler boss and the far-end block, a well under the two plugs with a cable exit toward -X, and the four
    PA3.0 x 5 mounting screws from below. No washers: 0.5 mm of washer would cost a fifth of the thread in the servo.
    Every screw keeps a full seat (LK.servo_screw.under_head) inside a solid boss; the cable cuts go round it."""
    bw, bl, bd, by = SS.block
    sc = LK.servo_screw
    cut = Pos(0, SOFF, -SS.idler_boss[1] - 0.5) * Cylinder(SS.idler_boss[0] / 2 + 0.6, SS.idler_boss[1] + 0.5, align=BOT)
    cut += Pos(0, by - DSH, -bd - 0.5) * Box(bw + 0.5, bl + 0.5, bd + 0.5, align=BOT)
    dep, rc = floor - 1.6, P.sled.rim_clear
    y0, y1 = (v - DSH for v in sc.cable_y)                    # cable exit: between the near and far screw bosses
    wires = Pos(0, SS.connectors_y - DSH - 1.5, -dep) * Box(2 * rc, 12, dep, align=BOT)
    wires += Pos(-SS.width / 2 - 3, (y0 + y1) / 2, -dep) * Box(SS.width / 2 + 3, y1 - y0, dep, align=(Align.MIN, Align.CENTER, Align.MIN))
    boss = None
    for hx, hy in SS.screw_holes:
        for sx in (-1, 1):
            q = Pos(sx * hx, hy - DSH, -dep) * Cylinder(sc.boss_r, dep, align=BOT)
            boss = q if boss is None else boss + q
    plugs = Pos(0, SS.connectors_y - DSH - 1.35, -dep) * Box(2 * sc.plug[0], sc.plug[1], dep, align=BOT)
    cut += wires - (boss - plugs)
    lay = 0.2
    for hx, hy in SS.screw_holes:
        for sx in (-1, 1):
            c, zs = Pos(sx * hx, hy - DSH, -floor), floor - sc.under_head
            cut += c * Cylinder(sc.clearance / 2, floor, align=BOT)
            cut += c * Cylinder(sc.head / 2, zs, align=BOT)
            cut += c * Pos(0, 0, zs) * (Cylinder(sc.head / 2, lay, align=BOT) & Box(20, sc.clearance, lay, align=BOT))   # bridge in
            cut += c * Pos(0, 0, zs) * Box(sc.clearance, sc.clearance, 2 * lay, align=BOT)                               # two steps
    return cut


# ---------------- base ----------------
BASE = P.base
LS = P.lazy_susan
Z_DECK = Z_COUPLER_TOP + 1.0
Z_LS = Z_DECK + 4.0
Z_PLATTER = Z_LS + LS.thickness
BASE_TUBE = Z_PLATTER - Z_COUPLER_TOP


POST = BASE.footprint / 2 - 11        # corner post centres, inside the rounded corners
CORNER_R = 20.0


def base_housing() -> Part:
    """One-piece housing (ADR-018), drawn as one part: a single 236 x 150 mm rounded outline, one floor (6 mm
    under the gear stack, 3 mm under the electronics bay), one continuous perimeter wall and an internal bulkhead
    between the base and the bay. Every interface of the earlier base and pod is kept."""
    s, w, fl = BASE.footprint, BASE.wall, M.plate_thickness
    outline = pod.housing_outline()
    x_b = pod.X_FRONT                                              # bulkhead outer face (old base rear wall)
    base_zone = Pos((s / 2 + x_b) / 2, 0) * Rectangle(s / 2 - x_b, s + 2)
    floor = extrude(outline & base_zone, amount=fl) + extrude(outline - base_zone, amount=P.pod.floor)
    for sx, sy in ((-1, -1), (-1, 1)):   # floor windows beside the gear stack
        floor -= Pos(sx * 44, sy * 40, -1) * extrude(RectangleRounded(30, 34, 8), amount=fl + 2)
    part = module_features(floor)
    part += extrude(outline - og.offset(outline, -w), amount=Z_DECK)            # one perimeter wall
    part += Pos(x_b + w / 2, 0, 0) * Box(w, s - w, Z_DECK, align=BOT)          # bulkhead
    for sx in (-1, 1):
        for sy in (-1, 1):               # deck posts (M3 inserts on top)
            part += Pos(sx * POST, sy * POST, fl) * Cylinder(5, Z_DECK - fl, align=BOT)
    part += pod.base_adds() + pod.bay_adds(Z_DECK)
    # cuts last, on the fused body
    for sy in (-1, 1):                   # arched windows so the gears are on show
        part -= Pos(0, sy * (s / 2 - w / 2), 15 + (Z_DECK - 30) / 2) * Rot(90, 0, 0) * extrude(
            SlotCenterToCenter(46, Z_DECK - 30), amount=w + 2, both=True)
    for sx in (-1, 1):
        for sy in (-1, 1):
            part -= Pos(sx * POST, sy * POST, -0.01) * Cylinder(BASE.foot_hole / 2, 4.5, align=BOT)
            part -= Pos(sx * POST, sy * POST, Z_DECK - F.m3_insert_depth) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth + 0.01, align=BOT)
    part -= pod.bulkhead_cut()
    part -= pod.bay_cuts(Z_DECK)
    return part


def base_deck() -> Part:
    d = extrude(pod.deck_outline(), amount=4) - Cylinder(30, 4, align=BOT)   # square rear edge meets the bay lid
    d -= Box(LS.size + 0.6, LS.size + 0.6, 1.2, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, 4)))
    for sx in (-1, 1):
        for sy in (-1, 1):
            d -= Pos(sx * POST, sy * POST, 0) * Cylinder(F.m3_clearance / 2, 4, align=BOT)
    for a in PS_STOP.screw_angles:       # ADR-027: pilots for the pan stop ring screws (drill 2.6 x 3.5 in a printed deck)
        d -= Location((0, 0, 0), (0, 0, a)) * Pos(PS_STOP.screw_r, 0, 0) * Cylinder(PS_STOP.pilot / 2, 3.5, align=BOT)
    return d


PS_STOP = P.base.pan_stop


def pan_stop() -> Part:
    """ADR-027: thrust stop for the pan joint. Hangs under the deck and comes down to 'gap' above the base 80T rim (like
    the gear-guard lids on the other joints), so lifting the arm pulls the gear against this ring instead of pulling the
    hub and bearing out of the housing. Local z = 0 at the deck underside; it hangs down (negative z)."""
    s = PS_STOP
    h = Z_DECK - (Z_GEAR_TOP + s.gap)
    r_in, r_tube, r_out, r_fl = M.coupler_od / 2 + 1.2, s.tube_r_in, s.tube_r_out, s.flange_r
    prof = Polyline((r_in, -h), (r_tube + 2.5, -h), (r_tube + 2.5, -s.flange), (r_fl, -s.flange), (r_fl, 0), (r_tube, 0),
                    (r_tube, -h + s.lip + (r_tube - r_in)), (r_in, -h + s.lip), close=True)
    ring = revolve(Plane.XZ * make_face(prof), Axis.Z)
    for a in s.screw_angles:
        loc = Location((0, 0, 0), (0, 0, a))
        ring -= loc * Pos(s.screw_r, 0, -s.flange) * Cylinder(F.m3_clearance / 2, s.flange, align=BOT)
    return ring


def platter() -> Part:
    # ADR-028: a lobe under the spring mast so its whole foot lands on the platter with a full margin
    lobe = Pos(0, P.spring.mast_y) * og.offset(_mast_foot_plan(), P.spring.foot.platter_margin)
    outline = og.smooth(Circle(BASE.platter_d / 2) + lobe, concave=18, convex=0)
    p = extrude(outline, amount=BASE.platter_thickness)
    p -= Cylinder(H.wire_bore / 2, BASE.platter_thickness, align=BOT)
    for a in BASE_PLATTER_SCREWS:      # 3 M3 x 8 down into the coupler tube; heads counterbored flush (the upright foot sits over one)
        loc = Location((0, 0, 0), (0, 0, a))
        p -= loc * Pos(BASE_PLATTER_R, 0, 0) * Cylinder(F.m3_clearance / 2, BASE.platter_thickness, align=BOT)
        p -= loc * Pos(BASE_PLATTER_R, 0, BASE.platter_thickness - 3.3) * Cylinder(3.1, 3.3, align=BOT)
    for x, y in UPRIGHT_FOOT_BOLTS:
        p -= Pos(x, y, 0) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, BASE.platter_thickness)))
    # spoked wheel: kidney windows between 6 spokes, skipping the sector under the upright foot
    fx0, fx1, fy0, fy1 = UPRIGHT_FOOT
    foot = Pos((fx0 + fx1) / 2, (fy0 + fy1) / 2) * Rectangle(fx1 - fx0 + 12, fy1 - fy0 + 12)
    foot += Pos(0, P.spring.mast_y) * Rectangle(64, 30)                          # spring mast foot
    for x in MAST_SCREWS_X:   # mast screws come up from under the platter into inserts in the mast
        p -= Pos(x, P.spring.mast_y, 0) * Cylinder(F.m3_clearance / 2, BASE.platter_thickness, align=BOT)
        p -= Pos(x, P.spring.mast_y, 0) * Cylinder(3.1, 2.5, align=BOT)
    r0, r1 = 27.0, BASE.platter_d / 2 - 8
    for i in range(6):
        a0, a1 = math.radians(60 * i + 8), math.radians(60 * i + 52)
        pts = [(r0 * math.cos(a0 + (a1 - a0) * k / 6), r0 * math.sin(a0 + (a1 - a0) * k / 6)) for k in range(7)]
        pts += [(r1 * math.cos(a1 - (a1 - a0) * k / 6), r1 * math.sin(a1 - (a1 - a0) * k / 6)) for k in range(7)]
        kidney = og.smooth(make_face(Polyline(*pts, close=True)), 0, 4)
        if (kidney & foot).area > 1:
            continue
        p -= Pos(0, 0, -1) * extrude(kidney, amount=BASE.platter_thickness + 2)
    return p


MAST_SCREWS_X = (-P.spring.foot.length / 2 + P.spring.mast_thickness / 2, P.spring.foot.length / 2 - P.spring.mast_thickness / 2)  # foot-end centres (ADR-028)


# ---------------- shoulder upright ----------------
# Upright local frame = module frame; servo hangs below the shoulder axis (local +X -> world -Z).
SH_H = BASE.shoulder_height
UPRIGHT_FOOT = (-45.0, 30.0, 4.0, 30.0)   # world x0, x1, y0, y1 of the plate root on the platter
UPRIGHT_FOOT_LUGS = (-57.0, 55.0)          # the foot plate runs out past both sides as bolt lugs (ADR-025/026)
UPRIGHT_FOOT_BOLTS = [(-51.0, 8.0), (-51.0, 19.0), (46.0, 8.0), (46.0, 19.0)]   # outside the upright body: clear head and key access from above
UPRIGHT_Y0 = 30.0                          # world y of the plate's back face


SLED_ENV = (CD - SLED_W / 2 - 4, CD + SLED_W / 2 + 4, -SOFF - SLED_L / 2 - 4, -SOFF + SLED_L / 2 + 4)  # x0 x1 y0 y1


def _sled_envelope() -> Rectangle:
    x0, x1, y0, y1 = SLED_ENV
    return Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0, y1 - y0)


def _sled_keepout(z0: float) -> Part:
    x0, x1, y0, y1 = SLED_ENV
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * Box(x1 - x0 - 4, y1 - y0 - 4, 60, align=BOT)


def shoulder_upright() -> Part:
    """Cantilever from the foot: outline flares toward the foot (moment root), flanged edge, curved gussets."""
    t = LK.skin
    fx0, fx1, fy0, fy1 = UPRIGHT_FOOT
    centre = (fx0 + fx1) / 2

    def depth(x):  # x = local distance from the shoulder axis toward the foot (root at SH_H)
        return og.moment_depth(SH_H - x, SH_H, fx1 - fx0, 56, tip_moment=0.55)

    outline = og.smooth(Circle(M.tower_od / 2 + 4) + _sled_envelope() + guard_lobes()
                        + og.beam_outline(0, SH_H, depth, lambda x: centre * x / SH_H), concave=10, convex=4)
    part = module_features(og.plate(outline, t))
    part += og.tapered_rim(outline, LK.rim_width, t, lambda x: LK.rim_height * (0.6 + 0.4 * x / SH_H),
                           (-40, SH_H + 1), keep_out=[_sled_keepout(t)])
    # foot: at local x = SH_H (the platter), spanning local z from the back face to the front.
    # Dec 23 (ADR-026): the foot is the root of the upright's bending, so it is 8 mm thick wherever the sled leaves
    # room (6 mm under the sled), with thick quarter-ellipse gussets either side of the sled and a second pair of
    # gussets running out to the ends of the bolt lugs. The 4 bolts stay clear of every web for the head and key.
    FT = P.base.upright_foot
    z_back, z_front = UPRIGHT_Y0 - fy1, UPRIGHT_Y0 - fy0          # world y -> local z = y0 - y
    lx0, lx1 = UPRIGHT_FOOT_LUGS
    foot = Pos(SH_H - 3, (lx0 + lx1) / 2, (z_back + z_front) / 2) * Box(6, lx1 - lx0, z_front - z_back)
    # the sled's real footprint (+1 mm): the foot stays 6 mm under it and no web grows into it
    sy0, sy1 = -SOFF - SLED_L / 2 - 1.2 - 1.0, -SOFF + SLED_L / 2 + 1.0
    sled_keep = Pos(CD, (sy0 + sy1) / 2, 0) * Box(SLED_W + 2, sy1 - sy0, 200, align=BOT)
    extra = FT.thickness - 6
    foot += (Pos(SH_H - 6 - extra / 2, (lx0 + lx1) / 2, (z_back + z_front) / 2) * Box(extra, lx1 - lx0, z_front - z_back)) - sled_keep

    def gusset(y, thick, reach):
        g = make_face(Polyline((SH_H - 3, t), (SH_H - 3, z_front - 2), *[
            (SH_H - 3 - reach * (1 - math.cos(a)), t + (z_front - 2 - t) * (1 - math.sin(a)))
            for a in [math.radians(k * 15) for k in range(1, 6)]], (SH_H - 3 - reach, t), close=True))
        return Pos(0, y, 0) * extrude(Plane.XZ * g, amount=thick / 2, both=True)

    # inner pair (either side of the sled, where the old 4 mm webs were), thicker and taller
    for y in (fx0 + 2 - FT.inner_gusset / 2 + 3, fx1 - FT.inner_gusset / 2):   # left one sits just outboard of the sled end
        foot += gusset(y, FT.inner_gusset, FT.inner_reach) - sled_keep
    # round the lug corners in plan so the whole foot stays on the platter
    plan = Plane.YZ * Pos((lx0 + lx1) / 2, (z_back + z_front) / 2) * RectangleRounded(lx1 - lx0, z_front - z_back, FT.lug_corner_r)
    foot &= extrude(plan, amount=SH_H + 1)
    # outer webs in the plate's own plane (local z 0..t, i.e. the plate thickness, behind the bolts): from the plate's
    # side edges down and out onto the lugs, a concave quarter-ellipse hypotenuse. They tie the lugs into the plate.
    x_top = SH_H - FT.thickness
    for edge, end in ((fx0 + 4.0, lx0 + 2.0), (fx1 - 4.0, lx1 - 2.0)):
        hgt = FT.outer_reach
        pts = [(x_top + 0.5, end), (x_top + 0.5, edge), (x_top - hgt, edge)]
        pts += [(x_top - hgt * (1 - math.sin(a)), edge + (end - edge) * (1 - math.cos(a))) for a in [math.radians(k * 15) for k in range(1, 6)]]
        foot += extrude(make_face(Polyline(*pts, close=True)), amount=t)
    for x, y in UPRIGHT_FOOT_BOLTS:
        foot -= Pos(SH_H - 3 - extra / 2, x, UPRIGHT_Y0 - y) * Rot(0, 90, 0) * Cylinder(F.m3_clearance / 2, FT.thickness + 0.02)
        # keep a clear column above each bolt for the head and a hex key (no web may grow into it)
        foot -= Pos(SH_H - FT.thickness - 40, x, UPRIGHT_Y0 - y) * Rot(0, 90, 0) * Cylinder(FT.key_clear / 2, 40, align=BOT)
    return part + foot


def _upright_location() -> Location:
    z_s = BASE.feet_height + Z_PLATTER + BASE.platter_thickness + SH_H
    return Location(Plane(origin=(0, UPRIGHT_Y0, z_s), x_dir=(0, 0, -1), z_dir=(0, -1, 0)))


# ---------------- links: straight one-piece torsion boxes (ADR-032) ----------------
# Both links are straight boxes BX.depth deep that print outer face down with no supports: the outer skin lies on the
# bed, walls and spines go up, a thin roof bridges the short bays and the bolt face to the coupler is the roof's top.
# The servo nests in an open well inside the box depth, so the joint adds no offset to the load path.
A = P.arm
LK = P.links
BX = P.links.box
SP = P.spring


def _bars(pairs, width: float):
    from shapely.ops import unary_union
    return unary_union([og.bar(p, q, width) for p, q in pairs])


def _disc(x: float, y: float, r: float):
    from shapely.geometry import Point
    return Point(x, y).buffer(r, quad_segs=48)


def _strip(x0: float, x1: float):
    from shapely.geometry import box
    return box(x0, -300, x1, 300)


def _bolt_circle(x: float):
    r = M.link_bolt_circle / 2
    return [(x + r * math.cos(math.radians(45 + 90 * i)), r * math.sin(math.radians(45 + 90 * i))) for i in range(4)]


def _top_soft(p: Part) -> Part:
    z = p.bounding_box().max.Z
    return p.chamfer(BX.edge_c, None, p.edges().filter_by(lambda e: abs(e.center().Z - z) < 1e-6))


def _soft_prism(outline, height: float) -> Part:
    """Prism with its top rim chamfered BX.edge_c (hands, and no sharp corner in the highest-stressed fibre). Built in on
    the plain prism: fillets here left faces the mesher rejects. The finishing pass adds the first-layer chamfer."""
    p = og.prism(outline, height)
    return p.chamfer(BX.edge_c, None, p.edges().filter_by(lambda e: abs(e.center().Z - height) < 1e-6))


CAVITIES: dict = {}                      # link name -> hollow regions (for the bridge check)


def _hollow(part: Part, region, webs, clamp_x: float, name: str) -> Part:
    """Hollow a box: remove `region` minus the webs (polygons) between skin and roof; the roof thickens to BX.clamp
    under the coupler. Cavity corners are rounded r BX.cavity_r (no sharp notches at the web roots)."""
    z0, z1 = BX.skin, BX.depth - BX.roof
    cav = og.rounded(region.difference(webs), convex=BX.cavity_r)
    CAVITIES[name] = cav
    clamp = Pos(clamp_x, 0, BX.depth - BX.clamp) * Cylinder(BX.clamp_r, BX.clamp, align=BOT)
    for g in getattr(cav, "geoms", [cav]):
        if g.area >= 12:
            part -= og.prism(g, z1 - z0, z0) - clamp
    return part


def ceiling_fill(name: str, clamp_x: float, open_at, through=None) -> list:
    """Sloped (40 deg from flat) ceilings inside a link: [(z0, z1, polygon)] per 0.2 mm layer, to be added to the printed mesh. They slope in
    from the walls until the flat left to bridge is BX.flat_bridge wide, so the hollow prints with no internal support.
    open_at(z) is the area to keep open at that height (wire bore, cable openings). Added as a mesh (tools/build.py)
    because the CAD kernel cannot triangulate this many steps.
    through: area where a channel runs on past the clamp disc, so no slope is hung across it from the disc's open edge."""
    from shapely import maximum_inscribed_circle

    z0, z1, zc, lay = BX.skin, BX.depth - BX.roof, BX.depth - BX.clamp, 0.2
    cav, disc = CAVITIES[name], _disc(clamp_x, 0, BX.clamp_r)

    def void(p, z, top):
        out = []
        for g in getattr(p, "geoms", [p]):
            if g.area < 1:
                continue
            d = max(0.0, maximum_inscribed_circle(g).length - BX.flat_bridge / 2) - BX.ceiling_slope * (top - z)
            out.append(g.buffer(-d, quad_segs=24) if d > 0.05 else g)
        return unary_union(out)

    out = []
    for i in range(round((z1 - z0) / lay)):
        z, m = z0 + i * lay, z0 + (i + 1) * lay
        v = void(cav, m, z1)
        if m <= zc + 1e-6:
            under = cav.intersection(disc if through is None else disc.union(through))
            v = v.difference(cav.intersection(disc).difference(void(under, m, zc)))
        else:
            v = v.union(disc)                     # already solid there: the clamp disc
        f = cav.difference(v).difference(open_at(z))
        if f.area > 0.5:
            out.append((z, m, f))
    return out


def forearm_ceilings() -> list:
    forearm()
    cy0, cy1 = TR.exit_y
    from shapely.geometry import box

    def keep(z):
        r = BX.opening_r if z < BX.depth - BX.clamp - 4 else max(H.wire_bore / 2, BX.opening_r - (z - (BX.depth - BX.clamp - 4)))
        k = _disc(0, 0, r + 0.2)
        return k.union(box(SHELL_END - 6, cy0, SHELL_END + 4, cy1)) if z < LK.thickness + TR.relief + 1 else k
    x0, _, y = _hatch_span()
    return ceiling_fill("forearm", 0.0, keep, through=box(8, y - TR.width / 2, x0 + 12, y + TR.width / 2))


def _box_joint(part: Part, x: float) -> Part:
    """Bolt face to a coupler on top of the box: wire bore that opens as a 45 deg cone into a finger opening in the outer
    skin, and four driver wells. The screw seats bridge in two steps (strip, then square), so they print unsupported."""
    r0, r1, zc = H.wire_bore / 2, BX.opening_r, BX.depth - BX.clamp
    part -= Pos(x, 0, 0) * Cylinder(r0, BX.depth, align=BOT)
    part -= Pos(x, 0, 0) * Cylinder(r1, zc - 4, align=BOT)
    part -= Pos(x, 0, zc - 4) * Cone(r1, r0, r1 - r0, align=BOT)
    c, lay = F.m3_clearance, 0.2
    for px, py in _bolt_circle(x):
        part -= Pos(px, py, 0) * Cylinder(c / 2, BX.depth, align=BOT)
        part -= Pos(px, py, 0) * Cylinder(BX.well_d / 2, zc, align=BOT)
        part -= Pos(px, py, zc) * (Cylinder(BX.well_d / 2, lay, align=BOT) & Box(20, c, lay, align=BOT))
        part -= Pos(px, py, zc) * Box(c, c, 2 * lay, align=BOT)
    return part


# ---------------- upper arm (with elbow module) ----------------
# Frame = elbow module frame = print frame: z 0 is the outer face (world -y side) on the bed, the elbow tower and servo
# point up (world +y), x runs from the elbow axis (0) to the shoulder axis (A.upper_arm).
UA_BOX_X0 = SLED_ENV[1] + 0.6           # bulkhead: the closed box runs from here round the shoulder


def _upper_arm_depth(x: float) -> float:
    """Upper arm: tip at the elbow (x = 0), moment root at the shoulder (x = upper_arm)."""
    return og.moment_depth(A.upper_arm - x, A.upper_arm, BX.upper_root, BX.upper_tip, tip_moment=0.45)


def _upper_arm_centre(x: float) -> float:
    return -SOFF * max(0.0, 1 - (x - CD) / (A.upper_arm - CD)) if x > CD else -SOFF


def upper_arm_outline():
    x0, x1, y0, y1 = SLED_ENV
    well = Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0 + 2, y1 - y0 + 2)
    raw = [Circle(M.tower_od / 2 + 4), well, guard_lobes(), og.beam_outline(CD, A.upper_arm, _upper_arm_depth, _upper_arm_centre),
           Pos(A.upper_arm, 0) * Circle(28)]
    return og.rounded(unary_union([og.poly(f) for f in raw]), concave=14, convex=4)


def _eyelet_z() -> float:
    """Height of the spring cord hole in the upper arm frame (negative: outside the outer face)."""
    return SP.mast_y - (UPRIGHT_Y0 - Z_COUPLER_TOP - BX.depth)


def _eyelet_screws():
    x = A.upper_arm - SP.arm_eyelet
    return [(x, SP.eyelet.screw_y), (x, -SP.eyelet.screw_y)]


def upper_arm() -> Part:
    """One-piece straight box beam. From the shoulder clamp ring two spines run through the four bolt wells and the
    eyelet bosses to the corners of the servo well, whose deep side walls carry on to the flared root of the elbow
    tower: every load path is a closed cell or a wall in line with the load. Cables run between the spines."""
    t, h, w = LK.skin, BX.depth, BX.wall
    outline = upper_arm_outline()
    inner = outline.buffer(-w)
    xs, xb = A.upper_arm, UA_BOX_X0
    solid = _soft_prism(outline, h)                                                              # the closed box
    solid += _soft_prism(outline, h + BX.well_lip) - Pos(xb, 0, 0) * Box(300, 300, 60, align=(Align.MIN, Align.CENTER, Align.MIN))
    # servo well: open above the module plate; its side walls ramp down where they meet the tower, plain plate in front
    solid -= og.prism(og.rounded(inner.intersection(_strip(-300, xb)), convex=2.0), 60, t)
    hi = h + BX.well_lip
    fade = Plane.XZ * make_face(Polyline((-90, t), (6, t), (24, hi), (24, 90), (-90, 90), close=True))
    solid -= extrude(fade, amount=200, both=True)
    part = module_features(solid, cable_window=False)
    # flared tower root: spreads the bearing reaction into the plate and the walls
    flare = Pos(0, 0, t) * Cone(BX.tower_flare_r, M.tower_od / 2, BX.tower_flare_h, align=BOT)
    flare -= Pos(0, 0, t) * Cylinder(M.tower_od / 2 - 1, BX.tower_flare_h, align=BOT)
    part += flare - Pos(SLED_ENV[0] - 2.4, 0, t) * Box(30, 100, 60, align=(Align.MIN, Align.CENTER, Align.MIN))   # sled travel
    part -= Pos(21, 0, t + 2) * Box(20, 10, 10, align=BOT)                                       # tower cable window (W4)
    # box interior
    (ex, ey), _ = _eyelet_screws()
    c = _bolt_circle(xs)
    near = [(px, py) for px, py in c if px < xs]
    far = [(px, py) for px, py in c if px > xs]
    pairs = []
    for s in (1, -1):
        corner = (xb, _upper_arm_centre(xb) + s * (_upper_arm_depth(xb) / 2 + 1))
        nw = next(q for q in near if q[1] * s > 0)
        fw = next(q for q in far if q[1] * s > 0)
        k = 27.0 / 18.0
        pairs += [((xb, -SOFF + s * 9.0), (ex, s * ey)), (corner, (ex, s * ey)), ((ex, s * ey), nw), (nw, (xs + (nw[0] - xs) * k, nw[1] * k)),
                  (fw, (xs + (fw[0] - xs) * k, fw[1] * k)),
                  ((ex, s * ey), (ex + 6, s * 27)), ((ex, s * ey), (ex - 14, s * 34 - 6))]
    webs = _bars(pairs, BX.rib)
    for px, py in c:
        webs = webs.union(_disc(px, py, BX.well_d / 2 + BX.rib))
    for px, py in _eyelet_screws():
        webs = webs.union(_disc(px, py, F.m3_insert_hole / 2 + 2.4))
    webs = webs.union(_disc(xs, 0, BX.opening_r + BX.rib).intersection(_strip(xs + 2, 300)))
    region = inner.intersection(_strip(xb + w, 300))
    part = _hollow(part, region, webs, xs, "upper_arm")
    part = _box_joint(part, xs)
    for px, py in _eyelet_screws():
        part -= Pos(px, py, 0) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
    # window under the servo: both plugs go in from outside; its slot runs through the bulkhead into the cable corridor
    part -= Pos(CD, -SOFF, 0) * extrude(RectangleRounded(SLED_W - 10, 2 * BOLT_DY - 12, 5), amount=t)
    part -= Pos((CD + xb + w) / 2 + 5, -SOFF, 0) * extrude(RectangleRounded(xb + w - CD + 10, BX.cable_slot[0], 1.5), amount=BX.cable_slot[1])
    # guard post feet flare above the well lip
    for px, py in _guard_posts():
        part -= Pos(px, py, t) * Cylinder(6.2, 40, align=BOT) - Cylinder(M.tower_od / 2, 60, align=BOT)
    # zip-tie slots beside the shoulder opening
    for sy in (-1, 1):
        part -= Pos(xs - 20.5, sy * 3.2, 0) * Box(4.0, 2.0, BX.skin, align=BOT)
    return part


def upper_arm_eyelet() -> Part:
    """Spring cord post: a separate bollard on the outer face over the spine bosses (2 x M3 x 10 into inserts).
    Frame: z 0 is the mounting face, +z away from the arm. A groove-free 3 mm hole takes the knotted cord."""
    e = SP.eyelet
    ln = 2 * e.screw_y + 2 * e.screw_r
    base = og.plate(og.smooth(Rot(0, 0, 90) * SlotCenterToCenter(2 * e.screw_y, 2 * e.screw_r) + Circle(e.root_r), concave=6, convex=0), e.flange)
    z = -_eyelet_z()
    part = base + Pos(0, 0, e.flange) * Cone(e.root_r, e.tip_r, z + e.above_hole - e.flange, align=BOT)
    part -= Pos(0, 0, z) * Rot(0, 90, 0) * Cylinder(1.6, 40)
    for y in (-e.screw_y, e.screw_y):
        part -= Pos(0, y, 0) * Cylinder(F.m3_clearance / 2, e.flange, align=BOT)
        part -= Pos(0, y, e.flange) * Cylinder(3.2, 20, align=BOT)
    assert ln < 60
    return part


def _upper_arm_location(shoulder_out: Location) -> Location:
    o = shoulder_out.position
    return Location(Plane(origin=(o.X, o.Y - BX.depth, o.Z + A.upper_arm), x_dir=(0, 0, -1), z_dir=(0, 1, 0)))


# ---------------- forearm (with wrist-pitch servo well) ----------------
# Frame = print frame: z 0 is the outer face (world +y side) on the bed; the root bolt face and the wrist servo's spline
# point up (world -y, back toward the pan centre line). x runs from the elbow axis to the wrist-pitch axis.
def _forearm_depth(x: float) -> float:
    """Forearm: moment root at the elbow (x = 0), tip load from the wrist and gripper at x = forearm."""
    return og.moment_depth(x, A.forearm, BX.fore_root, BX.fore_tip, tip_moment=0.35)


def _forearm_centre(x: float) -> float:
    return -SOFF * (x / A.forearm) ** 2


TR = LK.trough                          # ADR-036: lay-in wire channel
CRADLE = (A.forearm - (SW + T.slip_fit) / 2 - 3, A.forearm + (SW + T.slip_fit) / 2 + 3,
          -SOFF - (SL + T.slip_fit) / 2 - 3, -SOFF + (SL + T.slip_fit) / 2 + 3)
SHELL_END = CRADLE[0]                    # the closed box runs from the root to the servo well


def forearm_outline():
    x0, x1, y0, y1 = CRADLE
    raw = [Circle(28), og.beam_outline(0, A.forearm, _forearm_depth, _forearm_centre),
           Pos((x0 + x1) / 2, (y0 + y1) / 2 - DSH) * Rectangle(x1 - x0 + 0.8, y1 - y0 + 0.8)]
    return og.rounded(unary_union([og.poly(f) for f in raw]), concave=16, convex=4)


def _hatch_span():
    x0, x1 = BX.hatch_x
    return x0, x1, _forearm_centre((x0 + x1) / 2)


def _hatch_screws():
    """Cover posts, all outside the wire channel: behind the elbow bore, one in each side truss, one beside the wrist bay."""
    x0, x1, y = _hatch_span()
    k = TR.width / 2 + BX.rib + TR.post_r - 0.6
    xm = (x0 + x1) / 2
    return [(-16.4, 0.0), (xm, y + k), (xm, y - k), (103.0, 5.2)]


def _servo_screws_xy():
    return [(A.forearm + sx * hx, hy - DSH - SOFF) for hx, hy in SS.screw_holes for sx in (-1, 1)]


def _trough_slot():
    """Opening in the outer skin, elbow bore to wrist bay (polygon). The lay-in path for wires and plugs."""
    from shapely.geometry import Polygon
    x0, x1, y = _hatch_span()
    s, r = TR.slot / 2, TR.root_slot / 2
    e0, e1 = TR.exit_y
    p = Polygon([(0, r), (16, r - 0.8), (x0, y + s), (x1, y + s), (SHELL_END, e1), (SHELL_END + 3, e1), (SHELL_END + 3, e0), (SHELL_END - 3, e0),
                 (x1, y - s), (x0, y - s), (16, -r), (0, -r)])
    return og.rounded(p.union(_disc(0, 0, BX.opening_r)), concave=3, convex=1.0)


def _bay_window():
    """Hole through the servo floor under the two plugs, clear of the four screw bosses."""
    from shapely.geometry import box
    hw, y0, y1 = TR.window
    w = box(A.forearm - hw, y0, A.forearm + hw, y1)
    for x, y in _servo_screws_xy():
        w = w.difference(_disc(x, y, LK.servo_screw.boss_r))
    return og.rounded(w, concave=1.0, convex=2.0)


def _wire_gate(x0: float, x1: float, ys, edge: float, out: int) -> Part:
    """Doorway for wires under the servo's rim: LK.thickness high, haunched corners (no support), and a 45 deg relief on
    the lintel at x = edge so no square corner bears on the wire."""
    y0, y1 = ys
    t, k, r = LK.thickness, TR.haunch, TR.relief
    prof = Plane.YZ * make_face(Polyline((y0, -1), (y1, -1), (y1, t - k), (y1 - k, t), (y0 + k, t), (y0, t - k), close=True))
    g = Pos(x0, 0, 0) * extrude(prof, amount=x1 - x0)
    tri = Plane.XZ * make_face(Polyline((edge + out * 0.2, t - 0.2), (edge + out * 0.2, t + r + 0.2), (edge - out * r, t), (edge - out * r, t - 0.2), close=True))
    return g + Pos(0, (y0 + y1) / 2, 0) * extrude(tri, amount=(y1 - y0) / 2 - k, both=True)


def forearm() -> Part:
    """One-piece straight box: two closed side cells run from the root bolt wells to the servo well; the corridor
    between their spines holds the wrist cable and its spare length, reached through a hatch in the outer skin."""
    t, h, w = LK.thickness, BX.depth, BX.wall
    outline = forearm_outline()
    inner = outline.buffer(-w)
    part = _soft_prism(outline, h)
    part = part.chamfer(0.4, None, part.edges().filter_by(lambda e: abs(e.center().Z) < 1e-6))      # first layer
    x0, x1, _, _ = CRADLE
    hx0, hx1, hy = _hatch_span()
    c = _bolt_circle(0)
    pairs = []
    off = TR.width / 2 + BX.rib / 2
    for s in (1, -1):
        nw = next(q for q in c if q[0] > 0 and q[1] * s > 0)
        bw = next(q for q in c if q[0] < 0 and q[1] * s > 0)
        k = 27.0 / 18.0
        a, b = (hx0 + 2, hy + s * off), (hx1 - 2, hy + s * off)
        end = (SHELL_END + 1, -SOFF + (11.0 if s > 0 else -18.5))     # wide enough for a servo plug at the bay
        wall = lambda x, s=s: (x, _forearm_centre(x) + s * (_forearm_depth(x) / 2 + 1))
        m = ((a[0] + b[0]) / 2, a[1])
        pairs += [(nw, (nw[0] * k, nw[1] * k)), (bw, (bw[0] * k, bw[1] * k)), (nw, a), (a, b), (b, end),
                  (a, wall((a[0] + m[0]) / 2)), (wall((a[0] + m[0]) / 2), m), (m, wall((m[0] + b[0]) / 2)), (wall((m[0] + b[0]) / 2), b)]
    webs = _bars(pairs, BX.rib)
    for px, py in c:
        webs = webs.union(_disc(px, py, BX.well_d / 2 + BX.rib))
    webs = webs.union(_disc(0, 0, BX.opening_r + BX.rib).intersection(_strip(-300, -2)))
    region = inner.intersection(_strip(-300, SHELL_END))
    part = _hollow(part, region, webs, 0, "forearm")
    # cover posts, outside the wire channel; the outer skin is open along the channel
    for px, py in _hatch_screws():
        part += Pos(px, py, 0) * Cylinder(TR.post_r, TR.post_h, align=BOT)
        part -= Pos(px, py, 0) * Cylinder(F.m2_tap / 2, 8, align=BOT)
    part -= og.prism(_trough_slot(), BX.skin + 1, -1)
    part = _box_joint(part, 0)
    # servo well: 6 mm floor, walls to the old cradle height
    cy, lw = -SOFF - DSH, SS.length + T.slip_fit
    part += Pos(A.forearm, cy, h - 2) * _top_soft(extrude(RectangleRounded(x1 - x0, lw + 6, 4), amount=t + 20 - h + 2))
    for dy in (-lw / 4, lw / 4):                                                              # zip-tie slots, above the box
        part -= Pos(A.forearm, cy + dy, h + 2) * Box(60, 4, 2.5, align=BOT)
    part -= Pos(A.forearm, -SOFF, t) * servo_pocket(60)
    part -= Pos(A.forearm, -SOFF, t) * servo_seat_cuts(t)
    part -= og.prism(_bay_window(), t + 1, -1)                                                 # plugs go in from outside
    part -= _wire_gate(SHELL_END - 6, A.forearm - TR.window[0] + 1, TR.exit_y, SHELL_END, -1)
    part -= _wire_gate(A.forearm + TR.window[0] - 1, CRADLE[1] + 2, TR.tip_y, CRADLE[1] + 0.4, 1)    # wrist lead leaves at the tip
    return part


def _cover_outline():
    from shapely.geometry import box
    hw, y0, y1 = TR.window
    p = _trough_slot().buffer(2.0).union(_disc(0, 0, BX.opening_r + 1.6))
    p = p.union(box(SHELL_END - 6, TR.exit_y[0] - 2, A.forearm + hw + 1.5, y1 + 2)).union(box(A.forearm, TR.tip_y[0] - 2.4, CRADLE[1] - 0.6, TR.tip_y[1] + 2.4))
    for x, y in _hatch_screws():
        p = p.union(_disc(x, y, TR.tab_r))
    for x, y in _bolt_circle(0):                                 # keep the elbow bolts' driver wells open
        p = p.difference(_disc(x, y, BX.well_d / 2 + 0.3))
    return og.rounded(p, concave=3.0, convex=1.2).intersection(forearm_outline().buffer(-0.8))


def forearm_hatch() -> Part:
    """Cover over the whole wire channel (4 x M2 x 8 self-tapping). z = 0 is the forearm's outer face, the cover stands
    toward -z: a flat plate and a raised blister over the wrist servo's plugs. Prints inner face down, no support."""
    from shapely.geometry import box
    hw, y0, y1 = TR.window
    t, d = BX.hatch_t, TR.bulge
    c = Pos(0, 0, -t) * og.prism(_cover_outline(), t)
    bx0, bx1 = SHELL_END - 7, CRADLE[1] - 1.0                    # blister runs out open at the tip for the wrist lead
    by0, by1 = TR.exit_y[0] + 0.4, y1 - 0.8

    def frustum(g, z0, z1):                                      # 45 deg sides, open tip
        k = z1 - z0
        x0, x1, ya, yb = g
        lo = Pos((x0 + x1) / 2, (ya + yb) / 2, 0) * Rectangle(x1 - x0, yb - ya)
        hi = Pos((x0 + k + x1) / 2, (ya + yb) / 2, k) * Rectangle(x1 - x0 - k, yb - ya - 2 * k)
        return Pos(0, 0, -z0) * Pos(0, 0, 0) * (Rot(180, 0, 0) * Pos(0, -(ya + yb), 0) * loft([lo, hi]))
    w = 1.2
    cut_y = (TR.tip_y[0], TR.tip_y[1])
    main = (bx0, A.forearm + hw + 1.0, by0, by1)
    mouth = (A.forearm, bx1, cut_y[0], cut_y[1])
    c += (frustum((main[0] - w, main[1] + w, main[2] - w, main[3] + w), 0.0, d + t)
          + frustum((mouth[0], mouth[1], mouth[2] - w, mouth[3] + w), 0.0, d + t)) & (Pos(0, 0, -20) * og.prism(_cover_outline().union(box(*[main[0] - w, main[2] - w, main[1] + w, main[3] + w])), 20))
    c -= frustum(main, -0.01, d) + frustum((mouth[0], mouth[1] + 2, mouth[2], mouth[3]), -0.01, d)
    for px, py in _hatch_screws():
        c -= Pos(px, py, -t - 1) * Cylinder(1.2, t + 2, align=BOT)
    return c


def _forearm_location(elbow_out: Location) -> Location:
    o = elbow_out.position
    return Location(Plane(origin=(o.X, o.Y + BX.depth, o.Z), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))


# wrist bracket and gripper: cad/gripper.py (ADR-030)
HORN = P.horn
GR = P.gripper


# ---------------- spring mast (zero-length shoulder counterbalance, ADR-013) ----------------
def mast_height() -> float:
    return SH_H + P.spring.anchor_above_axis + 2.0             # the rounded mouth is the zero-length point


def _mast_foot_plan():
    """Stadium footprint of the mast foot (ADR-028): round ends, so it lands on the platter lobe with an even margin."""
    sp = P.spring
    return SlotCenterToCenter(sp.foot.length - sp.mast_thickness, sp.mast_thickness)


def _mast_profile():
    sp = P.spring
    hgt = mast_height()

    def depth(z):
        return og.moment_depth(z, hgt, sp.mast_root_depth, sp.mast_tip_depth, tip_moment=0.3)

    col = og.beam_outline(0, hgt, depth)                      # built along x, turned upright below
    return og.smooth(Rot(0, 0, 90) * col + Pos(0, sp.foot.height / 2) * Rectangle(sp.foot.length, sp.foot.height),
                     concave=12, convex=3)


def spring_mast() -> Part:
    """Cantilever from the platter: profile deepens toward the root (moment), hollow for the extension spring.
    The cord leaves through a rounded guide 'anchor_above_axis' above the shoulder axis: the zero-length anchor.
    ADR-028: stadium foot fully on the platter lobe, 2 M3 from below at the foot ends, an outboard slot so the
    spring can be hooked and pinned, closed by a bolt-on porthole cover (no fingers near a stretched spring).
    Local frame: platter top at z = 0, centre plane y = 0, x along the arm's swing plane; -y faces outboard."""
    sp, SL = P.spring, P.spring.slot
    hgt = mast_height()
    mast = extrude(Plane.XZ * _mast_profile(), amount=sp.mast_thickness / 2, both=True)
    plan = extrude(_mast_foot_plan(), amount=sp.foot.height + 4) + Pos(0, 0, sp.foot.height + 4) * Box(200, 200, 300, align=BOT)
    mast &= plan
    r = sp.bore_d / 2
    bore = Circle(r) + make_face(Polyline((-r * 0.707, r * 0.707), (0, r * 1.414), (r * 0.707, r * 0.707), close=True))
    bore &= Pos(0, -10 + (sp.mast_thickness / 2 - 2)) * Rectangle(40, 20)    # teardrop clipped: 2 mm wall
    mast -= Pos(0, 0, 1) * extrude(bore, amount=hgt - 1 - sp.bore_top_gap)  # ADR-028: bore runs to 4.5 below the mouth
    mast -= Pos(0, 0, hgt - sp.bore_top_gap - 1) * Cylinder(2.0, 8, align=BOT)   # cord guide
    mast -= Pos(0, 0, hgt - 1.5) * Cone(2.0, 3.5, 1.6, align=BOT)            # rounded mouth
    # outboard loading slot: the spring goes in sideways, its bottom loop drops to the pins (closed ring below the slot)
    mast -= Pos(0, -sp.mast_thickness / 4 - 1, SL.z0) * Box(SL.width, sp.mast_thickness / 2 + 2, hgt - SL.top_block - SL.z0, align=BOT)
    for z in sp.pin_heights:
        mast -= Pos(0, 0, z) * Rot(90, 0, 0) * Cylinder(F.m3_clearance / 2, 40)
    for x in MAST_SCREWS_X:
        mast -= Pos(x, 0, 0) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
    for x, z in _mast_cover_screws():
        mast -= Pos(x, -sp.mast_thickness / 2, z) * Rot(-90, 0, 0) * Cylinder(F.m2_tap / 2, SL.screw_depth, align=BOT)
    return mast


def _mast_cover_screws():
    SL = P.spring.slot
    xs = SL.width / 2 + 2.8
    return [(-xs, SL.z0 + 3), (xs, SL.z0 + 3), (-xs, mast_height() - 4.5), (xs, mast_height() - 4.5)]


def spring_cover() -> Part:
    """ADR-028: 2 mm porthole cover over the mast's spring slot, 4 x M2 x 8. Portholes show the spring working.
    Same local frame as spring_mast(); the cover sits on the outboard (-y) face."""
    sp, SL = P.spring, P.spring.slot
    hgt = mast_height()
    face = og.offset(_mast_profile(), -SL.cover_inset) & Pos(0, (SL.cover_z0 + hgt - 1) / 2) * Rectangle(200, hgt - 1 - SL.cover_z0)
    face = og.smooth(face, 0, 3)
    c = Pos(0, -sp.mast_thickness / 2 - SL.cover / 2, 0) * extrude(Plane.XZ * face, amount=SL.cover / 2, both=True)
    for z in SL.portholes:
        c -= Pos(0, 0, z) * Rot(90, 0, 0) * Cylinder(SL.porthole_d / 2, 40)
    for x, z in _mast_cover_screws():
        c -= Pos(x, 0, z) * Rot(90, 0, 0) * Cylinder(1.2, 40)
    return c


# ---------------- assembly ----------------
def assembly(gripper_open: float = 50.0) -> dict[str, Part]:
    parts: dict[str, Part] = {}

    def module_stack(prefix: str, loc: Location):
        parts[f"{prefix}_bearing"] = loc * Pos(0, 0, Z_BEARING_TOP - B6.width) * bearing(B6)
        parts[f"{prefix}_hub"] = loc * Pos(0, 0, Z_BEARING_TOP - H.axle_length) * hub()
        parts[f"{prefix}_retainer"] = loc * Pos(0, 0, Z_RETAINER) * axle_retainer(RET_REACH)
        parts[f"{prefix}_wheel80"] = loc * Pos(0, 0, Z_GEAR) * wheel80()
        parts[f"{prefix}_sled"] = loc * Pos(CD, -SOFF, M.plate_thickness) * servo_sled()
        parts[f"{prefix}_servo"] = loc * Pos(CD, -SOFF, Z_SERVO) * sts3215()
        parts[f"{prefix}_pinion40"] = loc * Pos(CD, 0, Z_GEAR) * pinion40()
        parts[f"{prefix}_rexshaft"] = loc * Pos(CD, 0, Z_SHAFT_SEAT) * rexshaft(SHAFT_LEN)

    # base
    base_loc = Location((0, 0, BASE.feet_height))
    parts["base_housing"] = base_loc * base_housing()
    module_stack("base", base_loc)
    parts["base_coupler"] = base_loc * Pos(0, 0, Z_COUPLER_BOT) * coupler(BASE_TUBE)
    parts["base_deck"] = base_loc * Pos(0, 0, Z_DECK) * base_deck()
    parts["pan_stop"] = base_loc * Pos(0, 0, Z_DECK) * pan_stop()
    parts["platter"] = base_loc * Pos(0, 0, Z_PLATTER) * platter()
    # rear electronics pod (ADR-017)
    z_lid_top = Z_DECK + P.pod.lid.thickness
    parts["pod_lid"] = base_loc * Pos(0, 0, Z_DECK) * pod.pod_lid()
    parts["pod_crown"] = base_loc * Pos(0, 0, Z_DECK) * pod.pod_crown()
    parts["pod_duct"] = base_loc * Pos(0, 0, Z_DECK) * pod.pod_duct()
    parts["pod_fan"] = base_loc * Pos(0, 0, Z_DECK) * pod.fan()
    parts["pod_pi_stack"] = base_loc * pod.pi_stack()
    parts["pod_battery"] = base_loc * pod.battery()
    parts["pod_buck"] = base_loc * pod.buck()
    parts["pod_inlet"] = base_loc * pod.inlet()
    parts["pod_estop"] = base_loc * pod.estop(z_lid_top)
    parts["base_ina219_a"] = base_loc * pod.ina219(-1)
    parts["base_ina219_b"] = base_loc * pod.ina219(1)
    parts["base_servo_board"] = base_loc * pod.servo_board()
    for i, (x, y) in enumerate(pod.foot_positions()):
        parts[f"base_foot_{i + 1}"] = base_loc * Pos(x, y, -BASE.feet_height) * og.foot(BASE.feet_height)

    # shoulder
    up = _upright_location()
    parts["shoulder_upright"] = up * shoulder_upright()
    module_stack("shoulder", up)
    parts["shoulder_coupler"] = up * Pos(0, 0, Z_COUPLER_BOT) * coupler()
    parts["shoulder_guard"] = up * gear_guard()
    parts["shoulder_guard_lid"] = up * gear_guard_lid()
    parts["shoulder_medallion"] = up * Pos(0, 0, -MED_SPACER) * Rot(180, 0, 0) * medallion(cable_notch=True)
    parts["shoulder_med_spacers"] = up * _med_spacers()
    z_plat = BASE.feet_height + Z_PLATTER + BASE.platter_thickness
    parts["spring_mast"] = Pos(0, P.spring.mast_y, z_plat) * spring_mast()
    parts["spring_cover"] = Pos(0, P.spring.mast_y, z_plat) * spring_cover()
    shoulder_out = up * Location((0, 0, Z_COUPLER_TOP))

    # upper arm + elbow
    ua = _upper_arm_location(shoulder_out)
    parts["upper_arm"] = ua * upper_arm()
    module_stack("elbow", ua)
    parts["elbow_coupler"] = ua * Pos(0, 0, Z_COUPLER_BOT) * coupler()
    parts["elbow_guard"] = ua * gear_guard()
    parts["elbow_guard_lid"] = ua * gear_guard_lid()
    parts["elbow_medallion"] = ua * Pos(0, 0, -MED_SPACER) * Rot(180, 0, 0) * medallion()
    parts["elbow_med_spacers"] = ua * _med_spacers()
    parts["upper_arm_eyelet"] = ua * Pos(A.upper_arm - P.spring.arm_eyelet, 0, 0) * Rot(180, 0, 0) * upper_arm_eyelet()
    elbow_out = ua * Location((0, 0, Z_COUPLER_TOP))

    # forearm + wrist pitch servo
    fa = _forearm_location(elbow_out)
    parts["forearm"] = fa * forearm()
    parts["forearm_hatch"] = fa * forearm_hatch()
    t = LK.thickness
    parts["wrist_pitch_servo"] = fa * Pos(A.forearm, -SOFF, t) * sts3215()
    pitch_horn = fa * Location((A.forearm, 0, t + HORN.face))

    # wrist bracket + roll servo (spline +X in bracket frame)
    parts["wrist_pitch_horn"] = pitch_horn * gp.servo_horn()
    parts["wrist_bracket"] = pitch_horn * gp.wrist_bracket()
    parts["wrist_roll_servo"] = pitch_horn * Location((gp.WB_RIM, 0, gp.WB_ZC)) * Rot(0, 90, 0) * Pos(0, -SOFF, 0) * sts3215()
    roll_horn = pitch_horn * Location((gp.ROLL_FACE, 0, gp.WB_ZC))

    # gripper: frame x forward along the roll axis; build parts in gripper frame then place
    gr = Location(Plane(origin=roll_horn.position, x_dir=(1, 0, 0), z_dir=(0, 0, 1)))
    parts["wrist_roll_horn"] = gr * gp.XP * gp.servo_horn()
    parts["gripper_base"] = gr * gp.gripper_base()
    parts["gripper_servo"] = gr * Pos(gp.X_RIM, -SOFF, 0) * gp.XP * sts3215()
    parts["gripper_horn"] = gr * Pos(gp.X_HORN, 0, 0) * gp.XP * gp.servo_horn()
    parts["gripper_deck"] = gr * gp.gripper_deck()
    parts["gripper_pinion"] = gr * Rot(gp.mesh_angle(gripper_open / 2), 0, 0) * Pos(gp.X_HORN, 0, 0) * gp.XP * gp.gripper_pinion()
    parts["gripper_cover"] = gr * gp.gripper_cover()
    for name, part in gp.jaw_parts(gripper_open).items():
        parts[name] = gr * part
    return parts


# ---------------- kinematics for the viewer and the simulator ----------------
LINKS = {   # which assembly parts ride on which link (parent order: base > pan > upper > fore > wrist > hand > rack)
    "base": ["base_housing", "base_bearing", "base_sled", "base_servo", "base_deck", "pod_lid", "pod_crown", "pod_duct", "pod_fan", "pod_pi_stack",
             "pod_battery", "pod_buck", "pod_inlet", "pod_estop", "base_ina219_a", "base_ina219_b", "base_servo_board",
             "base_rexshaft", "pan_stop",
             *[f"base_foot_{i + 1}" for i in range(6)]],
    "pan": ["base_hub", "base_wheel80", "base_coupler", "platter", "shoulder_upright", "shoulder_bearing",
            "shoulder_sled", "shoulder_servo", "shoulder_guard", "shoulder_medallion", "spring_mast", "shoulder_rexshaft",
            "base_retainer", "spring_cover", "shoulder_med_spacers", "shoulder_guard_lid"],
    "upper": ["shoulder_hub", "shoulder_wheel80", "shoulder_coupler", "upper_arm", "upper_arm_eyelet", "elbow_bearing",
              "elbow_sled", "elbow_servo", "elbow_guard", "elbow_medallion", "elbow_rexshaft",
              "shoulder_retainer", "elbow_med_spacers", "elbow_guard_lid"],
    "fore": ["elbow_hub", "elbow_wheel80", "elbow_coupler", "elbow_retainer", "forearm", "forearm_hatch", "wrist_pitch_servo"],
    "wrist": ["wrist_pitch_horn", "wrist_bracket", "wrist_roll_servo"],
    "hand": ["wrist_roll_horn", "gripper_base", "gripper_servo", "gripper_horn", "gripper_deck", "gripper_pinion", "gripper_cover"],
    "rack": ["gripper_rack_a", "gripper_finger_a"],
    "rack_b": ["gripper_rack_b", "gripper_finger_b"],      # moves opposite to "rack" (ADR-030)
}
PINIONS = {"base_pinion40": ("base", "base_pan"), "shoulder_pinion40": ("pan", "shoulder"),
           "elbow_pinion40": ("upper", "elbow")}       # pinion part: (link it rides on, joint it drives)


def kinematics() -> dict:
    """World-frame pivots and axes at the zero pose (gripper open 50 mm), matching assembly()."""
    def pt(loc):
        v = loc.position
        return (v.X, v.Y, v.Z)

    def axis(loc):
        a, b = loc.position, (loc * Location((0, 0, 1))).position
        return (b.X - a.X, b.Y - a.Y, b.Z - a.Z)

    base_loc = Location((0, 0, BASE.feet_height))
    up = _upright_location()
    ua = _upper_arm_location(up * Location((0, 0, Z_COUPLER_TOP)))
    fa = _forearm_location(ua * Location((0, 0, Z_COUPLER_TOP)))
    t = LK.thickness
    pitch_horn = fa * Location((A.forearm, 0, t + HORN.face))
    roll_horn = pitch_horn * Location((gp.ROLL_FACE, 0, gp.WB_ZC))
    gr = Location(Plane(origin=roll_horn.position, x_dir=(1, 0, 0), z_dir=(0, 0, 1)))
    z_plat = BASE.feet_height + Z_PLATTER + BASE.platter_thickness
    tip = gr * Location((gp.X_TIP, 0, 0))
    gy = (gr * Location((0, 1, 0))).position - gr.position
    return {
        "joints": {
            "base_pan": ("pan", pt(base_loc), axis(base_loc)),
            "shoulder": ("upper", pt(up), axis(up)),
            "elbow": ("fore", pt(ua), axis(fa)),   # module faces +y (ADR-032): keep the software sign (world -y)
            "wrist_pitch": ("wrist", pt(pitch_horn), axis(fa)),
            "wrist_roll": ("hand", pt(roll_horn), (1.0, 0.0, 0.0)),
        },
        "gripper": ("rack", (gy.X, gy.Y, gy.Z), 50.0),     # prismatic: jaw A direction, zero-pose opening; jaws move opening / 2 each
        "pinions": {name: (link, joint, pt(loc * Location((CD, 0, 0))), axis(fa) if joint == "elbow" else axis(loc))
                    for (name, (link, joint)), loc in zip(PINIONS.items(), (base_loc, up, ua), strict=True)},
        "cord": {"guide": (0.0, P.spring.mast_y, pt(up)[2] + P.spring.anchor_above_axis),
                 "eyelet": pt(ua * Location((A.upper_arm - P.spring.arm_eyelet, 0, _eyelet_z())))},
        "tip": pt(tip),
        "platter_top": z_plat,
    }


def pinion_shim() -> Part:
    """C-shaped setting shim: lay it on the servo case top round the spline boss and shaft head, rest the pinion
    on it, tighten the set screws, slide it out. Its thickness puts the pinion teeth level with the 80T rim.
    One shim serves all three joints."""
    t = Z_GEAR - Z_SERVO - P.servo.shape.out_top
    hole = G.servo_shaft.head_od + 1.0
    s = Cylinder(15, t, align=BOT) - Cylinder(hole / 2, t, align=BOT)
    s -= Pos(8, 0, 0) * Box(16, hole, t, align=BOT)                               # open side slides past the head
    s += Pos(-19, 0, 0) * Box(12, 10, t, align=BOT)                               # finger tab
    return s


def all_parts() -> dict[str, Part]:
    return {
        "base_housing": base_housing(),
        "base_deck": base_deck(),
        "pod_lid": pod.pod_lid(),
        "pod_crown": pod.pod_crown(),
        "pod_duct": pod.pod_duct(),
        "fan_gauge": pod.fan_gauge(),
        **{f"foot_{i + 1}": og.foot(BASE.feet_height) for i in range(6)},   # prints flat face down, peg up
        "base_coupler_tube": coupler(BASE_TUBE),
        "platter": platter(),
        "shoulder_upright": shoulder_upright(),
        "upper_arm": upper_arm(),
        "upper_arm_eyelet": upper_arm_eyelet(),
        "forearm": forearm(),
        "forearm_hatch": forearm_hatch(),
        "joint_coupler_shoulder": coupler(),
        "joint_coupler_elbow": coupler(),
        "hub_base": hub(), "hub_shoulder": hub(), "hub_elbow": hub(),
        "sled_base": servo_sled(), "sled_shoulder": servo_sled(), "sled_elbow": servo_sled(),
        "guard_shoulder": gear_guard(), "guard_elbow": gear_guard(),
        "guard_lid_shoulder": gear_guard_lid(), "guard_lid_elbow": gear_guard_lid(),
        "medallion_shoulder": medallion(cable_notch=True), "medallion_elbow": medallion(),
        "spring_mast": spring_mast(),
        "spring_cover": spring_cover(),
        "pan_stop": pan_stop(),
        "retainer_base": axle_retainer(RET_REACH),
        "retainer_shoulder": axle_retainer(RET_REACH),
        "retainer_elbow": axle_retainer(RET_REACH),
        "medallion_spacers": medallion_spacer_set(),
        "wrist_bracket": gp.wrist_bracket(),
        "gripper_base": gp.gripper_base(),
        "gripper_deck": gp.gripper_deck(),
        "gripper_pinion": gp.gripper_pinion(),
        "gripper_cover": gp.gripper_cover(),
        "gripper_rack_a": gp.gripper_rack(), "gripper_rack_b": gp.gripper_rack(),
        "gripper_finger_a": gp.gripper_finger(), "gripper_finger_b": gp.gripper_finger(),
        "pinion_shim": pinion_shim(),
    }


_ = clamp_ring  # the base, shoulder and elbow use coupler() in place of the test rig's clamp ring
