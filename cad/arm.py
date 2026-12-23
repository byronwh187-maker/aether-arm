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
    make_face,
    mirror,
)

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


def servo_seat_cuts(floor: float, cable: str = "channel") -> Part:
    """Cuts for a floor whose top is the servo's bottom rim (servo frame, floor occupies -floor < z < 0): reliefs for
    the output idler boss and the far-end block, a pocket under the two connectors (a channel toward -X inside the
    floor, or a window through it), and the four PA3.0 x 5 mounting screws counterbored from below."""
    bw, bl, bd, by = SS.block
    cut = Pos(0, SOFF, -SS.idler_boss[1] - 0.5) * Cylinder(SS.idler_boss[0] / 2 + 0.6, SS.idler_boss[1] + 0.5, align=BOT)
    cut += Pos(0, by - DSH, -bd - 0.5) * Box(bw + 1, bl + 1, bd + 0.5, align=BOT)
    yc = SS.connectors_y - DSH - 1.5
    if cable == "window":
        cut += Pos(0, yc, -floor) * Box(2 * P.sled.rim_clear, 12, floor, align=BOT)
    else:
        dep = floor - 1.6
        cut += Pos(0, yc, -dep) * Box(2 * P.sled.rim_clear, 12, dep, align=BOT)
        cut += Pos(-SS.width / 2 - 3, yc, -dep) * Box(SS.width / 2 + 3, 10, dep, align=(Align.MIN, Align.CENTER, Align.MIN))
    sc = P.sled.servo_screw
    for hx, hy in SS.screw_holes:
        for sx in (-1, 1):
            c = Pos(sx * hx, hy - DSH, -floor)
            cut += c * Cylinder(sc.clearance / 2, floor, align=BOT)
            cut += c * Cylinder(sc.head / 2, floor - sc.under_head, align=BOT)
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


# ---------------- upper arm (with elbow module) ----------------
A = P.arm
LK = P.links


def _upper_arm_depth(x: float) -> float:
    """Upper arm: tip at the elbow (x = 0), moment root at the shoulder (x = upper_arm)."""
    return og.moment_depth(A.upper_arm - x, A.upper_arm, 66.0, 50.0, tip_moment=0.45)


def _upper_arm_centre(x: float) -> float:
    return -SOFF * max(0.0, 1 - (x - CD) / (A.upper_arm - CD)) if x > CD else -SOFF


def upper_arm_outline():
    return og.smooth(Circle(M.tower_od / 2 + 4) + _sled_envelope() + guard_lobes()
                     + og.beam_outline(CD, A.upper_arm, _upper_arm_depth, _upper_arm_centre)
                     + Pos(A.upper_arm, 0) * Circle(28), concave=12, convex=4)


SP = P.spring
UA_SHELL_X0 = SLED_ENV[1] + 2          # the upper arm shell runs from the servo sled to past the shoulder boss


def _upper_arm_strip():
    return Pos(UA_SHELL_X0 + 60, 0) * Rectangle(120, 200)


def _ua_screws():
    x = UA_SHELL_X0 + 5
    off = _upper_arm_depth(x) / 2 - LK.shell_skin - 2.4
    c = _upper_arm_centre(x)
    return [(x, c + off), (x, c - off), (A.upper_arm + 21, 0.0)]


def _eyelet_z() -> float:
    """Local z of the spring cord on the upper arm: the mast's centre plane, measured from the plate bottom."""
    return (UPRIGHT_Y0 - Z_COUPLER_TOP) - SP.mast_y


UA_ANCHORS: list = []


def upper_arm() -> Part:
    """Semi-monocoque upper arm: module plate deepening toward the shoulder, edge flange around the joint, a closed
    shell (walls + bolt-on cover) from the servo sled to the shoulder, Warren-truss skin, and the spring eyelet post.
    Cables leave the elbow through a tower window and run inside the shell to the shoulder bore."""
    t, sk, h = LK.skin, LK.shell_skin, LK.shell_height
    outline = upper_arm_outline()
    part = module_features(og.plate(outline, t), cable_window=True)
    part -= Pos(CD, -SOFF, -1) * extrude(RectangleRounded(SLED_W - 10, 2 * BOLT_DY - 12, 5), amount=t + 2)
    tw = og.truss_windows(outline, SLED_ENV[1] + 2, A.upper_arm - 25, bays=1, member=LK.truss_member, chord=7, depth=t)
    if tw is not None:
        part -= tw
    part += og.tapered_rim(outline, LK.rim_width, t, lambda x: min(LK.rim_height * (0.6 + 0.4 * x / A.upper_arm), h - t),
                           (-40, A.upper_arm + 40), keep_out=[_sled_keepout(t)])
    part += extrude((outline - og.offset(outline, -sk)) & _upper_arm_strip(), amount=h)
    for x, y in _ua_screws():
        part += Pos(x, y, t) * Cylinder(3.2, h - t, align=BOT)
        part -= Pos(x, y, h - 8) * Cylinder(F.m2_tap / 2, 8, align=BOT)
    ex, ez = A.upper_arm - SP.arm_eyelet, _eyelet_z()
    # cable tie anchors on solid skin inside the shell, clear of the eyelet post (ADR-018)
    xs = [x for x in range(int(SLED_ENV[1]) + 4, int(A.upper_arm) - 8, 2) if abs(x - ex) > 12]
    part, UA_ANCHORS[:] = og.place_tie_anchors(part, xs, (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0), t, n=2, min_gap=30)
    part += Pos(ex, 0, t) * Cone(6.0, 4.5, ez + 3 - t, align=BOT)
    part -= Pos(ex, 0, ez) * Rot(0, 90, 0) * Cylinder(1.5, 20)                   # cord hole, along the cord
    return _link_holes(part, A.upper_arm)


def upper_arm_cover() -> Part:
    """Closes the upper arm shell (torsion box). Holes for the eyelet post, elbow-side bolt access and 3 x M2."""
    c = og.plate(upper_arm_outline() & _upper_arm_strip(), LK.cover)
    for x, y in _ua_screws():
        c -= Pos(x, y, 0) * Cylinder(1.2, LK.cover, align=BOT)
    c -= Pos(A.upper_arm - SP.arm_eyelet, 0, 0) * Cylinder(6.5, LK.cover, align=BOT)
    for i in range(4):
        loc = Location((A.upper_arm, 0, 0), (0, 0, 45 + 90 * i))
        c -= loc * Pos(M.link_bolt_circle / 2, 0, 0) * Cylinder(3.3, LK.cover, align=BOT)
    return c


def _upper_arm_location(shoulder_out: Location) -> Location:
    o = shoulder_out.position
    return Location(Plane(origin=(o.X, o.Y, o.Z + A.upper_arm), x_dir=(0, 0, -1), z_dir=(0, -1, 0)))


# ---------------- forearm (with wrist-pitch cradle) ----------------
def _forearm_depth(x: float) -> float:
    """Forearm: moment root at the elbow (x = 0), tip load from the wrist and gripper at x = forearm."""
    return og.moment_depth(x, A.forearm, 54.0, 30.0, tip_moment=0.35)


def _forearm_centre(x: float) -> float:
    return -SOFF * (x / A.forearm) ** 2


CRADLE = (A.forearm - (SW + T.slip_fit) / 2 - 3, A.forearm + (SW + T.slip_fit) / 2 + 3,
          -SOFF - (SL + T.slip_fit) / 2 - 3, -SOFF + (SL + T.slip_fit) / 2 + 3)
SHELL_END = CRADLE[0]                    # the shell (and its cover) runs from the root to the cradle
FOREARM_SCREWS = None                    # filled by _forearm_screws()


def forearm_outline():
    x0, x1, y0, y1 = CRADLE
    return og.smooth(Circle(29) + og.beam_outline(0, A.forearm, _forearm_depth, _forearm_centre)  # r29: not tangent to the 54 mm root
                     + Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0, y1 - y0), concave=14, convex=4)


def _forearm_screws():
    xe = SHELL_END - 6
    off = _forearm_depth(xe) / 2 - LK.shell_skin - 2.4          # boss overlaps the wall (no tangent fuse)
    return [(-20.5, 0.0), (xe, _forearm_centre(xe) + off), (xe, _forearm_centre(xe) - off)]


def _shell_strip():
    return Pos((SHELL_END - 60) / 2, 0) * Rectangle(SHELL_END + 60, 200)


def forearm() -> Part:
    """Semi-monocoque: 2.4 mm skin, perimeter wall, Warren-truss frames inside, closed by forearm_cover.
    Solid root boss for the elbow bolts; the wrist-pitch cradle forms the tip. Servo wires run inside."""
    t, sk, h = LK.thickness, LK.shell_skin, LK.shell_height
    outline = forearm_outline()
    x0, x1, _, _ = CRADLE
    part = og.plate(outline, sk)
    part += Cylinder(25, t, align=BOT)                                                   # root boss
    part += extrude(outline & (Pos(x1, 0) * Rectangle(2 * (x1 - x0), 200)), amount=t)       # cradle floor
    wall = outline - og.offset(outline, -sk)
    part += extrude(wall & _shell_strip(), amount=h)
    inner = og.offset(outline, -sk)
    ribs = og.truss_ribs(inner, 26, SHELL_END - 2, bays=2, member=1.8, z0=sk, height=h - sk)
    # cable channel across the tops of the ribs (under the cover), from the elbow bore (y 0) to the cradle (y -SOFF):
    # the ribs keep their lower 60% as shear webs, the wrist cables lie in the channel (ADR-018)
    ch_w, ch_d = SOFF + 10.0, 6.0
    ribs -= Pos((26 + SHELL_END) / 2, -SOFF / 2, h - ch_d) * Box(SHELL_END - 26 + 4, ch_w, ch_d + 1, align=BOT)
    part += ribs
    for x, y in _forearm_screws():
        part += Pos(x, y, sk) * Cylinder(3.2, h - sk, align=BOT)
        part -= Pos(x, y, h - 8) * Cylinder(F.m2_tap / 2, 8, align=BOT)
    part = _link_holes(part, 0)
    part += _cradle(A.forearm, -SOFF, t, 20)
    # servo pocket stays clear; cable passes from the cradle into the shell
    part -= Pos(A.forearm, -SOFF, t) * servo_pocket(60)
    part -= Pos(A.forearm, -SOFF, t) * servo_seat_cuts(t, "channel")
    part -= Pos(SHELL_END, -SOFF, t) * Box(8, 12, 8, align=BOT)
    return part


def forearm_cover() -> Part:
    """Bolt-on cover that closes the forearm shell into a torsion box (3 x M2 self-tapping screws)."""
    c = og.plate(forearm_outline() & _shell_strip(), LK.cover)
    for x, y in _forearm_screws():
        c -= Pos(x, y, 0) * Cylinder(1.2, LK.cover, align=BOT)
    for i in range(4):   # bolt-head access over the elbow bolts
        loc = Location((0, 0, 0), (0, 0, 45 + 90 * i))
        c -= loc * Pos(M.link_bolt_circle / 2, 0, 0) * Cylinder(3.3, LK.cover, align=BOT)
    return c


def _forearm_location(elbow_out: Location) -> Location:
    o = elbow_out.position
    return Location(Plane(origin=(o.X, o.Y, o.Z), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))


# ---------------- wrist bracket (pitch output, holds roll servo) ----------------
HORN = P.horn
WR = P.wrist


def _horn_holes(part: Part, depth: float) -> Part:
    part -= Cylinder(F.m3_clearance / 2, depth, align=BOT)
    for i in range(HORN.bolts):
        loc = Location((0, 0, 0), (0, 0, 45 + 360 / HORN.bolts * i))
        part -= loc * Pos(HORN.bolt_circle / 2, 0, 0) * Cylinder(F.m2_tap / 2 + 0.3, depth, align=BOT)
    return part


def wrist_bracket() -> Part:
    """Bolts to the pitch servo horn (origin, +Z out). Carries the roll servo, spline along +X."""
    t = 5.0
    reach = WR.bracket_reach
    plate = og.plate(og.smooth(Circle(17) + Pos((reach - 6) / 2, -10) * Rectangle(reach + 4, 56), concave=10, convex=5), t)
    plate = _horn_holes(plate, t)
    # roll servo lies on the plate, spline pointing +X; servo height runs x = reach-35 .. reach
    l = SS.length + T.slip_fit
    x_rim = reach - SPLINE_TOP                    # servo's bottom rim plane (spline +X)
    cx = x_rim + SS.far_height / 2
    yb = -SOFF - DSH
    cradle = Pos(cx, yb, t) * (Box(SS.far_height + 1, l + 6, 14, align=BOT) - Box(SS.far_height + 1, l, 14, align=BOT))
    # back wall under the servo's bottom: the factory mounting (4 x PA3.0 x 5) and the seat reliefs
    wall_t = 6.0
    zc = t + SW / 2 + T.slip_fit / 2
    wall = Pos(x_rim - wall_t / 2, yb, t) * Box(wall_t, l + 6, SS.width + 2, align=BOT)
    seat = Location((x_rim, -SOFF, zc)) * Rot(0, 90, 0) * servo_seat_cuts(wall_t, "window")
    return plate + cradle + wall - seat


# ---------------- gripper (single-acting rack and pinion, fixed + moving jaw) ----------------
GR = P.gripper
PIN_Y = 65.0                    # pinion (gripper servo spline) position along the jaw axis
PD = GR.pinion_module * GR.pinion_teeth
X_PIN = 5 + SS.spline_top + 4.5   # pinion hub sits on the horn face (spline top from the datasheet)
X_TEETH = X_PIN + 3             # teeth start after a 3 mm hub disk
RACK_X = (X_TEETH - 0.5, X_TEETH + 6.5)
Z_PITCH = PD / 2


def _finger(x0: float, x1: float, z0: float, z1: float, root_x: float, z_tip: float, grip_y: float, outward: int) -> Part:
    """Gripper finger: depth tapers from its root to the tip on a sqrt curve (cantilever moment), with a 3 mm skin
    on the grip face and Warren-truss pockets behind it (semi-monocoque finger). Grip face at y = grip_y; the
    finger body extends `outward` (+1 or -1) in Y for jaw_width."""
    curve = [(root_x + (x1 - root_x) * k / 8, z0 + (z_tip - z0) * (1 - math.sqrt(1 - k / 8))) for k in range(9)]
    prof = og.smooth(make_face(Polyline((x0, z1), (x1, z1), *reversed(curve), (x0, z0), close=True)), concave=6, convex=3)
    jw = GR.jaw_width
    body = Plane.XZ * extrude(prof, amount=jw)                    # spans y = 0 .. -jw
    skin = 3.0
    bays = max(2, round((x1 - x0) / 24))
    win = og.truss_windows(prof, x0 + 4, x1 - 6, bays=bays, member=3.5, chord=4, depth=jw - skin - 2, z0=0)
    if win is not None:
        body -= Pos(0, -skin, 0) * (Plane.XZ * win)                # pockets open on the outer face
    if outward > 0:
        body = mirror(body, about=Plane.XZ)                         # spans y = 0 .. +jw instead
    return Pos(0, grip_y, 0) * body


def gripper_base() -> Part:
    """Base plate trimmed to its load paths (horn -> servo cradle, rail, fixed jaw) with a Warren-truss web,
    plus the cradle, the rail bar and a tapered fixed jaw."""
    t = GR.plate[2]
    y0, y1 = -55.0, 85.0
    rail_z0 = Z_PITCH + 9.0
    cy = PIN_Y - SOFF
    w, l = SW + T.slip_fit, SL + T.slip_fit
    jaw_top = rail_z0 + 10
    regions = (Circle(20) + Pos(cy, 0) * Rectangle(l + 6, w + 6)
               + Pos((y0 + y1) / 2, (rail_z0 - 5 + jaw_top) / 2) * Rectangle(y1 - y0, jaw_top - rail_z0 + 5)
               + Pos(y0 + GR.jaw_width / 2, (jaw_top - 15) / 2) * Rectangle(GR.jaw_width, jaw_top + 15)
               + og.beam_outline(y0 + GR.jaw_width, cy - l / 2, lambda u: 34.0, lambda u: 4.0))
    outline = og.smooth(regions, concave=10, convex=3)
    web = og.truss_windows(outline, y0 + GR.jaw_width + 3, cy - l / 2 - 5, bays=2, member=LK.truss_member, chord=5, depth=t)
    plate = og.plate(outline, t)
    if web is not None:
        plate -= web
    base = Plane.YZ * plate
    for i in range(HORN.bolts):   # horn bolts through the base plate (horn on the back, at origin)
        a = math.radians(45 + 360 / HORN.bolts * i)
        base -= Pos(0, HORN.bolt_circle / 2 * math.cos(a), HORN.bolt_circle / 2 * math.sin(a)) * Rot(0, 90, 0) * Cylinder(1.3, 20, align=BOT)
    base -= Rot(0, 90, 0) * Cylinder(F.m3_clearance / 2, 20, align=BOT)
    # gripper servo cradle on the front face: spline +X at (y=PIN_Y, z=0); servo length runs along Y
    lc = SS.length + T.slip_fit
    cradle = Pos(t, cy - DSH, 0) * (Box(18, lc + 6, w + 6, align=(Align.MIN, Align.CENTER, Align.CENTER))
                                    - Box(18, lc, w, align=(Align.MIN, Align.CENTER, Align.CENTER)))
    # the servo's bottom rim sits on the plate face: seat reliefs, cable window to the back, 4 x PA3.0 x 5
    base -= Location((t, PIN_Y - SOFF, 0)) * Rot(0, 90, 0) * servo_seat_cuts(t, "window")
    # rail bar above the rack with a T-slot opening downward
    # T-section rail: a slot block around the rack plus a 4 mm top web back to the plate, web cut as a Warren truss
    cx = (RACK_X[0] + RACK_X[1]) / 2
    rail_top = rail_z0 + 10
    rail = Pos(cx, (y0 + y1) / 2, rail_z0) * Box(15, y1 - y0, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
    web_w = cx - 7.5 - t
    web_sk = Pos((y0 + y1) / 2, t + web_w / 2) * Rectangle(y1 - y0, web_w + 2)
    rail += Pos(t, (y0 + y1) / 2, rail_top - 4) * Box(web_w + 1, y1 - y0, 4, align=(Align.MIN, Align.CENTER, Align.MIN))
    swap = Plane(origin=(0, 0, rail_top + 1), x_dir=(0, 1, 0), z_dir=(0, 0, -1))   # sketch u -> world y, v -> world x
    rw = og.truss_windows(web_sk, y0 + GR.jaw_width + 2, y1 - 3, bays=5, member=LK.truss_member, chord=4, depth=4, z0=0)
    if rw is not None:
        rail -= swap * rw
    rail -= Pos(cx, (y0 + y1) / 2, rail_z0) * Box(4.6, y1 - y0, 4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rail -= Pos(cx, (y0 + y1) / 2, rail_z0 + 4) * Box(10.6, y1 - y0, 3.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # fixed jaw at the -Y end, tapered from its root at the rail to the tip
    jaw = _finger(t, GR.jaw_length + RACK_X[1], -15, jaw_top, RACK_X[1] + 4, 4, y0 + GR.jaw_width, -1)
    return base + cradle + rail + jaw


def gripper_rack(length: float = 110.0) -> Part:
    """Moving jaw: rack (teeth down, module 1) + T-tab on top + finger at the -Y end. Frame: rack starts at y = 0."""
    m = GR.pinion_module
    x0, x1 = RACK_X
    body = Pos(x0, 0, Z_PITCH + 1.0) * Box(x1 - x0, length, 8, align=(Align.MIN, Align.MIN, Align.MIN))
    pitch = math.pi * m
    pts = []
    n = int(length // pitch)
    ha, hd = m, 1.25 * m
    tw = math.tan(math.radians(20))
    for i in range(n):
        yc = (i + 0.5) * pitch
        pts += [(yc - pitch / 4 - hd * tw, Z_PITCH + 1.0), (yc - pitch / 4 + ha * tw, Z_PITCH - ha),
                (yc + pitch / 4 - ha * tw, Z_PITCH - ha), (yc + pitch / 4 + hd * tw, Z_PITCH + 1.0)]
    profile = Plane.YZ * make_face(Polyline((0, Z_PITCH + 1.0), *pts, (length, Z_PITCH + 1.0), close=True))
    teeth = Pos(x0, 0, 0) * extrude(profile, amount=x1 - x0)
    cx = (x0 + x1) / 2
    tab = Pos(cx, 0, Z_PITCH + 9.0) * Box(4.0, length, 4.0, align=(Align.CENTER, Align.MIN, Align.MIN))
    tab += Pos(cx, 0, Z_PITCH + 13.0) * Box(10.0, length, 2.7, align=(Align.CENTER, Align.MIN, Align.MIN))
    finger = _finger(x0, x1 + GR.jaw_length, -15, Z_PITCH + 9, x1 + 4, 2, 0.0, +1)
    return body + teeth + tab + finger


def gripper_pinion() -> Part:
    """Module-1 spur pinion with a hub disk that bolts to the gripper servo horn. Axis +X in gripper frame."""
    g = SpurGear(module=GR.pinion_module, tooth_count=GR.pinion_teeth, pressure_angle=20, thickness=6)
    g = Pos(0, 0, 3 + 3) * g                       # teeth z 3..9 (local), hub disk z 0..3
    hubd = Cylinder(HORN.od / 2, 3, align=BOT)
    p = _horn_holes(g + hubd, 9)
    return p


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
    parts["upper_arm_cover"] = ua * Pos(0, 0, LK.shell_height) * upper_arm_cover()
    elbow_out = ua * Location((0, 0, Z_COUPLER_TOP))

    # forearm + wrist pitch servo
    fa = _forearm_location(elbow_out)
    parts["forearm"] = fa * forearm()
    parts["forearm_cover"] = fa * Pos(0, 0, LK.shell_height) * forearm_cover()
    t = LK.thickness
    parts["wrist_pitch_servo"] = fa * Pos(A.forearm, -SOFF, t) * sts3215()
    pitch_horn = fa * Location((A.forearm, 0, t + SPLINE_TOP + 4.5))

    # wrist bracket + roll servo (spline +X in bracket frame)
    parts["wrist_bracket"] = pitch_horn * wrist_bracket()
    roll_servo_loc = pitch_horn * Location((WR.bracket_reach - SPLINE_TOP, 0, 5 + SW / 2 + T.slip_fit / 2)) * Rot(0, 90, 0)
    parts["wrist_roll_servo"] = roll_servo_loc * Pos(0, -SOFF, 0) * sts3215()
    roll_horn = pitch_horn * Location((WR.bracket_reach + 4.5, 0, 5 + SW / 2 + T.slip_fit / 2))

    # gripper: frame x forward along the roll axis; build parts in gripper frame then place
    gr = Location(Plane(origin=roll_horn.position, x_dir=(1, 0, 0), z_dir=(0, 0, 1)))
    parts["gripper_base"] = gr * gripper_base()
    parts["gripper_servo"] = gr * Pos(GR.plate[2], PIN_Y - SOFF, 0) * Rot(0, 90, 0) * sts3215()
    parts["gripper_pinion"] = gr * Location((X_PIN, PIN_Y, 0)) * Rot(0, 90, 0) * gripper_pinion()
    jaw_inner = -55.0 + GR.jaw_width + gripper_open
    parts["gripper_rack"] = gr * Pos(0, jaw_inner, 0) * gripper_rack()
    return parts


# ---------------- kinematics for the viewer and the simulator ----------------
LINKS = {   # which assembly parts ride on which link (parent order: base > pan > upper > fore > wrist > hand > rack)
    "base": ["base_housing", "base_bearing", "base_sled", "base_servo", "base_deck", "pod_lid", "pod_pi_stack",
             "pod_battery", "pod_buck", "pod_inlet", "pod_estop", "base_ina219_a", "base_ina219_b", "base_servo_board",
             "base_rexshaft", "pan_stop",
             *[f"base_foot_{i + 1}" for i in range(6)]],
    "pan": ["base_hub", "base_wheel80", "base_coupler", "platter", "shoulder_upright", "shoulder_bearing",
            "shoulder_sled", "shoulder_servo", "shoulder_guard", "shoulder_medallion", "spring_mast", "shoulder_rexshaft",
            "base_retainer", "spring_cover", "shoulder_med_spacers", "shoulder_guard_lid"],
    "upper": ["shoulder_hub", "shoulder_wheel80", "shoulder_coupler", "upper_arm", "upper_arm_cover", "elbow_bearing",
              "elbow_sled", "elbow_servo", "elbow_guard", "elbow_medallion", "elbow_rexshaft",
              "shoulder_retainer", "elbow_med_spacers", "elbow_guard_lid"],
    "fore": ["elbow_hub", "elbow_wheel80", "elbow_coupler", "elbow_retainer", "forearm", "forearm_cover", "wrist_pitch_servo"],
    "wrist": ["wrist_bracket", "wrist_roll_servo"],
    "hand": ["gripper_base", "gripper_servo", "gripper_pinion"],
    "rack": ["gripper_rack"],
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
    pitch_horn = fa * Location((A.forearm, 0, t + SPLINE_TOP + 4.5))
    roll_horn = pitch_horn * Location((WR.bracket_reach + 4.5, 0, 5 + SW / 2 + T.slip_fit / 2))
    gr = Location(Plane(origin=roll_horn.position, x_dir=(1, 0, 0), z_dir=(0, 0, 1)))
    z_plat = BASE.feet_height + Z_PLATTER + BASE.platter_thickness
    tip = gr * Location((GR.jaw_length + RACK_X[1], -55.0 + GR.jaw_width + 25.0, 0))
    gy = (gr * Location((0, 1, 0))).position - gr.position
    return {
        "joints": {
            "base_pan": ("pan", pt(base_loc), axis(base_loc)),
            "shoulder": ("upper", pt(up), axis(up)),
            "elbow": ("fore", pt(ua), axis(ua)),
            "wrist_pitch": ("wrist", pt(pitch_horn), axis(fa)),
            "wrist_roll": ("hand", pt(roll_horn), (1.0, 0.0, 0.0)),
        },
        "gripper": ("rack", (gy.X, gy.Y, gy.Z), 50.0),     # prismatic: direction, zero-pose opening
        "pinions": {name: (link, joint, pt(loc * Location((CD, 0, 0))), axis(loc))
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
        **{f"foot_{i + 1}": og.foot(BASE.feet_height) for i in range(6)},   # prints flat face down, peg up
        "base_coupler_tube": coupler(BASE_TUBE),
        "platter": platter(),
        "shoulder_upright": shoulder_upright(),
        "upper_arm": upper_arm(),
        "upper_arm_cover": upper_arm_cover(),
        "forearm": forearm(),
        "forearm_cover": forearm_cover(),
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
        "wrist_bracket": wrist_bracket(),
        "gripper_base": gripper_base(),
        "gripper_rack": gripper_rack(),
        "gripper_pinion": gripper_pinion(),
        "pinion_shim": pinion_shim(),
    }


_ = clamp_ring  # the base, shoulder and elbow use coupler() in place of the test rig's clamp ring
