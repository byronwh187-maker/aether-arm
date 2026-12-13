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
from build123d import Align, Box, Cylinder, Location, Part, Plane, Polyline, Pos, Rot, extrude, make_face

from .params import P
from .rig import clamp_ring, hub, servo_sled
from .vitamins import bearing, pinion40, sts3215, wheel80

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
Z_GEAR_TOP = Z_GEAR + G.thickness_estimate
Z_COUPLER_TOP = Z_GEAR_TOP + M.coupler_thickness
CD = G.center_distance
SLED_W = SW + T.slip_fit + 2 * P.test_rig.sled_wall
SLED_L = SL + T.slip_fit + 2 * P.test_rig.sled_wall
BOLT_DY = SLED_L / 2 - 7


def _slot(length, width, depth):
    from build123d import SlotCenterToCenter
    return extrude(SlotCenterToCenter(length - width, width), amount=depth)


def module_features(plate: Part) -> Part:
    """Add tower, bearing pocket, wire bore and sled slots to a plate whose bottom face is z = 0."""
    t = M.plate_thickness
    tower = Pos(0, 0, t) * Cylinder(M.tower_od / 2, Z_BEARING_TOP - t, align=BOT)
    part = plate + tower
    part -= Pos(0, 0, Z_BEARING_TOP - B6.width) * Cylinder((B6.od + T.bearing_pocket) / 2, B6.width, align=BOT)
    part -= Cylinder((B6.id + 4) / 2, Z_BEARING_TOP, align=BOT)
    for y in (-SOFF - BOLT_DY, -SOFF + BOLT_DY):
        part -= Pos(CD, y, 0) * _slot(P.test_rig.slot_length, F.m3_clearance, t)
    return part


def coupler(tube_height: float = 0.0) -> Part:
    """Output coupler: clamps the 80T gear to the hub and gives links a bolt face (4 inserts on the top)."""
    c = Cylinder(M.coupler_od / 2, M.coupler_thickness, align=BOT)
    top = M.coupler_thickness
    if tube_height:
        c += Pos(0, 0, top) * Cylinder(20, tube_height, align=BOT)
        top += tube_height
    c -= Cylinder(H.wire_bore / 2, top, align=BOT)
    for i in range(H.clamp_bolts):
        loc = Location((0, 0, 0), (0, 0, 360 / H.clamp_bolts * i))
        c -= loc * Pos(H.clamp_bolt_circle / 2, 0, 0) * Cylinder(F.m3_clearance / 2, M.coupler_thickness, align=BOT)
        c -= loc * Pos(H.clamp_bolt_circle / 2, 0, M.coupler_thickness - 3.2) * Cylinder(3.1, 3.2, align=BOT)
    r = (15 if tube_height else M.link_bolt_circle / 2)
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
    w, l = SW + T.slip_fit, SL + T.slip_fit
    c = Pos(x, y_center, z0) * Box(w + 6, l + 6, height, align=BOT)
    c -= Pos(x, y_center, z0) * Box(w, l, height, align=BOT)
    for dy in (-l / 4, l / 4):
        c -= Pos(x, y_center + dy, z0 + height / 2) * Box(w + 6, 4, 2.5)
    return c


# ---------------- base ----------------
BASE = P.base
LS = P.lazy_susan
Z_DECK = Z_COUPLER_TOP + 1.0
Z_LS = Z_DECK + 4.0
Z_PLATTER = Z_LS + LS.thickness
BASE_TUBE = Z_PLATTER - Z_COUPLER_TOP


def base_housing() -> Part:
    s, w = BASE.footprint, BASE.wall
    plate = Box(s, s, M.plate_thickness, align=BOT)
    part = module_features(plate)
    walls = Pos(0, 0, M.plate_thickness) * (Box(s, s, Z_DECK - M.plate_thickness, align=BOT)
                                            - Box(s - 2 * w, s - 2 * w, Z_DECK - M.plate_thickness, align=BOT))
    part += walls
    for sy in (-1, 1):   # windows so the gears are on show
        part -= Pos(0, sy * (s / 2 - w / 2), 16) * Box(70, w + 1, Z_DECK - 26, align=BOT)
    for sx in (-1, 1):
        for sy in (-1, 1):
            part += Pos(sx * (s / 2 - 7), sy * (s / 2 - 7), -BASE.feet_height) * Cylinder(5, BASE.feet_height, align=BOT)
            post = Pos(sx * (s / 2 - 7), sy * (s / 2 - 7), M.plate_thickness) * Cylinder(5, Z_DECK - M.plate_thickness, align=BOT)
            part += post
            part -= Pos(sx * (s / 2 - 7), sy * (s / 2 - 7), Z_DECK - F.m3_insert_depth) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
    return part


def base_deck() -> Part:
    s = BASE.footprint
    d = Box(s, s, 4, align=BOT) - Cylinder(30, 4, align=BOT)
    d -= Box(LS.size + 0.6, LS.size + 0.6, 1.2, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, 4)))
    for sx in (-1, 1):
        for sy in (-1, 1):
            d -= Pos(sx * (s / 2 - 7), sy * (s / 2 - 7), 0) * Cylinder(F.m3_clearance / 2, 4, align=BOT)
    return d


def platter() -> Part:
    p = Cylinder(BASE.platter_d / 2, BASE.platter_thickness, align=BOT)
    p -= Cylinder(H.wire_bore / 2, BASE.platter_thickness, align=BOT)
    for i in range(4):
        loc = Location((0, 0, 0), (0, 0, 45 + 90 * i))
        p -= loc * Pos(15, 0, 0) * Cylinder(F.m3_clearance / 2, BASE.platter_thickness, align=BOT)
    for x, y in UPRIGHT_FOOT_BOLTS:
        p -= Pos(x, y, 0) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, BASE.platter_thickness)))
    return p


# ---------------- shoulder upright ----------------
# Upright local frame = module frame; servo hangs below the shoulder axis (local +X -> world -Z).
SH_H = BASE.shoulder_height
UPRIGHT_FOOT = (-45.0, 30.0, 4.0, 30.0)   # world x0, x1, y0, y1 of the foot on the platter
UPRIGHT_FOOT_BOLTS = [(-38.0, 11.0), (-38.0, 23.0), (22.0, 11.0), (22.0, 23.0)]
UPRIGHT_Y0 = 30.0                          # world y of the plate's back face


def shoulder_upright() -> Part:
    """Module plate standing on the platter. Built in module frame; foot added in module frame too."""
    t = M.plate_thickness
    x0, x1 = -M.tower_od / 2 - 3, SH_H              # local x from above the axis down to the platter
    plate = Pos((x0 + x1) / 2, -SOFF / 2 - 2, 0) * Box(x1 - x0, 80, t, align=BOT)
    part = module_features(plate)
    # foot: at local x = SH_H (the platter), spanning local z from -(foot back) to + (foot front)
    fx0, fx1, fy0, fy1 = UPRIGHT_FOOT
    z_back, z_front = UPRIGHT_Y0 - fy1, UPRIGHT_Y0 - fy0          # world y -> local z = y0 - y
    foot = Pos(SH_H - 3, (fx0 + fx1) / 2, (z_back + z_front) / 2) * Box(6, fx1 - fx0, z_front - z_back)  # z >= 0: prints flat
    for x, y in UPRIGHT_FOOT_BOLTS:
        foot -= Pos(SH_H - 3, x, UPRIGHT_Y0 - y) * Rot(0, 90, 0) * Cylinder(F.m3_clearance / 2, 6)
    return part + foot


def _upright_location() -> Location:
    z_s = BASE.feet_height + Z_PLATTER + BASE.platter_thickness + SH_H
    return Location(Plane(origin=(0, UPRIGHT_Y0, z_s), x_dir=(0, 0, -1), z_dir=(0, -1, 0)))


# ---------------- upper arm (with elbow module) ----------------
A = P.arm
LK = P.links


def upper_arm() -> Part:
    t = LK.thickness
    x0, x1 = -M.tower_od / 2 - 3, A.upper_arm + LK.width / 2
    plate = Pos((x0 + x1) / 2, -8.5, 0) * Box(x1 - x0, 63, t, align=BOT)
    part = module_features(plate)
    return _link_holes(part, A.upper_arm)


def _upper_arm_location(shoulder_out: Location) -> Location:
    o = shoulder_out.position
    return Location(Plane(origin=(o.X, o.Y, o.Z + A.upper_arm), x_dir=(0, 0, -1), z_dir=(0, -1, 0)))


# ---------------- forearm (with wrist-pitch cradle) ----------------
def forearm() -> Part:
    t = LK.thickness
    x0, x1 = -LK.width / 2, A.forearm + SW / 2 + 6
    plate = Pos((x0 + x1) / 2, -8.5, 0) * Box(x1 - x0, 63, t, align=BOT)
    plate = _link_holes(plate, 0)
    return plate + _cradle(A.forearm, -SOFF, t, 20)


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
    plate = Cylinder(17, t, align=BOT) + Pos((reach - 6) / 2, -10, 0) * Box(reach + 4, 56, t, align=BOT)
    plate = _horn_holes(plate, t)
    # roll servo lies on the plate, spline pointing +X; servo height runs x = reach-35 .. reach
    l = SL + T.slip_fit
    cx = reach - SH / 2
    cradle = Pos(cx, -SOFF, t) * (Box(SH + 1, l + 6, 14, align=BOT) - Box(SH + 1, l, 14, align=BOT))
    return plate + cradle


# ---------------- gripper (single-acting rack and pinion, fixed + moving jaw) ----------------
GR = P.gripper
PIN_Y = 65.0                    # pinion (gripper servo spline) position along the jaw axis
PD = GR.pinion_module * GR.pinion_teeth
X_PIN = 5 + SH + 4.5            # pinion hub sits on the horn face
X_TEETH = X_PIN + 3             # teeth start after a 3 mm hub disk
RACK_X = (X_TEETH - 0.5, X_TEETH + 6.5)
Z_PITCH = PD / 2


def gripper_base() -> Part:
    """Base plate (bolts to roll horn) + fixed jaw + rail bar + gripper-servo cradle."""
    t = GR.plate[2]
    y0, y1, z0, z1 = -55.0, 85.0, -40.0, 34.0
    base = Pos(0, (y0 + y1) / 2, (z0 + z1) / 2) * Box(t, y1 - y0, z1 - z0, align=(Align.MIN, Align.CENTER, Align.CENTER))
    for i in range(HORN.bolts):   # horn bolts through the base plate (horn on the back, at origin)
        a = math.radians(45 + 360 / HORN.bolts * i)
        base -= Pos(0, HORN.bolt_circle / 2 * math.cos(a), HORN.bolt_circle / 2 * math.sin(a)) * Rot(0, 90, 0) * Cylinder(1.3, 20, align=BOT)
    base -= Rot(0, 90, 0) * Cylinder(F.m3_clearance / 2, 20, align=BOT)
    # gripper servo cradle on the front face: spline +X at (y=PIN_Y, z=0); servo length runs along Z
    w, l = SW + T.slip_fit, SL + T.slip_fit
    cradle = Pos(t, PIN_Y - SOFF, 0) * (Box(18, l + 6, w + 6, align=(Align.MIN, Align.CENTER, Align.CENTER))
                                         - Box(18, l, w, align=(Align.MIN, Align.CENTER, Align.CENTER)))
    # rail bar above the rack with a T-slot opening downward
    rail_z0 = Z_PITCH + 9.0
    rail = Pos(t, (y0 + y1) / 2, rail_z0) * Box(RACK_X[1] + 4 - t, y1 - y0, 10, align=(Align.MIN, Align.CENTER, Align.MIN))
    cx = (RACK_X[0] + RACK_X[1]) / 2
    rail -= Pos(cx, (y0 + y1) / 2, rail_z0) * Box(4.6, y1 - y0, 4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rail -= Pos(cx, (y0 + y1) / 2, rail_z0 + 4) * Box(10.6, y1 - y0, 3.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # fixed jaw at the -Y end
    jaw = Pos(t, y0, -15) * Box(GR.jaw_length + RACK_X[1] - t, GR.jaw_width, rail_z0 + 10 + 15, align=(Align.MIN, Align.MIN, Align.MIN))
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
    finger = Pos(x1, 0, -15) * Box(GR.jaw_length, GR.jaw_width, Z_PITCH + 9 + 15, align=(Align.MIN, Align.MIN, Align.MIN))
    return body + teeth + tab + finger


def gripper_pinion() -> Part:
    """Module-1 spur pinion with a hub disk that bolts to the gripper servo horn. Axis +X in gripper frame."""
    g = SpurGear(module=GR.pinion_module, tooth_count=GR.pinion_teeth, pressure_angle=20, thickness=6)
    g = Pos(0, 0, 3 + 3) * g                       # teeth z 3..9 (local), hub disk z 0..3
    hubd = Cylinder(HORN.od / 2, 3, align=BOT)
    p = _horn_holes(g + hubd, 9)
    return p


# ---------------- assembly ----------------
def assembly(gripper_open: float = 50.0) -> dict[str, Part]:
    parts: dict[str, Part] = {}

    def module_stack(prefix: str, loc: Location):
        parts[f"{prefix}_bearing"] = loc * Pos(0, 0, Z_BEARING_TOP - B6.width) * bearing(B6)
        parts[f"{prefix}_hub"] = loc * Pos(0, 0, Z_BEARING_TOP - H.axle_length) * hub()
        parts[f"{prefix}_wheel80"] = loc * Pos(0, 0, Z_GEAR) * wheel80()
        parts[f"{prefix}_sled"] = loc * Pos(CD, -SOFF, M.plate_thickness) * servo_sled()
        parts[f"{prefix}_servo"] = loc * Pos(CD, -SOFF, Z_SERVO) * sts3215()
        parts[f"{prefix}_pinion40"] = loc * Pos(CD, 0, Z_GEAR) * pinion40()

    # base
    base_loc = Location((0, 0, BASE.feet_height))
    parts["base_housing"] = base_loc * base_housing()
    module_stack("base", base_loc)
    parts["base_coupler"] = base_loc * Pos(0, 0, Z_GEAR_TOP) * coupler(BASE_TUBE)
    parts["base_deck"] = base_loc * Pos(0, 0, Z_DECK) * base_deck()
    parts["platter"] = base_loc * Pos(0, 0, Z_PLATTER) * platter()

    # shoulder
    up = _upright_location()
    parts["shoulder_upright"] = up * shoulder_upright()
    module_stack("shoulder", up)
    parts["shoulder_coupler"] = up * Pos(0, 0, Z_GEAR_TOP) * coupler()
    shoulder_out = up * Location((0, 0, Z_COUPLER_TOP))

    # upper arm + elbow
    ua = _upper_arm_location(shoulder_out)
    parts["upper_arm"] = ua * upper_arm()
    module_stack("elbow", ua)
    parts["elbow_coupler"] = ua * Pos(0, 0, Z_GEAR_TOP) * coupler()
    elbow_out = ua * Location((0, 0, Z_COUPLER_TOP))

    # forearm + wrist pitch servo
    fa = _forearm_location(elbow_out)
    parts["forearm"] = fa * forearm()
    t = LK.thickness
    parts["wrist_pitch_servo"] = fa * Pos(A.forearm, -SOFF, t) * sts3215()
    pitch_horn = fa * Location((A.forearm, 0, t + SH + 4.5))

    # wrist bracket + roll servo (spline +X in bracket frame)
    parts["wrist_bracket"] = pitch_horn * wrist_bracket()
    roll_servo_loc = pitch_horn * Location((WR.bracket_reach - SH, 0, 5 + SW / 2 + T.slip_fit / 2)) * Rot(0, 90, 0)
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


def all_parts() -> dict[str, Part]:
    return {
        "base_housing": base_housing(),
        "base_deck": base_deck(),
        "base_coupler_tube": coupler(BASE_TUBE),
        "platter": platter(),
        "shoulder_upright": shoulder_upright(),
        "upper_arm": upper_arm(),
        "forearm": forearm(),
        "joint_coupler_shoulder": coupler(),
        "joint_coupler_elbow": coupler(),
        "hub_base": hub(), "hub_shoulder": hub(), "hub_elbow": hub(),
        "sled_base": servo_sled(), "sled_shoulder": servo_sled(), "sled_elbow": servo_sled(),
        "wrist_bracket": wrist_bracket(),
        "gripper_base": gripper_base(),
        "gripper_rack": gripper_rack(),
        "gripper_pinion": gripper_pinion(),
    }


_ = clamp_ring  # the base, shoulder and elbow use coupler() in place of the test rig's clamp ring
