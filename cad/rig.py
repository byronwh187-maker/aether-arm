"""Gear-mesh test rig: proves the 2:1 metal gear stage and the printed hollow hub before the real joints.

Layout (Z up, plate origin at the tower axis):
  feet -> base plate -> bearing tower with 6806 pocket -> printed hub (axle + flange + boss)
  -> aluminum 80T gear on the boss -> clamp ring bolted into the hub.
  A sliding servo sled carries the STS3215 with the steel 40T pinion on a REX servo shaft (teeth down, hub up);
  two slots let you set the mesh by feel.
"""
from __future__ import annotations

from build123d import Align, Box, Cylinder, Location, Part, Pos, SlotCenterToCenter, extrude

from .params import P
from .vitamins import bearing, pinion40, pinion_height, rexshaft, sts3215, wheel80

BOT = (Align.CENTER, Align.CENTER, Align.MIN)
R = P.test_rig
H = P.hub
T = P.tolerances
B = P.bearings.b6806
G = P.gears

SLED_FLOOR = 6.0       # thick enough for heat-set inserts from below
PINION_GAP = P.module.pinion_gap   # steel pinion teeth sit this far above the servo case (set with the C-shim)
SPACER = 1.0           # hub shoulder that rides on the bearing inner ring only


def _z_levels():
    plate_top = R.feet_height + R.plate[2]
    servo_bottom = plate_top + SLED_FLOOR
    gear_bottom = servo_bottom + P.servo.body[2] + PINION_GAP
    flange_bottom = gear_bottom - H.flange_thickness
    bearing_top = flange_bottom - SPACER
    return {"plate_top": plate_top, "servo_bottom": servo_bottom, "gear_bottom": gear_bottom,
            "flange_bottom": flange_bottom, "bearing_top": bearing_top}


Z = _z_levels()
TOWER_X = -R.plate[0] / 2 + R.tower_od / 2 + 3       # tower near the left end of the plate
SERVO_X = TOWER_X + G.center_distance                 # pinion axis
SERVO_Y = -P.servo.spline_offset_y                    # body center so the spline lands on y = 0
SLED_W = P.servo.body[0] + T.slip_fit + 2 * R.sled_wall
SLED_L = P.servo.body[1] + T.slip_fit + 2 * R.sled_wall
BOLT_DY = SLED_L / 2 - 7                              # sled bolt positions along Y


def base_plate() -> Part:
    lx, ly, t = R.plate
    plate = Pos(0, 0, R.feet_height) * Box(lx, ly, t, align=BOT)
    for sx in (-1, 1):
        for sy in (-1, 1):
            plate += Pos(sx * (lx / 2 - 7), sy * (ly / 2 - 7), 0) * Cylinder(5, R.feet_height, align=BOT)
    tower_h = Z["bearing_top"] - Z["plate_top"]
    tower = Pos(TOWER_X, 0, Z["plate_top"]) * Cylinder(R.tower_od / 2, tower_h, align=BOT)
    plate += tower
    plate -= Pos(TOWER_X, 0, Z["bearing_top"] - B.width) * Cylinder((B.od + T.bearing_pocket) / 2, B.width, align=BOT)
    plate -= Pos(TOWER_X, 0, 0) * Cylinder((B.id + 4) / 2, Z["bearing_top"], align=BOT)
    # two slots so the sled slides along X to set gear mesh
    for y in (SERVO_Y - BOLT_DY, SERVO_Y + BOLT_DY):
        slot = extrude(SlotCenterToCenter(R.slot_length - P.fasteners.m3_clearance, P.fasteners.m3_clearance), amount=lx)
        plate -= Location((SERVO_X, y, 0)) * slot
    return plate


def servo_sled() -> Part:
    w, l, _ = P.servo.body
    sled = Box(SLED_W, SLED_L, SLED_FLOOR + R.sled_wall_height, align=BOT)
    sled -= Pos(0, 0, SLED_FLOOR) * Box(w + T.slip_fit, l + T.slip_fit, R.sled_wall_height, align=BOT)
    sled -= Pos(0, 0, SLED_FLOOR) * Box(w + T.slip_fit + 2 * R.sled_wall, 10, R.sled_wall_height, align=BOT)  # cable exit
    for y in (-BOLT_DY, BOLT_DY):
        sled -= Pos(0, y, 0) * Cylinder(P.fasteners.m3_insert_hole / 2, P.fasteners.m3_insert_depth, align=BOT)
    return sled


def shim(thickness: float) -> Part:
    s = Box(SLED_W, SLED_L, thickness, align=BOT)
    for y in (-BOLT_DY, BOLT_DY):
        s -= Pos(0, y, 0) * Cylinder(P.fasteners.m3_clearance / 2, thickness, align=BOT)
    return s


def hub() -> Part:
    """Hollow axle (into the 6806) + shoulder + flange + boss that fits the 32 mm gear bore."""
    boss_h = G.wheel.web - 0.3   # the clamp ring / coupler squeezes the gear's thin web (rim pocket is above it)
    axle_d = B.id + T.axle_on_bearing
    axle = Cylinder(axle_d / 2, H.axle_length, align=BOT)
    shoulder = Pos(0, 0, H.axle_length) * Cylinder((B.id + 4) / 2, SPACER, align=BOT)
    flange = Pos(0, 0, H.axle_length + SPACER) * Cylinder(H.flange_od / 2, H.flange_thickness, align=BOT)
    boss = Pos(0, 0, H.axle_length + SPACER + H.flange_thickness) * Cylinder(H.boss_od / 2, boss_h, align=BOT)
    part = axle + shoulder + flange + boss
    total = H.axle_length + SPACER + H.flange_thickness + boss_h
    part -= Cylinder(H.wire_bore / 2, total, align=BOT)
    for i in range(H.clamp_bolts):
        loc = Location((0, 0, total - P.fasteners.m3_insert_depth), (0, 0, 360 / H.clamp_bolts * i))
        part -= loc * Pos(H.clamp_bolt_circle / 2, 0, 0) * Cylinder(P.fasteners.m3_insert_hole / 2, P.fasteners.m3_insert_depth, align=BOT)
    return part


def clamp_ring() -> Part:
    ring = Cylinder(H.clamp_ring_od / 2, H.clamp_ring_thickness, align=BOT) - Cylinder(H.wire_bore / 2, H.clamp_ring_thickness, align=BOT)
    for i in range(H.clamp_bolts):
        loc = Location((0, 0, 0), (0, 0, 360 / H.clamp_bolts * i))
        ring -= loc * Pos(H.clamp_bolt_circle / 2, 0, 0) * Cylinder(P.fasteners.m3_clearance / 2, H.clamp_ring_thickness, align=BOT)
    return ring


def all_parts() -> dict[str, Part]:
    return {
        "rig_base_plate": base_plate(),
        "rig_servo_sled": servo_sled(),
        "rig_hub": hub(),
        "rig_clamp_ring": clamp_ring(),
        "rig_shim_0p5": shim(0.5),
        "rig_shim_1p0": shim(1.0),
        "rig_shim_2p0": shim(2.0),
    }


def assembly() -> dict[str, Part]:
    """Printed parts plus vitamins in their assembled positions, for renders and interference checks."""
    hub_z = Z["bearing_top"] - H.axle_length
    web_top = Z["gear_bottom"] + G.wheel.web  # boss is 0.3 mm shorter, so the ring squeezes the web
    return {
        "base_plate": base_plate(),
        "sled": Pos(SERVO_X, SERVO_Y, Z["plate_top"]) * servo_sled(),
        "servo": Pos(SERVO_X, SERVO_Y, Z["servo_bottom"]) * sts3215(),
        "bearing": Pos(TOWER_X, 0, Z["bearing_top"] - B.width) * bearing(B),
        "hub": Pos(TOWER_X, 0, hub_z) * hub(),
        "wheel80": Pos(TOWER_X, 0, Z["gear_bottom"]) * wheel80(),
        "clamp_ring": Pos(TOWER_X, 0, web_top) * clamp_ring(),
        "pinion40": Pos(SERVO_X, 0, Z["gear_bottom"]) * pinion40(),
        "rexshaft": Pos(SERVO_X, 0, Z["servo_bottom"] + P.servo.body[2])
        * rexshaft(Z["gear_bottom"] + pinion_height() - Z["servo_bottom"] - P.servo.body[2]),
    }
