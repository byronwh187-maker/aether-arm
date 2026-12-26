"""Gear-mesh test rig: proves the 2:1 metal gear stage and the printed hollow hub before the real joints.

Layout (Z up, plate origin at the tower axis):
  feet -> base plate -> bearing tower with 6806 pocket -> printed hub (axle + flange + boss)
  -> aluminum 80T gear on the boss -> clamp ring bolted into the hub.
  A sliding servo sled carries the STS3215 with the steel 40T pinion on a REX servo shaft (teeth down, hub up);
  two slots let you set the mesh by feel.
"""
from __future__ import annotations

from build123d import Align, Box, Cylinder, Location, Part, Pos, RegularPolygon, Rot, SlotCenterToCenter, extrude

from .params import P
from .vitamins import bearing, pinion40, pinion_height, rexshaft, servo_shift, sts3215, wheel80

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
    """Servo sled (Dec 22, from the ST3215 datasheet): the servo sits level on its flat side rims, with an open floor
    so the output idler boss, the far-end block and the two underside connector plugs drop clear; a 6 mm cable
    pocket exits toward the tower (-X) past a zip-tie shelf; four PA3.0 x 5 self-tapping screws go up through
    counterbored rim pads into the servo's mounting holes. Bolts to the plate through the same two slots: an M3
    insert at the output end, an M3 nut under the far block."""
    S, SL_ = P.servo.shape, P.sled
    F_ = P.fasteners
    d = servo_shift()                              # body centre sits at y = -d so the spline lands on y = +spline_offset_y
    hw = S.width / 2 + T.slip_fit / 2
    hl = S.length / 2 + T.slip_fit / 2
    y0, y1 = -SLED_L / 2 - 1.2, SLED_L / 2         # a little longer at the far end (the pocket shifted that way)
    top = SLED_FLOOR + R.sled_wall_height
    sled = Pos(0, (y0 + y1) / 2, 0) * Box(SLED_W, y1 - y0, top, align=BOT)
    sled -= Pos(0, -d, SLED_FLOOR) * Box(2 * hw, 2 * hl, R.sled_wall_height, align=BOT)
    # open floor inside the side rims
    rc = SL_.rim_clear
    sled -= Pos(0, -d, 0) * Box(2 * rc, 2 * hl - 2.4, SLED_FLOOR, align=BOT)
    # the output end of the case is 1.5 mm thinner underneath: raise its side rims to meet it
    ys = S.out_step_y - d
    for sx in (-1, 1):
        sled += Pos(sx * (rc + hw) / 2, (ys + hl - d) / 2, SLED_FLOOR) * Box(hw - rc, hl - d - ys, S.out_bottom, align=BOT)
    # rim pads with the four servo screws (counterbored from below)
    sc = SL_.servo_screw
    for hx, hy in S.screw_holes:
        for sx in (-1, 1):
            c = Pos(sx * hx, hy - d, 0)
            pad = c * Cylinder(3.3, SLED_FLOOR, align=BOT)
            pad &= Pos(sx * (rc - 1.8 + hw) / 2, hy - d, 0) * Box(hw - rc + 1.8, 7, SLED_FLOOR, align=BOT)
            sled += pad
            sled -= c * Cylinder(sc.clearance / 2, SLED_FLOOR, align=BOT)
            sled -= c * Cylinder(sc.head / 2, SLED_FLOOR - sc.under_head, align=BOT)
    # output-end sled bolt: insert boss up to the thinner case bottom, scalloped round the idler boss
    near = Pos(0, BOLT_DY, 0) * Cylinder(SL_.boss_od / 2, SLED_FLOOR + S.out_bottom, align=BOT)
    near -= Pos(0, S.spline_y - d, SLED_FLOOR - S.idler_boss[1] - 0.5) * Cylinder(S.idler_boss[0] / 2 + 0.6, 10, align=BOT)
    near -= Pos(0, BOLT_DY, 0) * Cylinder(F_.m3_insert_hole / 2, F_.m3_insert_depth, align=BOT)
    sled += near
    # far-end sled bolt: low boss under the far block, M3 nut dropped in from the top
    bw, bl, bd, by = S.block
    nt = SL_.far_nut
    ftop = SLED_FLOOR - bd - nt.boss_top_gap
    far = Pos(0, -BOLT_DY, 0) * Cylinder(SL_.boss_od / 2, ftop, align=BOT)
    far -= Pos(0, -BOLT_DY, 0) * Cylinder(F_.m3_clearance / 2, ftop, align=BOT)
    far -= Pos(0, -BOLT_DY, ftop - nt.height) * extrude(RegularPolygon(nt.flat / 2 / 0.8660254, 6), amount=nt.height)
    sled += far
    # cable pocket exit toward the tower (-X), level with the plugs
    ew, eh = SL_.cable_exit
    yc = S.connectors_y - d - ew / 2 + 1.5
    sled -= Pos(-SLED_W / 2 - 1, yc, 0) * Box(SLED_W / 2 + 1 - rc + 0.5, ew, SLED_FLOOR + eh, align=(Align.MIN, Align.CENTER, Align.MIN))
    # zip-tie shelf outside the exit: the tie passes under it (between shelf and plate) and over the cables
    tl, tr, tt, tg = SL_.tie_shelf
    sled += Pos(-SLED_W / 2, yc, tg) * Box(tr, tl, tt, align=(Align.MAX, Align.CENTER, Align.MIN))
    for sy in (-1, 1):
        sled += Pos(-SLED_W / 2, yc + sy * (tl / 2 + 1.5), 0) * Box(tr, 3, tg + tt, align=(Align.MAX, Align.CENTER, Align.MIN))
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
    for a in H.retainer.screw_angles:    # ADR-027: inserts in the axle end for the retainer cup (clamps the inner race)
        loc = Location((0, 0, 0), (0, 0, a))
        part -= loc * Pos(H.retainer.screw_r, 0, 0) * Cylinder(P.fasteners.m3_insert_hole / 2, P.fasteners.m3_insert_depth, align=BOT)
    return part


def axle_retainer(reach: float) -> Part:
    """ADR-027 (rev. Dec 23 late): top-hat retainer. A tube runs from the hub's axle end, below the bearing, down the
    34 mm bore to a flange on the plate's back face.
    - Rim (r 15.2-16.5) bears on the 6806 inner race only; 3 M3 x 8 up through the inner floor into inserts in the
      axle end clamp the inner race between the hub shoulder and the rim (the hub can't slide in the bearing).
    - Flange sits 'gap' off the plate's back face: a pull-out load on the rotor goes hub -> cup -> flange -> plate,
      never into the bearing's push fit in its pocket.
    - The inner floor prints over a 0.4 mm sacrificial skin (a full bridge across the tube): open the wire hole and
      the 3 screw holes with a knife / the screw tip.
    reach = height of the bearing's underside above the plate's back face. Local z = 0 at the flange's top face."""
    R = H.retainer
    axle_r = (B.id + T.axle_on_bearing) / 2
    rim_in = axle_r + R.wall_gap
    top = reach + R.gap                                   # rim top, in contact with the inner race
    rim_h = (H.axle_length - B.width) + R.clamp_gap
    fl_top = top - rim_h
    fl_bot = fl_top - R.floor
    cup = Pos(0, 0, -R.flange_t) * Cylinder(R.od / 2, top + R.flange_t, align=BOT)
    cup += Pos(0, 0, -R.flange_t) * Cylinder(R.flange_r, R.flange_t, align=BOT)
    cup -= Pos(0, 0, fl_top) * Cylinder(rim_in, rim_h + 1, align=BOT)                 # rim pocket over the axle end
    cup -= Pos(0, 0, -R.flange_t - 1) * Cylinder(R.tube_in, fl_bot + R.flange_t + 1, align=BOT)   # tube below the floor
    # lightening windows in the tube, between the screw positions: diamonds (45 deg sides print without support)
    for a in R.screw_angles:
        loc = Location((0, 0, 0), (0, 0, a + 60))
        zc = (fl_bot - 1.5) / 2 + 0.5
        d = min(R.window, fl_bot - 4.0)
        cup -= loc * Pos(R.od / 2, 0, zc) * Rot(45, 0, 0) * Box(6, d / 1.4142, d / 1.4142)
    skin = 0.4
    cup -= Pos(0, 0, fl_bot + skin) * Cylinder(H.wire_bore / 2 + 0.2, R.floor - skin + 1, align=BOT)
    for a in R.screw_angles:
        loc = Location((0, 0, 0), (0, 0, a))
        cup -= loc * Pos(R.screw_r, 0, fl_bot + skin) * Cylinder(P.fasteners.m3_clearance / 2, R.floor - skin + 1, align=BOT)
    return cup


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
        "rexshaft": Pos(SERVO_X, 0, Z["servo_bottom"] + P.servo.shape.spline_boss[1])
        * rexshaft(Z["gear_bottom"] + pinion_height() - Z["servo_bottom"] - P.servo.shape.spline_boss[1]),
    }
