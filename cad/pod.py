"""Rear electronics pod (ADR-017): Pi 5 + Fusion HAT+ + battery, 12 V -> 5 V buck, GX16 power inlet, e-stop.

Frame: the base housing's own frame (z = 0 at the underside of its floor, arm reaches +X). The pod bolts to the
base's rear wall (x = -footprint/2) with four M3 screws driven from inside the base into inserts in the pod.

Look and structure (ADR-011): a semi-monocoque tub with the base's rounded corners, a boiler dome over the
Fusion HAT+ with a ring of vent slots, and the e-stop on the flat of the lid where an adult can slap it.
"""
from __future__ import annotations

import math

from build123d import (
    Align,
    Box,
    Cylinder,
    Location,
    Part,
    Pos,
    RectangleRounded,
    Rot,
    SlotCenterToCenter,
    Sphere,
    extrude,
    scale,
)

from . import organic as og
from .params import P

BOT = (Align.CENTER, Align.CENTER, Align.MIN)
PD, F, BASE, E = P.pod, P.fasteners, P.base, P.electrical
X_FRONT = -BASE.footprint / 2                  # base rear wall outer face = pod front face
X_REAR = X_FRONT - PD.depth
X_MID = (X_FRONT + X_REAR) / 2
Y_IN = BASE.footprint / 2 - PD.wall            # side wall inner face
BOSS_Y = Y_IN - 2.0


def _yslot(w: float, h: float):
    """Stadium w (along Y) x h, in a plane that Rot(0, 90, 0) turns to face X."""
    return Rot(0, 0, 90) * SlotCenterToCenter(w - h, h)


def shell_outline():
    """Tub outline: rounded rear corners, square front corners overlapping 3 mm into the base wall, so the
    one-piece housing fuses through solid wall instead of a tangent knife-edge (which can't be meshed)."""
    from build123d import Rectangle
    over = BASE.wall
    body = Pos(X_MID + over / 2, 0) * RectangleRounded(PD.depth + over, BASE.footprint, PD.corner_r)
    front = Pos(X_FRONT + over / 2 - PD.corner_r / 2, 0) * Rectangle(PD.corner_r + over, BASE.footprint)
    return body + front


def outline():
    return Pos(X_MID, 0) * RectangleRounded(PD.depth, BASE.footprint, PD.corner_r)


def foot_positions():
    """Base feet first (4, under the corner posts), then the pod's two rear feet."""
    post = BASE.footprint / 2 - 11
    base = [(sx * post, sy * post) for sx in (-1, 1) for sy in (-1, 1)]
    return base + [(X_REAR + 11, sy * post) for sy in (-1, 1)]


def pi_holes():
    cx, cy = PD.pi.centre
    y0 = cy - PD.pi.board[1] / 2 + 3.5            # GPIO end at -Y
    return [(cx + sx * PD.pi.holes[0] / 2, y0 + dy) for sx in (-1, 1) for dy in (0.0, PD.pi.holes[1])]


def dome_centre():
    cx, cy = PD.pi.centre
    return cx, cy - PD.pi.board[1] / 2 + PD.pi.hat[1] / 2      # over the HAT


def pod_shell(z_top: float) -> Part:
    """Tub: floor + walls up to the base's deck line, with standoffs, cradle, bosses and the panel cut-outs."""
    t, fl = PD.wall, PD.floor
    part = og.tub(shell_outline(), skin=fl, wall=t, height=z_top)
    for x, y in foot_positions()[4:]:   # press-in feet (ADR-018): floor boss inside, so the peg hole is 4.5 deep
        part += Pos(x, y, fl) * Cylinder(6.5, 3.0, align=BOT)
        part -= Pos(x, y, -0.01) * Cylinder(BASE.foot_hole / 2, 4.5, align=BOT)
    for x, y, ang in PD.tie_anchors:
        part += Pos(x, y, fl) * og.tie_anchor(ang)
    # Pi standoffs (M2.5 self-tap) and a low cradle for the battery underneath
    for x, y in pi_holes():
        part += Pos(x, y, fl) * Cylinder(PD.pi.standoff_d / 2, PD.pi.pcb_z - fl, align=BOT)
        part -= Pos(x, y, fl) * Cylinder(1.1, PD.pi.pcb_z - fl + 1, align=BOT)
    bx, by, _ = PD.battery
    cx, cy = PD.pi.centre
    for sx in (-1, 1):
        part += Pos(cx + sx * (bx / 2 + 1.0), cy, fl) * Box(2.0, by * 0.7, 6.0, align=BOT)
    # buck: two clips along its length
    bk = PD.buck
    for sy in (-1, 1):
        part += Pos(bk.centre[0], bk.centre[1] + sy * (bk.size[1] / 2 + 1.3), fl) * Box(bk.size[0] * 0.5, 2.0, 6.0, align=BOT)
    # lid bosses on the side walls (M3 inserts from the top)
    for x in PD.lid_bosses_x:
        for sy in (-1, 1):
            part += Pos(x, sy * BOSS_Y, z_top - 12) * Cylinder(4.0, 12, align=BOT)
            part -= Pos(x, sy * BOSS_Y, z_top - F.m3_insert_depth) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
    # one-piece housing (ADR-018): the pod has no front wall of its own; the base's rear wall is the shared bulkhead
    part -= Pos(X_FRONT + BASE.wall - t / 2 - 0.3, 0, fl) * Box(t + 0.6, BASE.footprint - 2 * t - 1.0, z_top, align=BOT)
    # GX16 inlet in the rear wall, with a thicker land for the panel nut
    iy, iz = PD.inlet.centre_yz
    part += Pos(X_REAR + t, iy, iz) * Rot(0, 90, 0) * Cylinder(12.0, 1.6, align=BOT)
    part -= Pos(X_REAR - 1, iy, iz) * Rot(0, 90, 0) * Cylinder(PD.inlet.hole / 2, t + 4, align=BOT)
    # micro-HDMI window (rear wall) and USB/Ethernet window (+Y wall)
    hw, hh, hz = PD.hdmi_window
    part -= Pos(X_REAR + t / 2, cy, hz + hh / 2) * Box(t + 6, hw, hh)
    uw, uh, uz = PD.usb_window
    part -= Pos(cx, Y_IN + t / 2, uz + uh / 2) * Box(uw, t + 6, uh)
    # louvre vents high on the rear wall, clear of the inlet and the HDMI window
    for i in range(4):
        y = -12 + i * 17
        part -= Pos(X_REAR + t / 2, y, z_top - 9) * Box(t + 6, 4.0, 9.0)
    return part


def pod_lid() -> Part:
    """Lid in the lid's own frame (z = 0 on its underside): flat plate + boiler dome with vent slots."""
    lt, rise = PD.lid.thickness, PD.lid.dome_rise
    a, b = PD.lid.dome_axes
    dx, dy = dome_centre()
    lid = extrude(outline(), amount=lt)
    outer = Pos(dx, dy, lt) * scale(Sphere(1.0), by=(a, b, rise))
    inner = Pos(dx, dy, 0) * scale(Sphere(1.0), by=(a - 2.4, b - 2.4, lt + rise - 2.4))
    cap = Pos(dx, dy, lt) * Box(2 * a + 2, 2 * b + 2, rise + 2, align=BOT)
    lid = lid + (outer & cap)
    lid -= inner & (Pos(dx, dy, 0) * Box(2 * a, 2 * b, lt + rise, align=BOT))
    for i in range(PD.lid.vent_slots):                       # ring of radial vent slots near the crown
        th = 2 * math.pi * i / PD.lid.vent_slots
        x, y = dx + 0.55 * a * math.cos(th), dy + 0.55 * b * math.sin(th)
        slot = Location((x, y, -1), (0, 0, math.degrees(math.atan2(math.sin(th) * a, math.cos(th) * b)))) * extrude(
            SlotCenterToCenter(7.0, 3.0), amount=lt + rise + 2)
        lid -= slot
    # locating lip under the lid, just inside the walls: the lid drops into place and can't slide
    ring = og.offset(outline(), -(PD.wall + 0.3)) - og.offset(outline(), -(PD.wall + 1.9))
    lip = Pos(0, 0, -3.0) * extrude(ring, amount=3.0)
    for x in PD.lid_bosses_x:
        for sy in (-1, 1):
            lip -= Pos(x, sy * BOSS_Y, -4) * Cylinder(4.8, 5, align=BOT)
    lid += lip
    ex, ey = PD.estop.centre
    lid -= Pos(ex, ey, -1) * Cylinder(PD.estop.hole / 2, lt + 2, align=BOT)
    for x in PD.lid_bosses_x:
        for sy in (-1, 1):
            lid -= Pos(x, sy * BOSS_Y, -1) * Cylinder(F.m3_clearance / 2, lt + 2, align=BOT)
    return lid


def base_mating(housing: Part) -> Part:
    """Base side of the one-piece housing: bulkhead cable opening, servo-board cradle, tie anchors, INA219 guides."""
    w, h, z0 = PD.bulkhead_opening
    t = BASE.wall
    housing -= Pos(X_FRONT + t / 2, 0, z0 + h / 2) * Rot(0, 90, 0) * extrude(_yslot(w, h), amount=t + 2, both=True)
    housing += board_cradle()
    for x, y, ang in BASE.tie_anchors:
        housing += Pos(x, y, P.module.plate_thickness) * og.tie_anchor(ang)
    # INA219 card guides: two grooved rails per sensor on the rear wall's inner face, boards slide in from the top
    s = PD.ina219
    bw, bh = s.board
    x_in = X_FRONT + t
    for sy in (-1, 1):
        c = sy * s.centre_y
        for side in (-1, 1):
            rail = Pos(x_in + 4.5, c + side * (bw / 2 + 1.5), s.z0) * Box(9.0, 4.0, bh, align=BOT)
            groove = Pos(x_in + s.slot_x, c + side * (bw / 2 + 0.25), s.z0) * Box(1.8, 3.0, bh + 1, align=BOT)
            housing += rail - groove
    return housing


def board_cradle() -> Part:
    """Screwless snap-in cradle for the Bus Servo Adapter (A): corner pads and L-posts locate it, two flexing
    latch tabs on the long sides click over the PCB edge (ADR-018)."""
    bx, by = E.board_size
    cx, cy, z_pcb = E.board_position
    fl = P.module.plate_thickness
    pad_h, wall, gap = z_pcb - fl, 1.6, 0.3
    top = z_pcb + 1.6 + 1.2
    part = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0, y0 = cx + sx * (bx / 2 - 2.5), cy + sy * (by / 2 - 2.5)
            pad = Pos(x0, y0, fl) * Box(5, 5, pad_h, align=BOT)
            xe, ye = cx + sx * (bx / 2 + gap + wall / 2), cy + sy * (by / 2 + gap + wall / 2)
            leg_x = Pos(xe, ye - sy * 3.5, fl) * Box(wall, 8.6, top - fl, align=BOT)
            leg_y = Pos(xe - sx * 3.5, ye, fl) * Box(8.6, wall, top - fl, align=BOT)
            piece = pad + leg_x + leg_y
            part = piece if part is None else part + piece
    for sx in (-1, 1):   # latch tabs: free-standing, so they flex; a 0.6 mm lip catches the PCB's top edge
        xe = cx + sx * (bx / 2 + gap + wall / 2)
        part += Pos(xe, cy, fl) * Box(wall, 8.0, top - fl, align=BOT)
        part += Pos(xe - sx * (wall / 2 + 0.3), cy, z_pcb + 1.7) * Box(0.6, 8.0, top - z_pcb - 1.7, align=BOT)
    return part


def servo_board() -> Part:
    bx, by = E.board_size
    cx, cy, z = E.board_position
    return Pos(cx, cy, z) * Box(bx, by, 1.6, align=BOT) + Pos(cx, cy, z + 1.6) * Box(bx - 8, by - 10, 9, align=BOT)


# ---- bought parts inside the pod (envelopes for fit checks, renders and the viewer) ----

def pi_stack() -> Part:
    cx, cy = PD.pi.centre
    bx, by = PD.pi.board
    board = Pos(cx, cy, PD.pi.pcb_z) * Box(bx, by, 1.6, align=BOT)
    hx, hy = PD.pi.hat
    hat_y = cy - by / 2 + hy / 2
    stack = Pos(cx, hat_y, PD.pi.pcb_z + 1.6) * Box(hx, hy, PD.pi.stack_height, align=BOT)
    ports = Pos(cx, cy + by / 2 - 10, PD.pi.pcb_z + 1.6) * Box(bx - 4, 22, 16, align=BOT)   # USB + Ethernet block
    return board + stack + ports


def battery() -> Part:
    bx, by, bz = PD.battery
    cx, cy = PD.pi.centre
    return Pos(cx, cy, PD.floor + 0.5) * Box(bx, by, bz, align=BOT)


def buck() -> Part:
    sx, sy, sz = PD.buck.size
    return Pos(*PD.buck.centre, PD.floor) * Box(sx, sy, sz, align=BOT)


def inlet() -> Part:
    iy, iz = PD.inlet.centre_yz
    d, length = PD.inlet.body
    return Pos(X_REAR + PD.wall + 1.7, iy, iz) * Rot(0, 90, 0) * Cylinder(d / 2, length, align=BOT)


def estop(z_lid_top: float) -> Part:
    ex, ey = PD.estop.centre
    bd, bl = PD.estop.body
    body = Pos(ex, ey, z_lid_top - PD.lid.thickness - bl - 0.5) * Cylinder(bd / 2, bl, align=BOT)
    head = Pos(ex, ey, z_lid_top + 8) * Cylinder(PD.estop.head_d / 2, 14, align=BOT)
    collar = Pos(ex, ey, z_lid_top) * Cylinder(14, 8, align=BOT)
    return body + collar + head


def ina219(sy: int) -> Part:
    s = PD.ina219
    bw, bh = s.board
    x = X_FRONT + BASE.wall + s.slot_x
    return Pos(x - 0.8, sy * s.centre_y, s.z0 + 0.5) * Box(1.6, bw, bh - 1, align=(Align.MIN, Align.CENTER, Align.MIN)) + \
        Pos(x + 0.8, sy * s.centre_y, s.z0 + 4) * Box(3.0, bw - 6, bh - 10, align=(Align.MIN, Align.CENTER, Align.MIN))
