"""Rear electronics pod (ADR-017): Pi 5 + Fusion HAT+ + battery, 12 V -> 5 V buck, GX16 power inlet, e-stop.

Frame: the base housing's own frame (z = 0 at the underside of its floor, arm reaches +X). The pod bolts to the
base's rear wall (x = -footprint/2) with four M3 screws driven from inside the base into inserts in the pod.

Look and structure (ADR-011): a semi-monocoque tub with the base's rounded corners, a raised crown with a
ducted fan over the Pi (ADR-035), and the e-stop on the flat of the lid where an adult can slap it.
"""
from __future__ import annotations

from build123d import (
    Align,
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
    RectangleRounded,
    Rot,
    SlotCenterToCenter,
    Text,
    extrude,
    loft,
    make_face,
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
Z_WALL = P.pod.wall_top                          # top of the housing walls (checked against arm.Z_DECK)


def _yslot(w: float, h: float):
    """Stadium w (along Y) x h, in a plane that Rot(0, 90, 0) turns to face X."""
    return Rot(0, 0, 90) * SlotCenterToCenter(w - h, h)


SEAM_X = X_FRONT + BASE.wall / 2       # deck and lid meet on the middle of the bulkhead


def housing_outline():
    """One continuous outline for the whole housing: 236 x 150 mm, R20 corners (ADR-018)."""
    length = BASE.footprint / 2 - X_REAR
    return Pos((BASE.footprint / 2 + X_REAR) / 2, 0) * RectangleRounded(length, BASE.footprint, PD.corner_r)


def deck_outline():
    """Deck over the base half: rounded front corners, square rear edge on the bulkhead seam."""
    from build123d import Rectangle
    x1, x0 = BASE.footprint / 2, SEAM_X
    body = Pos((x0 + x1) / 2, 0) * RectangleRounded(x1 - x0, BASE.footprint, PD.corner_r)
    return body + Pos(x0 + PD.corner_r / 2, 0) * Rectangle(PD.corner_r, BASE.footprint)


def lid_outline():
    """Bay lid: rounded rear corners, square front edge on the bulkhead seam."""
    from build123d import Rectangle
    x0, x1 = X_REAR, SEAM_X
    body = Pos((x0 + x1) / 2, 0) * RectangleRounded(x1 - x0, BASE.footprint, PD.corner_r)
    return body + Pos(x1 - PD.corner_r / 2, 0) * Rectangle(PD.corner_r, BASE.footprint)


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


def bay_adds(z_top: float) -> Part:
    """Everything the electronics bay adds inside the one-piece housing (no walls or floor of its own)."""
    fl = PD.floor
    parts = []
    for x, y in foot_positions()[4:]:   # floor bosses so the press-in feet get a 4.5 mm deep hole
        parts.append(Pos(x, y, fl) * Cylinder(6.5, 3.0, align=BOT))
    for x, y, ang in PD.tie_anchors:
        parts.append(Pos(x, y, fl) * og.tie_anchor(ang))
    for x, y in pi_holes():               # Pi standoffs (M2.5 self-tap)
        parts.append(Pos(x, y, fl) * Cylinder(PD.pi.standoff_d / 2, PD.pi.pcb_z - fl, align=BOT))
    bx, by, _ = PD.battery
    cx, cy = PD.pi.centre
    for sx in (-1, 1):                    # low cradle rails for the battery under the Pi
        parts.append(Pos(cx + sx * (bx / 2 + 1.0), cy, fl) * Box(2.0, by * 0.7, 6.0, align=BOT))
    bk = PD.buck
    for sy in (-1, 1):                    # buck clips
        parts.append(Pos(bk.centre[0], bk.centre[1] + sy * (bk.size[1] / 2 + 1.3), fl) * Box(bk.size[0] * 0.5, 2.0, 6.0, align=BOT))
    for x in PD.lid_bosses_x:             # lid bosses on the side walls
        for sy in (-1, 1):
            parts.append(Pos(x, sy * BOSS_Y, z_top - 12) * Cylinder(4.0, 12, align=BOT))
    iy, iz = PD.inlet.centre_yz           # land for the GX16 panel nut
    parts.append(Pos(X_REAR + PD.wall, iy, iz) * Rot(0, 90, 0) * Cylinder(12.0, 1.6, align=BOT))
    out = parts[0]
    for q in parts[1:]:
        out += q
    return out


def bay_cuts(z_top: float) -> Part:
    """Holes and windows of the bay, cut after everything is fused."""
    t, fl = PD.wall, PD.floor
    cx, cy = PD.pi.centre
    cuts = []
    for x, y in foot_positions()[4:]:
        cuts.append(Pos(x, y, -0.01) * Cylinder(BASE.foot_hole / 2, 4.5, align=BOT))
    for x, y in pi_holes():
        cuts.append(Pos(x, y, fl) * Cylinder(1.1, PD.pi.pcb_z - fl + 1, align=BOT))
    for x in PD.lid_bosses_x:
        for sy in (-1, 1):
            cuts.append(Pos(x, sy * BOSS_Y, z_top - F.m3_insert_depth) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth + 0.01, align=BOT))
    iy, iz = PD.inlet.centre_yz
    cuts.append(Pos(X_REAR - 1, iy, iz) * Rot(0, 90, 0) * Cylinder(PD.inlet.hole / 2, t + 4, align=BOT))
    hw, hh, hz = PD.hdmi_window
    cuts.append(Pos(X_REAR + t / 2, cy, hz + hh / 2) * Box(t + 6, hw, hh))
    uw, uh, uz = PD.usb_window
    cuts.append(Pos(cx, Y_IN + t / 2, uz + uh / 2) * Box(uw, t + 6, uh))
    for i in range(4):                    # louvre vents high on the rear wall
        cuts.append(Pos(X_REAR + t / 2, -12 + i * 17, z_top - 9) * Box(t + 6, 4.0, 9.0))
    out = cuts[0]
    for q in cuts[1:]:
        out += q
    return out


# ---------------- lid, crown and air duct (ADR-035) ----------------
# All three in the lid's frame: z = 0 is the lid's underside (the top of the housing walls). They print upside down: lid
# plate, crown roof and duct panel all lie on the bed, everything else grows up from them. No supports.
LD, CR, FN, DU = PD.lid, PD.crown, PD.fan, PD.duct


def _rr(x0, x1, y0, y1, r):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2) * RectangleRounded(x1 - x0, y1 - y0, r)


def _dome_box(inset: float, z0: float, top: float) -> Part:
    """Crown body: straight band, then 45 deg shoulders on three sides (the rear stays upright for the duct)."""
    x0, x1, y0, y1 = CR.box
    x0, x1, y0, y1 = x0 + inset, x1 - inset, y0 + inset, y1 - inset
    zb = LD.thickness + CR.band - (inset * 0.414 if inset else 0)
    k = top - zb
    r = CR.corner_r - inset
    body = Pos(0, 0, z0) * extrude(_rr(x0, x1, y0, y1, r), amount=zb - z0)
    lo = Pos(0, 0, zb) * _rr(x0, x1, y0, y1, r)
    hi = Pos(0, 0, top) * _rr(x0 + 1.0, x1 - k, y0 + k, y1 - k, 3.0)
    return body + loft([lo, hi])


def _crown_screws():
    x0, x1, y0, y1 = CR.box
    d = CR.wall + 4.2
    return [(x0 + d + 0.6, y0 + d), (x0 + d + 0.6, y1 - d), (x1 - d, y0 + d), (x1 - d, y1 - d)]


def _duct_screws():
    x1 = FN.centre[0] + DU.front + DU.wall
    y0, y1 = _duct_y()
    return [(x1 + 3.0, y0 + 7), (x1 + 3.0, y1 - 7), (-146.0, y0 - DU.wall - 3.2), (-146.0, y1 + DU.wall + 3.2)]


def _duct_y():
    c = FN.centre[1]
    return c - DU.width / 2, c + DU.width / 2


def pod_lid() -> Part:
    """Flat lid plate: e-stop where it always was, a large opening under the crown, a locating lip, and wire management
    underneath (tie anchors and a dock for the fan's plug join)."""
    lt = LD.thickness
    x0, x1, y0, y1 = CR.box
    lid = extrude(lid_outline(), amount=lt)
    ring = og.offset(lid_outline(), -(PD.wall + 0.3)) - og.offset(lid_outline(), -(PD.wall + 1.9))
    lip = Pos(0, 0, -3.0) * extrude(ring, amount=3.0)
    for x in PD.lid_bosses_x:
        for sy in (-1, 1):
            lip -= Pos(x, sy * BOSS_Y, -4) * Cylinder(4.8, 5, align=BOT)
    lid += lip
    lid += Pos((x0 + x1) / 2 + 1, y0 + 0.6, -4.0) * Box(x1 - x0 - 8, 2.4, 4.0, align=BOT)          # stiffener beside the e-stop
    opening = _rr(X_REAR + PD.wall + 0.1, x1 - 4.0, y0 + 3.2, y1 - 3.2, 4.0)
    for x, y in _crown_screws():
        opening -= Pos(x, y) * Circle(5.4) + Pos(x + (4 if x > -120 else -4), y) * Rectangle(8, 10.8) \
            + Pos(x, y + (4 if y > 20 else -4)) * Rectangle(10.8, 8)
    lid -= Pos(0, 0, -5) * extrude(opening, amount=lt + 6)
    ex, ey = PD.estop.centre
    lid -= Pos(ex, ey, -1) * Cylinder(PD.estop.hole / 2, lt + 2, align=BOT)
    for x in PD.lid_bosses_x:
        for sy in (-1, 1):
            lid -= Pos(x, sy * BOSS_Y, -1) * Cylinder(F.m3_clearance / 2, lt + 2, align=BOT)
    for x, y in _crown_screws():
        lid -= Pos(x, y, -5) * Cylinder(F.m3_clearance / 2, lt + 6, align=BOT)
    for x, y, ang in LD.tie_anchors:
        lid += Pos(x, y, 0) * Rot(180, 0, 0) * og.tie_anchor(ang)
    # dock for the fan plug join: a trough with a zip-tie notch, reached first when the lid is lifted
    dx, dy = LD.plug_dock
    lid += Pos(dx, dy, -6.0) * (Box(9.6, 16, 6.0, align=BOT) - Box(6.6, 17, 4.8, align=BOT))
    lid -= Pos(dx, dy, -3.6) * Box(12, 3.4, 1.8, align=BOT)
    lid -= Pos(*LD.label_xy, lt - 0.6) * Rot(0, 0, -90) * extrude(Text("STOP", font_size=7, font_style=FontStyle.BOLD), amount=1)
    return lid


def pod_crown() -> Part:
    """Raised cover over the Pi and HAT: fan under a gear-wheel grille, sealed plenum for the duct, louvred shoulders."""
    lt, top, w = LD.thickness, LD.thickness + CR.height, CR.wall
    x0, x1, y0, y1 = CR.box
    fx, fy = FN.centre
    roof = top - w
    c = _dome_box(0.0, lt, top) - _dome_box(w, lt - 1, roof)
    inside = _dome_box(w - 0.4, lt, roof + 0.4)
    # plenum walls: down from the roof to the duct panel
    py0, py1 = _duct_y()
    px0, px1, zp = x0 + 1, fx + DU.front, DU.panel_z
    walls = _rr(px0 - 6, px1 + DU.wall, py0 - DU.wall, py1 + DU.wall, 2.5) - _rr(px0 - 8, px1, py0, py1, 1.2)
    c += (Pos(0, 0, zp) * extrude(walls, amount=roof - zp + 0.2)) & inside
    adds = None
    for x, y in _duct_screws():
        q = Pos(x, y, zp) * Cylinder(3.4, roof - zp + 0.2, align=BOT)
        adds = q if adds is None else adds + q
    for x, y in _crown_screws():
        adds += Pos(x, y, lt) * Cylinder(4.2, roof - lt + 0.2, align=BOT)
    # fan seat: collar round the frame, four pins through the fan's own bolt holes, two snap arms, crush ribs
    s, n = FN.size + 0.7, FN.hole_pitch / 2
    collar = Pos(fx, fy) * (Rectangle(s + 2.4, s + 2.4) - Rectangle(s, s) - Rectangle(12, 60))
    adds += Pos(0, 0, roof - 4.0) * extrude(collar, amount=4.2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            adds += Pos(fx + sx * n, fy + sy * n, roof - 4.0) * Cone(FN.pin_d / 2 - 0.4, FN.pin_d / 2, 1.0, align=BOT)
            adds += Pos(fx + sx * n, fy + sy * n, roof - 3.0) * Cylinder(FN.pin_d / 2, 3.2, align=BOT)
        adds += Pos(fx + sx * (FN.size / 2 - 0.9), fy, roof - 0.4) * Box(0.6, 10, 0.6, align=BOT)
    for sy in (-1, 1):                                   # snap arms with a 45 deg lead-in, catching the fan's lower face
        yi = s / 2
        arm = Plane.YZ * make_face(Polyline((yi, 0.2), (yi, -FN.grip), (yi - 0.9, -FN.grip - 0.9), (yi - 0.9, -FN.grip - 1.2),
                                            (yi + 0.5, -FN.grip - 2.4), (yi + 1.2, -FN.grip - 2.4), (yi + 1.2, 0.2), close=True))
        adds += Pos(fx, fy, roof) * (Rot(0, 0, 0) if sy > 0 else Rot(0, 0, 180)) * extrude(arm, amount=4.0, both=True)
    c += adds & (inside + Pos(0, 0, roof) * Box(1, 1, 0.1))
    # cuts
    for x, y in _duct_screws():
        c -= Pos(x, y, zp) * Cylinder(F.m2_tap / 2, 7.5, align=BOT)
    for x, y in _crown_screws():
        c -= Pos(x, y, lt) * Cylinder(F.m3_insert_hole / 2, F.m3_insert_depth, align=BOT)
    c -= Pos(px1 + DU.wall / 2, py1 - 5, zp) * Box(DU.wall + 2, 4.0, 3.0, align=BOT)          # fan lead out of the plenum
    # intake grille: a gear wheel
    g = Circle(FN.bore / 2) - Circle(5.0) - (Circle(10.4) - Circle(9.0))
    for i in range(6):
        g -= Rot(0, 0, 60 * i + 15) * Pos(FN.bore / 4, 0) * Rectangle(FN.bore / 2 + 1, 1.8)
    c -= Pos(fx, fy, roof - 0.1) * extrude(g, amount=w + 1)
    teeth = Circle(18.6) - Circle(16.2)
    for i in range(24):
        teeth -= Rot(0, 0, 15 * i) * Pos(18.4, 0) * Rectangle(3.0, 2.2)
    c -= Pos(fx, fy, top - 0.6) * extrude(teeth, amount=1)
    # warm air leaves low, through louvres in three shoulders, away from the intake on top
    zl, hl = lt + 3.0, CR.louvre_h
    for i in range(CR.louvres[0]):
        x = -141.0 + i * 6.6
        for yc in (y0 + 3.5, y1 - 3.5):
            c -= Pos(x, yc, zl) * Box(3.0, 9.0, hl, align=BOT)
    for i in range(CR.louvres[1]):
        c -= Pos(x1 - 3.5, fy - 3 + (i - (CR.louvres[1] - 1) / 2) * 6.6, zl) * Box(9.0, 3.0, hl, align=BOT)
    for x in CR.led_ports:                               # look straight down on the HAT's status lights
        c -= Pos(x, CR.led_y, lt) * Cylinder(3.2, CR.height + 1, align=BOT)
    c -= Pos(-101.5, fy, top - 0.6) * Rot(0, 0, -90) * extrude(Text("AETHER ARM", font_size=6.5, font_style=FontStyle.BOLD), amount=1)
    return c


def pod_duct() -> Part:
    """Closes the plenum under the fan and carries the air down the rear wall into the slot between the Pi and the HAT."""
    fx, fy = FN.centre
    y0, y1 = _duct_y()
    t, w, zp = DU.panel_t, DU.wall, DU.panel_z
    xr = X_REAR + PD.wall + DU.wall_gap                              # leg against the housing's rear wall
    xf = xr + DU.leg_depth
    px1 = fx + DU.front
    panel = _rr(xr, px1 + w, y0 - w, y1 + w, 1.5)
    for x, y in _duct_screws():
        panel += Pos(x, y) * Circle(3.4)
        panel += Pos((x + (px1 if x > fx else x)) / 2, (y + (y if x > fx else (y0 if y < fy else y1))) / 2) * (
            Rectangle(abs(x - px1) + 0.1, 6.0) if x > fx else Rectangle(6.0, abs(y - (y0 if y < fy else y1)) + 0.1))
    d = Pos(0, 0, zp - t) * extrude(panel, amount=t)
    zb = DU.leg_bottom - Z_WALL
    leg_y = (y0 - w, y1 + w)
    d += Pos((xr + xf) / 2, fy, zb) * Box(DU.leg_depth, leg_y[1] - leg_y[0], zp - t - zb + 0.1, align=BOT)
    d += Pos(xf, fy, zp - t) * Rot(90, 0, 0) * extrude(make_face(Polyline((-0.5, 0.5), (6, 0.5), (6, 0), (0, -6), (-0.5, -6), close=True)),
                                                      amount=(leg_y[1] - leg_y[0]) / 2, both=True)      # root gusset
    ix0, ix1 = xr + w, xf - w
    d -= Pos((ix0 + ix1) / 2, fy, zb + w) * Box(ix1 - ix0, y1 - y0, zp - zb + 1, align=BOT)
    zo = DU.outlet_top - Z_WALL
    d -= Pos(ix1 - 0.1, fy, zb + w) * Box(w + 1, y1 - y0, zo - zb - w, align=(Align.MIN, Align.CENTER, Align.MIN))
    ramp = Polyline((ix0 - 0.2, zb + 0.4), (xf, zb + 0.4), (xf, zb + w), (ix1 - 0.6, zb + w), (ix0 - 0.2, zb + w + (ix1 - ix0)), close=True)
    d += Pos(0, fy, 0) * extrude(Plane.XZ * make_face(ramp), amount=(y1 - y0) / 2 + 0.2, both=True)    # turns the air inward
    d += Pos((ix0 + ix1) / 2 + 0.4, fy, zb + 0.4) * Box(ix1 - ix0 + 1.6, 1.2, zp - t - zb - 1, align=BOT)  # splitter, stiffens the leg
    for x, y in _duct_screws():
        d -= Pos(x, y, zp - t - 1) * Cylinder(1.2, t + 2, align=BOT)
    return d


def fan_gauge() -> Part:
    """The crown's fan seat on its own: a quick print that proves the fan snaps in before the full crown is printed."""
    fx, fy = FN.centre
    top = LD.thickness + CR.height
    return pod_crown() & (Pos(fx, fy, top - FN.grip - 6) * Box(39, 39, FN.grip + 7, align=BOT))


def fan() -> Part:
    """CanaKit 30 mm fan envelope (standard 3007 frame), as seated."""
    fx, fy = FN.centre
    n = FN.hole_pitch / 2
    f = Box(FN.size, FN.size, FN.thickness, align=BOT) - Cylinder(FN.bore / 2 + 0.2, FN.thickness, align=BOT)
    f += Cylinder(8.5, FN.thickness - 1, align=BOT) + Pos(0, 0, FN.thickness / 2) * (Box(29, 2, 2) + Box(2, 29, 2))
    for sx in (-1, 1):
        for sy in (-1, 1):
            f -= Pos(sx * n, sy * n, 0) * Cylinder(FN.hole_d / 2, FN.thickness, align=BOT)
    return Pos(fx, fy, LD.thickness + CR.height - CR.wall - 0.4 - FN.thickness) * f


def base_adds() -> Part:
    """Base-half additions inside the one-piece housing: servo-board cradle, tie anchors, INA219 card guides."""
    out = board_cradle()
    for x, y, ang in BASE.tie_anchors:
        out += Pos(x, y, P.module.plate_thickness) * og.tie_anchor(ang)
    s = PD.ina219
    bw, bh = s.board
    x_in = X_FRONT + BASE.wall
    for sy in (-1, 1):                    # INA219 card guides on the bulkhead: boards slide in from the top
        c = sy * s.centre_y
        for side in (-1, 1):
            rail = Pos(x_in + 4.5, c + side * (bw / 2 + 1.5), s.z0) * Box(9.0, 4.0, bh, align=BOT)
            groove = Pos(x_in + s.slot_x, c + side * (bw / 2 + 0.25), s.z0) * Box(1.8, 3.0, bh + 1, align=BOT)
            out += rail - groove
    return out


def bulkhead_cut() -> Part:
    w, h, z0 = PD.bulkhead_opening
    return Pos(X_FRONT + BASE.wall / 2, 0, z0 + h / 2) * Rot(0, 90, 0) * extrude(_yslot(w, h), amount=BASE.wall + 2, both=True)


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
    """Pi 5 and Fusion HAT+ from the makers' pictures: the HAT covers the whole Pi (88.8 x 56.2), on standoffs over the
    USB ports, with an open slot between the boards. That slot is where the duct blows."""
    cx, cy = PD.pi.centre
    bx, by = PD.pi.board
    zt = PD.pi.pcb_z + 1.6
    y0 = cy - by / 2
    out = Pos(cx, cy, PD.pi.pcb_z) * Box(bx, by, 1.6, align=BOT)
    out += Pos(cx, y0 + by - 8, zt) * Box(bx - 4, 18, 16, align=BOT)                              # USB + Ethernet
    out += Pos(cx + 24.5, y0 + 32.5, zt) * Box(5.2, 51, PD.pi.hat_gap, align=BOT)                 # 40-pin header
    out += Pos(cx - bx / 2 + 23.5, y0 + 30, zt) * Box(20, 20, PD.pi.sink_h, align=BOT)            # chip + heat sink
    hx, hy = PD.pi.hat
    zh = zt + PD.pi.hat_gap
    out += Pos(cx, y0 - 0.1 + hy / 2, zh) * Box(hx, hy, 1.6, align=BOT)
    out += Pos(cx, y0 + 76.7, zh + 1.6) * Box(29, 20, PD.pi.pcb_z + 1.6 + PD.pi.stack_height - zh - 1.6, align=BOT)   # speaker
    out += Pos(cx + 24.5, y0 + 32.5, zh + 1.6) * Box(5.2, 51, 8, align=BOT)
    out += Pos(cx - bx / 2 + 4.5, y0 + 37.2, zh + 1.6) * Box(8, 10, 18, align=BOT)                # Dupont plugs on the digital pins
    out += Pos(cx - 1.7, y0 + 3.5, zh + 1.6) * Box(10, 9, 16, align=BOT)                          # battery plug
    for x, y in pi_holes():
        out += Pos(x, y, zt) * Cylinder(2.5, PD.pi.hat_gap, align=BOT)
    return out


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
