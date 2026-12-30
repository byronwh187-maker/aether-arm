"""aether check: fast design checks that run in CI. Exits non-zero on any failure.

1. Every printed part fits its printer's bed and has clean geometry (no degenerate edges).
2. No unexpected interference in the gear test rig or the arm v0 assembly.
3. Gear geometry: center distance equals module * (z1 + z2) / 2.
4. Shoulder and elbow torque, from CAD masses with the arm stretched out level, stay under the margin limit;
   mass beyond the shoulder stays under its budget (ADR-011, ADR-012).
"""
from __future__ import annotations

import itertools
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cad import arm, coupons, rig
from cad.params import P

# Pairs whose envelopes overlap by design (name suffixes): gear teeth mesh; pinion sits on the spline.
EXPECTED_SUFFIX = {("wheel80", "pinion40"), ("servo", "pinion40"), ("servo", "rexshaft"), ("pinion40", "rexshaft"), ("servo", "horn")}
fails: list[str] = []
BRIDGE_MAX = 26.0             # mm, PETG-CF roof bridges inside the links (ADR-032)

PRINT_DENSITY = 1.30 * 0.55   # g/cm3: PETG-CF times an effective fill factor (5 walls, 30% gyroid)
VITAMIN_G = {"servo": 55.0, "pinion40": 31.0, "rexshaft": 3.0, "wheel80": 21.0, "bearing": 20.0, "horn": 3.0}   # steel pinion (Dec 21)


def _expected(a: str, b: str) -> bool:
    if ("_foot_" in a and b == "base_housing") or ("_foot_" in b and a == "base_housing"):
        return True   # crush-rib press fit of the separate feet (ADR-018)
    for x, y in EXPECTED_SUFFIX:
        if (a.endswith(x) and b.endswith(y)) or (a.endswith(y) and b.endswith(x)):
            return "_" not in a or "_" not in b or a.split("_")[0] == b.split("_")[0]
    return False


def check_bed_fit():
    bed = min(P.printers.p2s.bed[0], P.printers.x2d.bed[0]) - 10
    for name, part in {**coupons.all_parts(), **rig.all_parts(), **arm.all_parts()}.items():
        bb = part.bounding_box()
        size = sorted([bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z])
        if size[1] > bed:
            fails.append(f"{name} is too large for the beds: {[round(s) for s in size]}")
        if not part.is_valid or min(e.length for e in part.edges()) < 1e-3:
            fails.append(f"{name} has invalid or degenerate geometry (often two shapes exactly tangent)")


def check_interference(asm: dict, label: str):
    for (a, pa), (b, pb) in itertools.combinations(asm.items(), 2):
        if _expected(a, b):
            continue
        common = pa & pb
        vol = sum(s.volume for s in common.solids()) if common else 0.0
        if vol > 1.0:
            fails.append(f"{label}: interference {a} x {b}: {vol:.1f} mm^3")


def check_lid():
    """ADR-035: the fan lid fits the printed housing, lifts straight off past the boards, and prints without supports."""
    from build123d import Pos, Rot

    from cad import pod
    from tools.print_check import check
    from tools.print_mesh import tri
    if abs(arm.Z_DECK - P.pod.wall_top) > 1e-6:
        fails.append(f"pod.wall_top {P.pod.wall_top} is not the housing wall top {arm.Z_DECK}")
    parts = {"pod_lid": pod.pod_lid(), "pod_crown": pod.pod_crown(), "pod_duct": pod.pod_duct()}
    boards = pod.pi_stack()
    for dz in (0, 5, 10, 20, 30):
        for n in ("pod_lid", "pod_duct"):
            c = (Pos(0, 0, P.pod.wall_top + dz) * parts[n]) & boards
            if c and sum(s.volume for s in c.solids()) > 0.5:
                fails.append(f"{n} hits the Pi stack when lifted {dz} mm")
    for n, p in parts.items():
        m = tri(Rot(180, 0, 0) * p)
        bad = [r for r in check(m) if r[1] != "bridge" or r[2] > 5.0]
        if bad:
            fails.append(f"{n} needs support: {bad[:3]}")


def check_upright():
    """ADR-039: the legs leave room for the motor sled to go in and for a hex key on every foot bolt, and print unsupported."""
    from build123d import Align, Box, Cylinder, Pos, Rot

    from tools.print_check import check
    from tools.print_mesh import tri
    u, ft = arm.shoulder_upright(), P.base.upright_foot
    x0, x1, y0, y1 = arm.SLED_ENV
    paths = {"sled going in": Pos(arm.CD, -arm.SOFF - 0.6, arm.LK.skin + 0.05) * Box(arm.SLED_W + 1, arm.SLED_L + 1.2 + 1, 80, align=(Align.CENTER, Align.CENTER, Align.MIN))}
    for i, (x, y) in enumerate(arm.UPRIGHT_FOOT_BOLTS):
        paths[f"key on foot bolt {i + 1}"] = Pos(arm.SH_H - ft.thickness - 38, x, arm.UPRIGHT_Y0 - y) * Rot(0, 90, 0) * Cylinder(3.0, 37.9, align=arm.BOT)
    for n, q in paths.items():
        c = u & q
        if c and sum(v.volume for v in c.solids()) > 0.05:
            fails.append(f"upright: in the way of the {n}")
    bad = [r for r in check(tri(u)) if (r[1] != "bridge" and r[2] > 1.0) or r[2] > 8.0]
    if bad:
        fails.append(f"upright needs support: {bad[:2]}")
    print("upright: sled and foot-bolt keys go in, no supports")


def check_covers():
    """ADR-038: the joint covers clear the turning top hat, the bolts and the wires, and print without supports."""
    from build123d import Pos, Rot, SlotOverall

    from cad import cover
    from cad.rig import axle_retainer
    from tools.print_check import check
    from tools.print_mesh import tri
    hat = Rot(180, 0, 0) * Pos(0, 0, arm.Z_RETAINER) * axle_retainer(arm.RET_REACH)
    head = P.sled.bolt_head
    SLIDE = (P.test_rig.slot_length - P.fasteners.m3_clearance) / 2                                   # how far a bolt slides
    for n, p in cover.all_parts().items():
        things = {"top hat": hat}
        for s in (-1, 1):                                                  # sled bolts, anywhere along their slots
            things[f"sled bolt {s}"] = Pos(arm.CD, arm.SOFF + s * arm.BOLT_DY, head[1] / 2) * cover.extrude(
                SlotOverall(2 * SLIDE + head[0] + 1.6, head[0] + 1.6), amount=head[1] / 2, both=True)
        for w, q in things.items():
            c = p & q
            if c and sum(v.volume for v in c.solids()) > 0.05:
                fails.append(f"{n} hits the {w}")
        bad = [r for r in check(tri(Rot(180, 0, 0) * p)) if r[1] != "bridge" or r[2] > 8.0]
        if bad:
            fails.append(f"{n} needs support: {bad[:2]}")
    if P.cover.height - P.cover.roof - P.hub.retainer.gap - P.hub.retainer.flange_t < 5.0:
        fails.append("covers: under 5 mm for wires over the top hat")
    print("covers: clear of the top hat and motor bolts, no supports")


def check_gears():
    g = P.gears
    cd = g.module * (g.pinion.teeth + g.wheel.teeth) / 2
    if abs(cd - g.center_distance) > 1e-6:
        fails.append(f"center distance {g.center_distance} != module math {cd}")


def _mass_g(name, part):
    for k, g in VITAMIN_G.items():
        if name.endswith(k):
            return g
    return part.volume / 1000 * PRINT_DENSITY


def check_torque(asm: dict):
    """Worst case: arm stretched out level. Lever arm = distance along the arm from each joint axis."""
    z_s = asm["shoulder_coupler"].center().Z
    z_e = asm["elbow_coupler"].center().Z
    x_e = asm["elbow_coupler"].center().X
    upper = z_e - z_s
    tip = max(p.bounding_box().max.X for n, p in asm.items() if n.startswith("gripper")) - x_e
    beyond_shoulder = [n for n in asm if n.startswith(("upper_arm", "elbow", "forearm", "wrist", "gripper"))]
    beyond_elbow = [n for n in asm if n.startswith(("forearm", "wrist", "gripper"))]

    def moment(names, offset):
        total = 0.0
        for n in names:
            c = asm[n].center()
            r = (c.Z - z_s) if n.startswith(("upper_arm", "elbow")) else (upper + c.X - x_e)
            total += _mass_g(n, asm[n]) * (r - offset)
        return total

    self_s = moment(beyond_shoulder, 0)
    m_s = self_s + P.arm.payload_g * (upper + tip)
    m_e = moment(beyond_elbow, upper) + P.arm.payload_g * tip
    spring_gmm = check_spring(self_s)
    need_s = (m_s - spring_gmm) / 10000      # g*mm -> kg*cm
    need_e = m_e / 10000
    have = P.servo.rated_torque_kgcm * 2.0 * 0.9
    limit = have * P.arm.torque_margin
    mass = sum(_mass_g(n, asm[n]) for n in beyond_shoulder)
    print(f"arm mass beyond shoulder: {mass:.0f} g (budget {P.arm.mass_budget_g}); reach to gripper tip: {upper + tip:.0f} mm")
    print(f"shoulder torque (stretched level, spring on): need {need_s:.1f} kg*cm, limit {limit:.1f} (rating {have:.1f})")
    print(f"elbow torque (stretched level): need {need_e:.1f} kg*cm, limit {limit:.1f} (rating {have:.1f})")
    print(f"shoulder without spring: {(m_s / 10000):.1f} kg*cm with {P.arm.payload_g} g payload")
    if need_s > limit:
        fails.append(f"shoulder torque {need_s:.1f} exceeds {limit:.1f}")
    if need_e > limit:
        fails.append(f"elbow torque {need_e:.1f} exceeds {limit:.1f}")
    if mass > P.arm.mass_budget_g:
        fails.append(f"mass beyond shoulder {mass:.0f} g exceeds budget {P.arm.mass_budget_g} g")
    return {"shoulder": need_s, "elbow": need_e}


def check_spring(self_gmm: float) -> float:
    """Zero-length counterbalance (ADR-013). Returns the spring's balancing moment in g*mm at the worst case
    (arm level). With a zero-length spring the balance holds at every angle, because both moments go as sin(angle)."""
    import math

    from cad import arm

    sp = P.spring
    s = sp.selected
    a, b = sp.anchor_above_axis, sp.arm_eyelet
    k_req = sp.balance_fraction * self_gmm * 9.81e-3 / (a * b)
    x0 = s.initial_tension_n / s.rate_n_mm                 # cord set so extension = d - x0 (zero-length)
    d_min, d_max = b - a, math.hypot(a, b)
    x_max = d_max - x0
    fraction = s.rate_n_mm * a * b / (self_gmm * 9.81e-3)
    print(f"spring: need {k_req:.2f} N/mm for {sp.balance_fraction:.0%}; selected {s.rate_n_mm} N/mm gives {fraction:.0%} "
          f"({s.status}); travel {d_min - x0:.0f}..{x_max:.0f} mm, peak force {s.rate_n_mm * d_max:.0f} N")
    if x0 > d_min:
        fails.append(f"spring initial tension too high for zero-length rigging: {x0:.1f} mm > {d_min:.1f} mm")
    if x_max > s.max_extension:
        fails.append(f"spring overstretched at +-90 deg: {x_max:.0f} mm > {s.max_extension} mm")
    if fraction >= 0.95:
        fails.append(f"spring cancels {fraction:.0%} of the arm weight: an unpowered arm could spring up")
    if s.od > sp.bore_d - 1:
        fails.append(f"spring OD {s.od} does not fit the {sp.bore_d} mm mast bore")
    room = arm.mast_height() - sp.bore_top_gap - min(sp.pin_heights)
    if s.free_length + x_max > room:
        fails.append(f"spring does not fit the mast: {s.free_length + x_max:.0f} mm > {room:.0f} mm")
    if abs(s.rate_n_mm - k_req) / k_req > 0.2:
        fails.append(f"selected spring rate {s.rate_n_mm} is more than 20% off the needed {k_req:.2f} N/mm")
    return s.rate_n_mm * a * b / 9.81e-3


def check_assembly_paths():
    """ADR-029: parts that must pass each other while being fitted, not just in the finished pose (module frame).
    - The 80T gear drops onto the hub from above with the guard ring already screwed on: its swept path (OD + 0.3,
      from gear_gap under its face upward) must miss the ring.
    - The guard lid goes on over the coupler: the coupler's swept path must miss the lid.
    - The top-hat retainer goes up the plate bore from the back: its swept path must miss the plate."""
    from build123d import Align, Cylinder, Pos, Rot
    bot = (Align.CENTER, Align.CENTER, Align.MIN)
    g = P.gears
    r_gear = g.module * (g.wheel.teeth + 2) / 2 + 0.3
    path = Pos(0, 0, arm.Z_GEAR - P.guard.gear_gap) * Cylinder(r_gear, 120, align=bot)
    v = (arm.gear_guard() & path).volume
    if v > 0.01:
        fails.append(f"assembly path: the 80T gear can't drop past the guard ring ({v:.1f} mm^3 in the way)")
    cpath = Pos(0, 0, arm.Z_COUPLER_BOT) * Cylinder(P.module.coupler_od / 2 + 0.2, 120, align=bot)
    v = (arm.gear_guard_lid() & cpath).volume
    if v > 0.01:
        fails.append(f"assembly path: the guard lid can't pass over the coupler ({v:.1f} mm^3)")
    plate = arm.module_features(Cylinder(60, P.module.plate_thickness, align=bot), back_features=False)
    rpath = Pos(0, 0, -50) * Cylinder(P.hub.retainer.od / 2 + 0.1, 50 + arm.RET_REACH, align=bot)
    v = (plate & rpath).volume
    if v > 0.01:
        fails.append(f"assembly path: the top hat can't go up the plate bore ({v:.1f} mm^3)")
    # ADR-030: gripper drive across its travel: racks, fingers, pinion mesh against the fixed parts
    from cad import gripper as gp
    fixed = {"deck": gp.gripper_deck(), "cover": gp.gripper_cover(), "base": gp.gripper_base()}
    fixed["cover screws"] = Pos(gp.X_COVER + gp.GR.cover_t - 0.2, -gp.GR.post_y, 0) * gp.XP * Cylinder(2.9, 0.1, align=bot)
    for o in (0, 20, 42, 60, 80, 100):
        jaws = gp.jaw_parts(o)
        pin = Rot(gp.mesh_angle(o / 2), 0, 0) * Pos(gp.X_HORN, 0, 0) * gp.XP * gp.gripper_pinion()
        for jn, j in jaws.items():
            for fn, f in {**fixed, "pinion": pin}.items():
                c = j & f
                w = sum(s.volume for s in c.solids()) if c else 0.0
                if w > 0.05:
                    fails.append(f"gripper at {o} mm: {jn} x {fn} {w:.2f} mm^3")
        c = jaws["gripper_finger_a"] & jaws["gripper_finger_b"]
        if c and sum(s.volume for s in c.solids()) > 0.05:
            fails.append(f"gripper at {o} mm: fingers overlap")
    print("gripper: jaws sweep 0-100 mm against deck, cover, base and pinion")
    print("assembly paths: gear past guard ring, lid over coupler, top hat up the bore" + (" - see FAIL" if v > 0.01 else " - clear"))


def check_links():
    """ADR-032 one-piece links: every screw, plug and servo must be reachable, and every internal roof must bridge.
    - A 6.4 mm hex-driver-and-head column to each coupler screw seat; a 3.4 mm column on through the clamp face.
    - A 9 x 6 mm servo plug passes the upper arm's cable corridor, bulkhead slot and servo window.
    - The wrist servo drops into its well; the elbow sled reaches both ends of its slot travel.
    - No unsupported roof span over BRIDGE_MAX (the largest circle that fits between two webs)."""
    from build123d import Align, Box, Cylinder, Pos, Rot
    from shapely import maximum_inscribed_circle

    bot = (Align.CENTER, Align.CENTER, Align.MIN)
    bx = P.links.box
    ua, fa = arm.upper_arm(), arm.forearm()

    def clear(part, probe, what):
        c = part & probe
        v = sum(s.volume for s in c.solids()) if c else 0.0
        if v > 0.02:
            fails.append(f"links: {what} blocked ({v:.2f} mm^3)")

    for part, x, name in ((ua, P.arm.upper_arm, "upper arm"), (fa, 0.0, "forearm")):
        for px, py in arm._bolt_circle(x):
            clear(part, Pos(px, py, -1) * Cylinder(3.2, bx.depth - bx.clamp + 1, align=bot), f"{name} driver well")
            clear(part, Pos(px, py, 0) * Cylinder(1.6, 40, align=bot), f"{name} coupler screw")
    xb, y = arm.UA_BOX_X0, -arm.SOFF
    clear(ua, Pos((arm.CD + xb + 8) / 2, y, 1) * Box(xb + 8 - arm.CD, 9, 6, align=bot), "servo plug through the bulkhead slot")
    x_eye = arm._eyelet_screws()[0][0]
    n = 12
    for i in range(n + 1):        # corridor centre line, from the slot to the shoulder opening
        t = i / n
        x = xb + 6 + t * (P.arm.upper_arm - xb - 6)
        clear(ua, Pos(x, y * max(0.0, (x_eye - x) / (x_eye - xb)), 3.5) * Box(3, 9, 6, align=bot), f"plug in the cable corridor at {t:.0%}")
    clear(fa, Pos(P.arm.forearm, -arm.SOFF, P.links.thickness) * Pos(0, -arm.DSH, 0) * Box(P.servo.shape.width, P.servo.shape.length, 40, align=bot),
          "wrist servo insertion")
    # wrist servo screws: a full seat under every head, and a plug can still reach the well
    from cad.params import P as _P
    sc, S = _P.links.servo_screw, _P.servo.shape
    rim = Pos(P.arm.forearm, -arm.SOFF, P.links.thickness)
    for hx, hy in S.screw_holes:
        for sx in (-1, 1):
            at = rim * Pos(sx * hx, hy - arm.DSH, -sc.under_head + 0.4)
            ring = at * (Cylinder(2.75, sc.under_head - 0.4, align=bot) - Cylinder(sc.clearance / 2 + 0.05, sc.under_head - 0.4, align=bot))
            got = fa & ring
            if sum(q.volume for q in got.solids()) < 0.97 * ring.volume:
                fails.append(f"links: forearm servo screw at ({sx * hx}, {hy}) has lost part of its seat")
    # ADR-036 lay-in wire channel, checked on the final printed mesh (sloped ceilings included): a 9 x 8 mm bundle lies in it
    # from the elbow bore to the wrist bay, both plugs go in from outside, and the way under the servo is 8 mm high or more
    from shapely.geometry import LineString, box

    from tools.print_check import layers
    from tools.print_mesh import forearm as _fm
    slot, tr = arm._trough_slot(), P.links.trough
    mesh = _fm(fa)
    x0, x1, hy = arm._hatch_span()
    lane = LineString([(0, 0), (x0, hy), (x1, hy), (arm.SHELL_END, sum(tr.exit_y) / 2), (P.arm.forearm, sum(tr.exit_y) / 2)]).buffer(4.5, cap_style="flat")
    plugs = box(P.arm.forearm - 8.4, -18.6, P.arm.forearm + 8.4, -12.9)
    for z, solid in layers(mesh):
        if z < 4.8 and solid.intersection(lane).area > 0.3:
            fails.append(f"links: forearm wire channel blocked at z {z:.1f}")
        if z < bx.skin + 6.2 and solid.intersection(lane.intersection(box(-50, -50, 104, 50))).area > 0.3:
            fails.append(f"links: forearm wire channel under 8 mm deep at z {z:.1f}")
        if z < 5.9 and solid.intersection(plugs).area > 0.3:
            fails.append(f"links: wrist plug window blocked at z {z:.1f}")
    if P.links.thickness + tr.bulge < 8.0:
        fails.append("links: less than 8 mm for wires under the wrist servo")
    if any(slot.distance(arm._disc(px, py, tr.post_r)) < 0.5 for px, py in arm._hatch_screws()):
        fails.append("links: a cover post stands in the wire channel")
    from tools.print_check import check as print_check
    from tools.print_mesh import forearm as forearm_mesh
    hang = print_check(forearm_mesh())
    worst = max(q[2] for q in hang if q[1] == "bridge")
    bad = [q for q in hang if q[1] == "island" or (q[1] == "edge" and q[2] > 0.8)]
    if bad or worst > P.links.box.flat_bridge + 2.0:
        fails.append(f"links: forearm needs support: bridges {worst:.1f} mm, overhangs {bad[:3]}")
    print(f"links: forearm prints with no support, widest bridge {worst:.1f} mm, full seats at all 4 servo screws")
    from cad.rig import servo_sled
    for dx in (-2.0, 2.0):
        clear(ua, Pos(arm.CD + dx, y, P.module.plate_thickness) * servo_sled(), f"elbow sled at {dx:+.0f} mm of slot travel")
    r = P.hub.retainer.flange_r + 0.2
    clear(ua, Pos(0, 0, -20) * Cylinder(r, 20, align=bot), "top hat flange on the outer face")
    for px, py in arm._eyelet_screws():
        clear(ua, Pos(px, py, 0) * Rot(0, 0, 0) * Cylinder(2.0, 5, align=bot), "eyelet insert hole")
    import trimesh
    for name, part in (("upper_arm", ua), ("forearm", fa)):       # a face the kernel can't mesh would leave a hole in the print
        try:
            v, f = part.tessellate(0.05, 0.2)
            tm = trimesh.Trimesh([(q.X, q.Y, q.Z) for q in v], f)
            ok = tm.is_watertight and abs(tm.volume / part.volume - 1) < 0.01
        except (AttributeError, ValueError):
            ok = False
        if not ok:
            fails.append(f"links: {name} does not mesh to a closed solid")
    spans = {}
    for name, cav in arm.CAVITIES.items():
        if name == "forearm":                 # checked layer by layer above
            continue
        spans[name] = max(2 * maximum_inscribed_circle(g).length for g in getattr(cav, "geoms", [cav]))
        if spans[name] > BRIDGE_MAX:
            fails.append(f"links: {name} roof spans {spans[name]:.0f} mm unsupported (limit {BRIDGE_MAX:.0f})")
    print("links: drivers, plug path, servo and sled travel clear; widest bridge "
          + ", ".join(f"{k} {v:.0f} mm" for k, v in spans.items()))


def main() -> int:
    check_bed_fit()
    check_interference(rig.assembly(), "rig")
    asm = arm.assembly()
    check_interference(asm, "arm")
    check_gears()
    check_torque(asm)
    check_assembly_paths()
    check_links()
    check_lid()
    check_covers()
    check_upright()
    if fails:
        print("FAIL\n  " + "\n  ".join(fails))
        return 1
    print("All checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
