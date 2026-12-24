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


def main() -> int:
    check_bed_fit()
    check_interference(rig.assembly(), "rig")
    asm = arm.assembly()
    check_interference(asm, "arm")
    check_gears()
    check_torque(asm)
    check_assembly_paths()
    if fails:
        print("FAIL\n  " + "\n  ".join(fails))
        return 1
    print("All checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
