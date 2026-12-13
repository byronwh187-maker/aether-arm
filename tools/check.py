"""aether check: fast design checks that run in CI. Exits non-zero on any failure.

1. Every printed part fits its printer's bed.
2. No unexpected interference in the gear test rig or the arm v0 assembly.
3. Gear geometry: center distance equals module * (z1 + z2) / 2.
4. Shoulder and elbow torque, from CAD masses with the arm stretched out level, stay under the geared rating.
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
EXPECTED_SUFFIX = {("wheel80", "pinion40"), ("servo", "pinion40")}
fails: list[str] = []

PRINT_DENSITY = 1.30 * 0.55   # g/cm3: PETG-CF times an effective fill factor (5 walls, 30% gyroid)
VITAMIN_G = {"servo": 55.0, "pinion40": 18.0, "wheel80": 21.0, "bearing": 20.0}


def _expected(a: str, b: str) -> bool:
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
    need_s = (m_s - 0.6 * self_s) / 10000      # g*mm -> kg*cm, spring cancels 60% of self weight
    need_e = m_e / 10000
    have = P.servo.rated_torque_kgcm * 2.0 * 0.9
    mass = sum(_mass_g(n, asm[n]) for n in beyond_shoulder)
    print(f"arm mass beyond shoulder: {mass:.0f} g; reach to gripper tip: {upper + tip:.0f} mm")
    print(f"shoulder torque (stretched level, spring on): need {need_s:.1f} kg*cm, geared rating {have:.1f}")
    print(f"elbow torque (stretched level): need {need_e:.1f} kg*cm, geared rating {have:.1f}")
    if need_s > have:
        fails.append(f"shoulder torque {need_s:.1f} exceeds {have:.1f}")
    if need_e > have:
        fails.append(f"elbow torque {need_e:.1f} exceeds {have:.1f}")


def main() -> int:
    check_bed_fit()
    check_interference(rig.assembly(), "rig")
    asm = arm.assembly()
    check_interference(asm, "arm")
    check_gears()
    check_torque(asm)
    if fails:
        print("FAIL\n  " + "\n  ".join(fails))
        return 1
    print("All checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
