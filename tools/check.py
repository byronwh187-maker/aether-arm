"""aether check: fast design checks that run in CI. Exits non-zero on any failure.

1. Every printed part fits its printer's bed.
2. No unexpected interference in the gear test rig assembly.
3. Gear geometry: center distance equals module * (z1 + z2) / 2.
4. Shoulder torque budget stays under the geared joint's rated torque.
"""
from __future__ import annotations

import itertools
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cad import coupons, rig
from cad.params import P

EXPECTED_CONTACT = {
    ("wheel80", "pinion40"),  # gear envelopes overlap by design (teeth mesh)
    ("servo", "pinion40"),    # pinion is pressed onto the servo spline
}
fails: list[str] = []


def check_bed_fit():
    beds = {"p2s": P.printers.p2s.bed, "x2d": P.printers.x2d.bed}
    for name, part in {**coupons.all_parts(), **rig.all_parts()}.items():
        bb = part.bounding_box()
        size = sorted([bb.max.X - bb.min.X, bb.max.Y - bb.min.Y])
        if any(s > min(beds["p2s"][:2]) - 10 for s in size):
            fails.append(f"{name} is too large for the beds: {size}")


def check_interference():
    asm = rig.assembly()
    for (a, pa), (b, pb) in itertools.combinations(asm.items(), 2):
        if (a, b) in EXPECTED_CONTACT or (b, a) in EXPECTED_CONTACT:
            continue
        common = pa & pb
        vol = sum(s.volume for s in common.solids()) if common else 0.0
        if vol > 1.0:
            fails.append(f"interference {a} x {b}: {vol:.1f} mm^3")


def check_gears():
    g = P.gears
    cd = g.module * (g.pinion.teeth + g.wheel.teeth) / 2
    if abs(cd - g.center_distance) > 1e-6:
        fails.append(f"center distance {g.center_distance} != module math {cd}")


def check_torque():
    a = P.arm
    payload = a.payload_g / 1000 * (a.reach / 10)
    self_weight = 9.0  # kg*cm, from the plan's torque table; replaced by CAD masses in Sprint 2
    spring_share = 0.6
    need = payload + self_weight * (1 - spring_share)
    have = P.servo.rated_torque_kgcm * P.joints[1].ratio * 0.9  # 10% spur-gear loss allowance
    print(f"shoulder torque: need {need:.1f} kg*cm, geared rating {have:.1f} kg*cm")
    if need > have:
        fails.append(f"shoulder torque {need:.1f} exceeds {have:.1f}")


def main() -> int:
    check_bed_fit()
    check_interference()
    check_gears()
    check_torque()
    if fails:
        print("FAIL\n  " + "\n  ".join(fails))
        return 1
    print("All checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
