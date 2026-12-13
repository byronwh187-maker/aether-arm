"""aether build: regenerate every printable part from aether.yaml.

Outputs (in out/):
  stl/<part>.stl              one file per printed part
  step/<part>.step            for CAD review and FEA
  plates/<printer>_<plate>.3mf  parts packed onto a build plate, ready for Bambu Studio
  renders/*.png               quick visual checks
  parts.csv                   part list with size, volume and printer
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from build123d import Mesher, Pos, Rot, export_step, export_stl

from cad import arm, coupons, rig
from cad.params import P

OUT = ROOT / "out"
GAP = 8.0

# Which printer and plate each part goes to (W2 step 5: fabrication agent's routing rules).
PLATES = {
    "p2s_day1_coupons": ["coupon_bearing_608", "coupon_bearing_6806", "coupon_axle_608", "coupon_axle_6806",
                         "coupon_inserts_screws", "coupon_gear_bore"],
    "p2s_day1_servo_gauges": ["gauge_servo_0p2", "gauge_servo_0p3", "gauge_servo_0p4",
                              "rig_shim_0p5", "rig_shim_1p0", "rig_shim_2p0"],
    "x2d_day2_gear_rig": ["rig_base_plate", "rig_servo_sled", "rig_hub", "rig_clamp_ring"],
    # Arm v0 (break days 4 to 6). Two-tone plan (ADR-013): black PETG-CF structure on the X2D,
    # brass/bronze PLA trim (guards, caps, covers, deck) on the P2S with its AMS.
    "x2d_day4_base_housing": ["base_housing"],
    "p2s_day4_base_deck": ["base_deck"],
    "x2d_day4_pod": ["pod_shell"],
    "p2s_day4_pod_lid": ["pod_lid"],
    "x2d_day4_turntable": ["platter", "spring_mast", "base_coupler_tube", "hub_base", "sled_base"],
    "x2d_day5_shoulder": ["shoulder_upright", "joint_coupler_shoulder", "hub_shoulder", "sled_shoulder"],
    "x2d_day5_upper_arm": ["upper_arm", "joint_coupler_elbow", "hub_elbow", "sled_elbow"],
    "p2s_day5_brass_trim": ["guard_shoulder", "guard_elbow", "medallion_shoulder", "medallion_elbow",
                            "upper_arm_cover", "forearm_cover"],
    "x2d_day6_forearm_wrist": ["forearm", "wrist_bracket"],
    "p2s_day6_gripper": ["gripper_base", "gripper_rack", "gripper_pinion"],
}

# Print orientation: rotate so the best flat face sits on the bed.
PRINT_ROT = {
    "spring_mast": Rot(90, 0, 0),      # on its side: teardrop bore points up, no supports
    "guard_shoulder": Rot(180, 0, 0),  # lid down, posts up
    "guard_elbow": Rot(180, 0, 0),
}


def bbox_size(part):
    bb = part.bounding_box()
    return bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z


def pack(names, parts, bed):
    """Simple shelf packing on the bed, origin at bed center. Returns placed parts."""
    placed, x, y, row_h = [], 0.0, 0.0, 0.0
    for n in names:
        p = parts[n]
        bb = p.bounding_box()
        w, d = bb.max.X - bb.min.X, bb.max.Y - bb.min.Y
        if x + w > bed[0] - 10:
            x, y, row_h = 0.0, y + row_h + GAP, 0.0
        if y + d > bed[1] - 10:
            raise ValueError(f"{n} does not fit on the plate; split the plate")
        dx = -bed[0] / 2 + 5 + x - bb.min.X
        dy = -bed[1] / 2 + 5 + y - bb.min.Y
        placed.append((n, Pos(dx, dy, -bb.min.Z) * p))
        x += w + GAP
        row_h = max(row_h, d)
    return placed


def main() -> int:
    parts = {**coupons.all_parts(), **rig.all_parts(), **arm.all_parts()}
    parts = {n: (PRINT_ROT[n] * p if n in PRINT_ROT else p) for n, p in parts.items()}
    for sub in ("stl", "step", "plates", "renders"):
        (OUT / sub).mkdir(parents=True, exist_ok=True)

    rows = []
    for name, part in parts.items():
        export_stl(part, str(OUT / "stl" / f"{name}.stl"), tolerance=0.02, angular_tolerance=0.1)
        export_step(part, str(OUT / "step" / f"{name}.step"))
        sx, sy, sz = bbox_size(part)
        printer = next((pl.split("_")[0] for pl, ns in PLATES.items() if name in ns), "any")
        rows.append([name, printer, round(sx, 1), round(sy, 1), round(sz, 1), round(part.volume / 1000, 1)])

    for plate, names in PLATES.items():
        printer = plate.split("_")[0]
        bed = getattr(P.printers, printer).bed
        mesher = Mesher()
        for n, p in pack(names, parts, bed):
            mesher.add_shape(p, linear_deflection=0.02, angular_deflection=0.1, part_number=n)
        mesher.write(str(OUT / "plates" / f"{plate}.3mf"))

    with open(OUT / "parts.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["part", "printer", "x_mm", "y_mm", "z_mm", "volume_cm3"])
        w.writerows(rows)
    print(f"Built {len(parts)} parts and {len(PLATES)} plates into {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
