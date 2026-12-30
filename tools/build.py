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
    "x2d_day2_gear_rig": ["rig_base_plate", "rig_hub", "rig_clamp_ring"],   # rig sled + shim: x2d_sled_reprint
    "x2d_sleds": ["sled_base", "sled_shoulder", "sled_elbow", "rig_servo_sled", "pinion_shim"],   # every sled lives here (ADR-022)
    # Arm v0 (break days 4 to 6). Two-tone plan (ADR-013): black PETG-CF structure on the X2D,
    # brass/bronze PLA trim (guards, caps, covers, deck) on the P2S with its AMS.
    "x2d_day4_base_housing": ["base_housing"],
    "p2s_day4_base_deck": ["base_deck", "spring_cover"],
    "p2s_day4_pod_lid": ["pod_lid"],                                # ADR-035
    "p2s_day4_pod_crown": ["pod_crown", "pod_duct"],
    "p2s_day4_fan_gauge": ["fan_gauge"],
    "p2s_day4_feet": [f"foot_{i + 1}" for i in range(6)],
    "x2d_day4_turntable": ["platter", "spring_mast", "base_coupler_tube", "hub_base", "retainer_base", "pan_stop"],
    "x2d_day5_shoulder": ["shoulder_upright", "joint_coupler_shoulder", "hub_shoulder", "retainer_shoulder"],
    "x2d_day5_arm_links": ["upper_arm", "upper_arm_eyelet"],                     # ADR-032; the forearm has its own plate: x2d_forearm (ADR-034)
    "x2d_day5_elbow_drive": ["joint_coupler_elbow", "hub_elbow", "retainer_elbow"],
    "p2s_day5_guard_lids": ["guard_lid_shoulder", "guard_lid_elbow"],
    "p2s_day5_brass_trim": ["guard_shoulder", "guard_elbow"],
    "p2s_gauge_brass": ["gauge_sun"] * 2 + ["gauge_bezel"] * 2 + ["gauge_planet"] * 6,       # ADR-037: two joint gauges, one plate per colour
    "p2s_gauge_sun": ["gauge_sun"] * 3,                      # rev. 2 tangs (Dec 30): two and a spare
    "p2s_gauge_copper": ["gauge_pipe"] * 2 + ["gauge_planet"] * 6,
    "p2s_gauge_black": ["gauge_keeper"] * 2,
    "p2s_gauge_red": ["gauge_pointer"] * 2,
    "p2s_gauge_clear": ["gauge_lens"] * 2,
    "p2s_day5_forearm_hatch": ["forearm_hatch"],
    "x2d_day6_wrist_gripper": ["wrist_bracket", "gripper_base", "gripper_deck"],
    "p2s_day6_gripper": ["gripper_pinion", "gripper_rack_a", "gripper_rack_b", "gripper_finger_a", "gripper_finger_b"],
    "p2s_day6_gripper_cover": ["gripper_cover"],
}

# Print orientation: rotate so the best flat face sits on the bed.
NO_FINISH = {"pod_lid", "pod_crown", "pod_duct", "fan_gauge", "forearm_hatch",
             *[f"gauge_{k}" for k in ("keeper", "sun", "planet", "pointer", "bezel", "lens", "pipe")]}   # carry their own chamfers; snap and pin edges must stay as drawn

PRINT_ROT = {
    **{n: Rot(180, 0, 0) for n in ("pod_lid", "pod_crown", "pod_duct", "fan_gauge")},     # upside down: no supports (ADR-035)
    **{f"gauge_{k}": Rot(180, 0, 0) for k in ("sun", "planet", "pointer", "bezel")},     # front face down (ADR-037)
    "forearm_hatch": Rot(180, 0, 0),   # inner face down, blister up: no supports (ADR-036)
    "spring_mast": Rot(90, 0, 0),      # on its side: teardrop bore points up, no supports
    "guard_shoulder": Rot(180, 0, 0),  # skirt top down, posts up (ADR-029: the lid is its own part)
    "guard_elbow": Rot(180, 0, 0),
    **{n: Rot(0, -90, 0) for n in ("gripper_base", "gripper_deck", "gripper_rack_a", "gripper_rack_b", "gripper_cover")},   # back face down
    "gripper_pinion": Rot(180, 0, 0),  # tooth face down, hub up: no overhanging teeth
    "spring_cover": Rot(90, 0, 0),     # flat
    "pan_stop": Rot(180, 0, 0),        # flange on the bed, lip up (45 deg inner cone carries the lip)
}


def _meshes_ok(part) -> bool:
    import tempfile
    try:
        m = Mesher()
        m.add_shape(part, linear_deflection=0.02, angular_deflection=0.1)
        with tempfile.NamedTemporaryFile(suffix=".3mf") as tf:
            m.write(tf.name)
        return True
    except Exception:  # noqa: BLE001
        return False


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
    # DFMA edge finishing (ADR-018): convex fillets + first-layer chamfer, in print orientation, cached
    import time

    from cad import finish
    finished, report = {}, []
    log = OUT / "build_progress.log"     # live diagnostic: `tail -f out/build_progress.log`
    log.parent.mkdir(parents=True, exist_ok=True)
    log.write_text("")
    for i, (n, p) in enumerate(parts.items(), 1):
        bb = p.bounding_box()
        t0 = time.time()
        if n in NO_FINISH:
            q, st = Pos(0, 0, -bb.min.Z) * p, {"filleted": 0, "convex": 0, "chamfered": 0, "bed": 0, "mode": "as drawn"}
        else:
            q, st = finish.finish(n, Pos(0, 0, -bb.min.Z) * p)
        line = (f"[{i}/{len(parts)}] {n}: {st['filleted']}/{st['convex']} convex filleted, "
                f"{st['chamfered']}/{st['bed']} first-layer chamfered, {st['mode']}, {time.time() - t0:.1f} s")
        print(line, flush=True)
        with open(log, "a") as fh:
            fh.write(line + "\n")
        if not _meshes_ok(q):   # the real 3MF mesher is the judge: fall back until the part meshes cleanly
            fb, _ = finish._do_finish(n, Pos(0, 0, -bb.min.Z) * p, bed_only=True)
            q, st = (fb, {**st, "filleted": 0, "mode": "chamfer only (mesh)"}) if _meshes_ok(fb) else \
                (Pos(0, 0, -bb.min.Z) * p, {**st, "filleted": 0, "chamfered": 0, "mode": "unfinished (mesh)"})
            with open(log, "a") as fh:
                fh.write(f"    {n}: fell back to {st['mode']}\n")
        finished[n] = q
        report.append((n, st))
    parts = finished
    with open(OUT / "finish_report.md", "w") as fh:
        fh.write("| Part | Convex edges filleted | First-layer edges chamfered | Mode |\n| --- | --- | --- | --- |\n")
        for n, st in report:
            fh.write(f"| {n} | {st['filleted']} of {st['convex']} | {st['chamfered']} of {st['bed']} | {st['mode']} |\n")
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

    from tools.print_mesh import write_forearm
    write_forearm()                    # adds the sloped ceilings, rewrites its STL and x2d_forearm.3mf

    with open(OUT / "parts.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["part", "printer", "x_mm", "y_mm", "z_mm", "volume_cm3"])
        w.writerows(rows)
    print(f"Built {len(parts)} parts and {len(PLATES)} plates into {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
