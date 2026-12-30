# ADR-032: Straight one-piece box links, elbow module flipped

Status: accepted (layout approved by Byron), 2026-12-25. Parts not yet printed or measured. Replaces the ADR-011/013 upper arm and forearm.

## Context
Byron asked for the forearm on the other side of the upper arm for better torque balance, a straight upper arm with no step in the load path, more torsional stiffness, and everything else unchanged. The old upper arm could not simply be mirrored: its shell and its bearing tower would then point in opposite directions and could not print without supports.

## Decision
- **Upper arm:** one straight box, 16 mm deep, printed outer face down. The elbow servo nests in an open bay inside that depth, and the tower and shoulder bolt face point up. Two spines run from the four coupler screws through the spring-post inserts to the bay's corners. The bay's 20 mm side walls carry on to a flared tower root. The roof is 6 mm under the coupler.
- **Forearm:** the same construction. The wrist-pitch servo nests in the box and faces back toward the centre line. Two closed side cells flank a cable corridor with a small hatch.
- **No bolt-on covers.** `upper_arm_cover` and `forearm_cover` are retired. The box closes itself with short roof bridges.
- **Spring post** is its own part (2 M3 x 10 into inserts); it would otherwise stick out of the face on the bed.
- **Elbow direction** is -1 in `aether.yaml`, because the servo faces the other way. Joint signs are unchanged.
- **Elbow limits** are -50 to 135 deg, and `elbow_floor` raises the lower limit as the shoulder leans forward. `ArmBus` refuses targets below it.
- **2D profiles** are combined as polygons and refitted with lines and arcs. Chained offsets left micron edges, and splines made the kernel misread volume by up to 10 %.

## Results (calculated; E = 3 GPa assumed, voxel FEA at 1 mm, solid walls and 18 % stiff core)
| | Old | New |
| --- | --- | --- |
| Gripper off the pan centre line | 164 mm | 31 mm |
| Upper arm twist at 1 N·m | 0.85 deg (cover glued) to 1.74 deg (no cover) | 0.51 deg |
| Upper arm twist in normal use | 0.50 to 1.12 deg | 0.12 deg |
| Forearm twist at 1 N·m | 0.25 deg (cover glued) to 3.5 deg (no cover) | 0.45 deg |
| Highest von Mises stress, normal use | 3.5 to 4.5 MPa | 1.5 MPa |
| Estimated printed mass, upper arm / forearm with covers | 119 / 80 g | 118 / 73 g (with post and hatch) |

The old solver runs stopped at the iteration limit, so the old upper arm figures are slightly flattering. A glued cover is an upper bound: the real one had three M2 screws.

Checks: interference; full joint sweeps on the real meshes; driver, plug, servo and sled access; bridges 23 mm at most; watertight meshes; torque and spring gates; simulated 300 g pick (shoulder 13.4 of 18 kg·cm). `tools/check.py` now runs the access, bridge and mesh checks every time.

## Consequences
- **The mass model is optimistic.** `check.py` uses 0.55 effective fill. With solid 2 mm walls and 25 % infill, the arm is about 720 g beyond the shoulder, not 568 g, for the old and new designs alike. That puts the stretched-level shoulder load at 300 g near 19 kg·cm against the 18 rating, or about 230 g payload at the 16.2 limit, and spring balance near 56 %. Weigh the printed parts, then correct the density, spring post position and payload together. The gate is left unchanged until there is a measurement.
- Carry moves in the simulated pick take at least 0.6 s; a 0.34 s lift briefly exceeded the shoulder rating.
- `elbow_floor` assumes a straight wrist. A bent wrist can still reach the base or table.
- Combined shoulder bearing load rises about 13 %, because the arm's weight no longer offsets the spring's side pull. This strengthens the case for the second bearing (ADR-027).
- Reused unchanged: elbow coupler, hub, top hat, sled, guards, medallion, wrist bracket and gripper.
