# ADR-029: Gear guard splits into a ring and a lid

Status: accepted, 2026-12-23. Revises ADR-013 and ADR-023 (guard).

## Context
Byron pointed out that the strengthened guard (ADR-023) could not be fitted around the 80T gear.
- **No way on:** the one-piece guard had a lid ring (inner diameter 48.4) smaller than the gear (65.6), so it could not go on after the gear. Its three posts at r 35.3 reached in to r 27.8, under the gear rim, so the gear could not be put in after the guard either.
- **Rubbing:** the posts' flared tops ended exactly at the gear face, so the gear rim also sat on them with zero clearance. The interference check accepted touching faces.

## Decision
- **Split at the lid plane.** The **ring** is the posts, skirt and buttresses. The **lid** is the lid ring and the pinion chimney, with 3 bosses.
- **Ring:** fits before the gear with 3 M3 x 12 from the back, as before. The gear drops in through its open top.
- **Lid:** fits after the coupler and mesh with 3 M3 x 10 down into 2.6 mm pilots in the buttress tops (r 38.5, outside the skirt).
- **Gear clearance:** nothing of the guard within 0.8 mm under the gear face inside the skirt (`guard.gear_gap`). A probe confirms the gear's path from above to its seat is clear.
- **Link clearance:** the lid screw heads sit 4.7 mm below the link plate.

## Consequences
- **Print:** 2 rings and 2 lids on the brass-trim plate (the Dec 22 guards weren't printed yet).
- **Assembly order per joint:**
  1. Bearing.
  2. Hub.
  3. Top hat (ADR-027).
  4. Guard ring.
  5. Gear.
  6. Coupler and clamp screws.
  7. Sled, servo and pinion; set the mesh.
  8. Guard lid.
  9. Medallion.
  10. Link.
- **Checks:** all pass. 576 g beyond the shoulder (budget 580).
- **Lesson:** add an insertion-path check for parts that must pass each other during assembly, not just a check of the assembled pose.
