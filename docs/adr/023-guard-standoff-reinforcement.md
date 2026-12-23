# ADR-023: Gear guard standoffs: taper, flared root, buttress into the lid

Status: accepted, 2026-12-22. Amends ADR-013 (gear guard).

## Context
The printed guards (day 5 brass trim, PLA) broke at every standoff. Each post was a plain 6 mm column, about 40 mm
long, butted onto the 1.8 mm edge of the skirt with no transition. The bending from a long cantilever peaks right
at that joint, and printed lid-down the joint is a few layers of contact on a thin wall. The insert hole at the foot
also left a 0.9 mm wall.

## Decision (ADR-011 load-following)
- **Taper:** each post widens steadily from the 6 mm foot (kept for 9 mm, where the plate's flanged lobe wraps it) to 10 mm, matching the bending moment that grows toward the root.
- **Flared root:** a 7 mm cone flares to 15 mm at the skirt, with no step and no sharp corner.
- **Buttress:** the flare's full width carries on up the outside of the skirt and fuses with the lid, so the post's load goes into the lid, not into the skirt edge. It is clipped clear of the gear clearance zone. Printed lid-down it has no ledge and no overhang.
- **No insert:** M3 x 12 screws thread straight into a 2.6 mm pilot (1.7 mm wall instead of 0.9 mm).
- **Plates unchanged:** the posts' plate interface (6 mm foot, clearance hole) is untouched, so the printed housing, upright and upper arm still fit.
- Print with 4 walls.
