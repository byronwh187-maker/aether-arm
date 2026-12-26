# ADR-025: Shoulder upright foot bolts on lugs outside the body

Status: accepted, 2026-12-23. Supersedes the foot bolt layout in ADR-011/013.

## Context
Checking the shoulder assembly sequence for the Dec 23 instructions turned up two problems.
- **Foot screws:** 3 of the 4 could not be fitted from above. The head at (-38, 11) sat under the servo sled. The two at y = 23 sat against the upright plate, under its flange and gussets, so even a 2.5 mm key could not get in.
- **Assembly order:** the shoulder hangs low over the platter centre. That covers every possible platter-to-coupler-tube screw position (ADR-024), so the platter has to be screwed to the tube before the upright goes on. The foot screws must therefore go in from above.

## Decision
- The foot plate runs out past both sides of the upright as bolt lugs (`UPRIGHT_FOOT_LUGS`, x -57 to 52).
- The 4 M3 x 10 go down through the lugs at (-51, 8), (-51, 19), (46, 8), (46, 19) into the platter's inserts. A probe check confirms 80 mm of clear access straight above each head.
- The plate root, gussets and flange are unchanged, so torque and mass are as before.

## Consequences
- Reprint the shoulder upright (x2d_day5_shoulder). The platter is being reprinted for ADR-024 anyway, with its inserts at the new positions.
- Assembly order: platter onto the tube, then the mast (from below, before the platter goes on), then the upright from above.
