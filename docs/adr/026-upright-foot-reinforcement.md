# ADR-026: Shoulder upright root reinforced

Status: accepted, 2026-12-23. Builds on ADR-025 (foot lugs).

## Context
Byron flagged the upright's foot as thin for the arm's main bending root. The foot plate, the gussets running into it, and the joint to the extended lugs all carry the whole arm's moment into the platter. The foot was 6 mm thick, with two 4 mm gussets of 22 mm reach and nothing tying the lugs back to the plate.

## Decision (`base.upright_foot` in aether.yaml)
- **Foot plate:** 8 mm thick (was 6), except under the servo sled, where it stays 6 mm so the sled still clears.
- **Inner gussets:** 6 mm thick (was 4), with a 30 mm quarter-ellipse reach (was 22). There is one each side of the sled, kept clear of the sled's footprint.
- **New outer webs:** full plate thickness (6 mm), in the plate's own plane. They run from each side edge of the plate down and out onto the lugs, 28 mm tall, with a concave quarter-ellipse edge. They sit behind the bolts (world y 24 to 30; the bolt heads and key columns end at y 22.5), so the lugs bend with the plate instead of hinging at its edge.
  - A first try put 4 mm fins at the lug ends, but they were past the plate edge and tied into nothing; the close-up render caught it.
- **Lugs:** they now run x -57 to 55, with 6 mm rounded corners in plan, so the whole foot stays inside the platter (furthest point r 62.4 of 65).
- **Bolt access:** each of the 4 foot bolts keeps a 7 mm clear column straight up, so no web can grow into the head or the hex key.
- **Foot screws:** M3 x 12 (8 mm foot + 4 mm into the platter insert), was M3 x 10.

## Consequences
- Reprint the shoulder upright. The platter is unchanged by this ADR.
- All checks pass. The extra material is below the shoulder axis, so torque about the shoulder is unchanged.
