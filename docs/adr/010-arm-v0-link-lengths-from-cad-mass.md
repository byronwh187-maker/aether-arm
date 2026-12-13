# ADR-010: Arm v0 link lengths set from CAD mass (120 mm upper arm, 100 mm forearm)

- Status: accepted (2026-12-13)
- Owner: mechanical-analysis, with systems-integrator
- Revisit when: the gear rig confirms real output torque, or the shoulder spring (ADR-003) is fitted

## Context

The first arm v0 CAD used a 150 mm upper arm and 130 mm forearm. `tools/check.py` now computes the shoulder and elbow torque from the CAD part volumes (PETG-CF at 1.30 g/cm3 with a 0.55 fill factor) plus vitamin masses (servo 55 g, brass pinion 18 g, aluminum gear 21 g). The estimate assumes the worst case: the arm stretched out level with a 300 g payload.

| Upper arm / forearm (mm) | Reach to tip (mm) | Shoulder need, spring on (kg·cm) | Elbow need (kg·cm) |
| --- | --- | --- | --- |
| 150 / 130 | 448 | 19.9 (fails) | 16.3 |
| 130 / 110 | 394 | 17.1 | 14.1 |
| **120 / 100** | **368** | **15.9** | **13.1** |
| 120 / 90 | 354 | 15.2 | 12.1 |

The geared rating is 18.0 kg·cm (10 kg·cm rated × 2 ratio × 0.9 gear efficiency).

## Decision

Use a 120 mm upper arm and 100 mm forearm, with a 45 mm wrist bracket and 45 mm jaws. Reach to the gripper tip is 368 mm, still above the 300 mm design reach, and the shoulder keeps about 12% margin with the spring.

## Consequences

- Without the spring, the shoulder needs 23.2 kg·cm at full stretch with 300 g (19.5 with 200 g, 17.7 with 150 g). That is above the rated torque but well under the geared stall of about 54 kg·cm. Until the spring anchor is added in v0.1, keep loads at or under 150 g at full stretch, or work with the elbow bent.
- The check fails CI if any future change pushes either joint over the rating.
