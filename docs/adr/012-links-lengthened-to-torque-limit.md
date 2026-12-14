# ADR-012: Links lengthened to the torque limit (130 mm upper arm, 115 mm forearm)

- Status: accepted (2026-12-13); supersedes the lengths in ADR-010
- Owner: mechanical-analysis, with systems-integrator
- Revisit when: the shoulder spring is fitted (v0.1) or the gear rig measures real output torque

## Context

The ADR-011 weight pass took about 80 g off the arm beyond the shoulder. That freed torque, which we spend on reach. The design limit is 90% of the geared rating (`arm.torque_margin`), so 16.2 kg·cm, with the arm stretched out level and a 300 g payload.

| Upper arm / forearm (mm) | Reach to tip (mm) | Shoulder need, spring on (kg·cm) | Elbow need (kg·cm) |
| --- | --- | --- | --- |
| 120 / 100 (ADR-010) | 368 | 15.0 | 11.7 |
| 130 / 110 | 388 | 15.9 | 12.3 |
| **130 / 115** | **394** | **16.1** | **12.6** |
| 135 / 110 | 394 | 16.2 | 12.3 |
| 140 / 115 | 404 | 16.6 (over) | 12.6 |

## Decision

Use 130 / 115 mm. It gives the same reach as 135 / 110 with a little more margin, and puts more length on the forearm, where the semi-monocoque shell is efficient.

## Consequences

- Reach goes from 368 to 394 mm. Mass beyond the shoulder is 523 g against a 530 g budget.
- Without the spring, the shoulder needs 22.6 kg·cm at full stretch with 300 g, against the 18.0 rating (the geared stall is about 54). Until v0.1, keep loads at or under about 180 g at full stretch, or work with the elbow bent.
- The shoulder now sits at the limit. Any added mass beyond the shoulder fails CI unless something else gets lighter, or the spring raises the limit.
