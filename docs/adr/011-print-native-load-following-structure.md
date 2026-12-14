# ADR-011: Print-native, load-following structure for every structural part

- Status: accepted (2026-12-13), standing rule for all future iterations
- Owner: mechanical-design, checked by mechanical-analysis
- Revisit when: FEA (Sprint 4) shows where the real stress sits

## Context

Arm v0's first CAD used flat plates and boxes with constant cross-sections. That looked rough, wasted mass, and ignored what 3D printing can do. Mass at the tip is the costliest mass, because every gram is multiplied by its distance from the shoulder.

## Decision

Every structural part follows these rules (helpers in `cad/organic.py`):

1. **Follow the bending moment.** A cantilever's moment grows linearly from the tip to the root, so section depth grows as the square root of the moment (`moment_depth`). No constant cross-section along a span.
2. **Organic outlines.** Concave corners get fillets for stress relief; convex corners get rounds. Rounded edges also mean no sharp carbon-fiber corners for small hands (`smooth`).
3. **Truss webs.** Flat webs get Warren-truss windows: the chords follow the outline and the diagonals carry the shear (`truss_windows`).
4. **Semi-monocoque links where there is room.** Skin, perimeter wall and internal truss frames form a printed tub. A bolt-on cover closes it into a torsion box, and the wires run inside (`tub`, `truss_ribs`; the forearm is the first).
5. **Flanged edges** carry out-of-plane bending and torsion. Their height also follows the moment (`tapered_rim`).
6. **Fingers and short cantilevers** taper root to tip, with a skin on the working face and truss pockets behind it.
7. **Mass is gated.** `tools/check.py` fails if mass beyond the shoulder exceeds `arm.mass_budget_g`, if any joint exceeds `arm.torque_margin` of its geared rating, or if any part has degenerate geometry.
8. **Bases stay heavy.** Mass below the shoulder costs no joint torque and resists tipping, so the base is only trimmed for looks.

## Result of the first pass (same check, PETG-CF at 0.715 g/cm³ effective)

| Part | Before (g) | After (g) |
| --- | --- | --- |
| gripper base | 137.6 | 68.7 |
| gripper rack | 23.1 | 17.0 |
| forearm (+ cover) | 43.9 | 37.9 + 8.3 |
| upper arm | 70.8 | 67.8 |
| shoulder upright | 65.3 | 60.3 |
| platter | 55.9 | 43.7 |
| all printed parts | 749.6 | 645.2 |

The "after" figures are already at the longer links of ADR-012. The arm mass beyond the shoulder, servos and gears included, fell from 598 g to about 520 g.

## Consequences

- The plates under a joint module stay 6 mm, because the bearing tower and servo sled sit on them. Those plates get lighter through their outline and windows instead.
- Two shapes that are exactly tangent leave zero-length edges that 3MF export rejects. The check now catches this; offset a radius by 1–2 mm to avoid it.
