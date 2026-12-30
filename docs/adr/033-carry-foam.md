# ADR-033: Travel in a soft duffel with a cut-foam insert

Status: accepted by Byron as an approach (option D), 2026-12-25. Foam not yet ordered or tested.

- The arm travels assembled, folded on its side: pan 0, shoulder 90, elbow 90, wrist pitch 90, spring cord unhooked. That is 378 x 207 x 155 mm, collision-checked and inside every joint limit. Taking the arm off the base saves almost nothing, because the base is 150 mm wide.
- Seven waterjet-cut polyethylene layers in stocked thicknesses (0.875, 1.125 and 2.25 in) glue into a tray and a cap: 17.0 x 10.25 x 7.75 in. Foam steps sit under the base, forearm and elbow. Walls are at least 23 mm.
- `tools/carry_foam.py` makes the cut files and checks fit, insertion path, webs and wall thickness.
- Cabin only. It protects from knocks, not from crushing.
- Rejected: Apache 4800 (too wide for a carry-on), Pelican 1507 (cost), plywood (time), MyCaseBuilder (12 to 15 business days).
