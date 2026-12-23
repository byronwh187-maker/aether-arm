# ADR-027: Axial retention of the joint rotors

Status: accepted, 2026-12-23.

## Context
Byron asked what stops each joint's rotor (hub, 80T gear, coupler, link) from sliding out of the 6806 bearing. Tracing the load paths in the model:
- **Push in (toward the plate):** hub shoulder -> inner race -> balls -> outer race -> pocket step. This was fine.
- **Pull out:** nothing positive held it.
  - The hub axle is pressed into the inner race at 0.05 mm interference, so only friction holds it.
  - The outer race is a snug push fit and nothing sits on it, because the hub flange is 1 mm above.
- **Shoulder and elbow:** the gear-guard lid is 0.8 mm above the 80T rim. That's a backstop by accident.
- **Pan:** the deck is 13.5 mm above the base gear. Lifting the arm by the platter could pull the hub out of the bearing.

## Decision
- **Axle retainer cup (all three joints).** A printed cup sits over the end of the hub axle below the bearing (`hub.retainer`).
  - Its rim (r 15.2 to 16.5) bears on the inner race only.
  - 3 M3 x 8 go up through its 3 mm floor into 3 new heat-set inserts in the axle end (r 11.25, at 30/150/270 deg).
  - The inner race is clamped between the hub shoulder and the cup, so the hub can't move in the bearing either way.
  - It fits the existing 34 mm bore under the pocket with 0.5 mm radial clearance and keeps the 14 mm wire bore open.
  - It goes on from the back face: up through the base floor hole, and behind the medallion on the shoulder and elbow. A probe check confirms the hex-key columns are clear.
- **Pan stop ring.** A ring hangs under the deck (`base.pan_stop`) and stops 0.8 mm above the base 80T rim, the same job the guard lids do on the other joints.
  - It's held by 3 M3 x 6 up through its flange into 2.6 mm pilots in the deck underside. In an already-printed deck, drill the pilots using the ring as the guide.
  - It prints flange-down; a 45 degree inner cone carries the lip.
- **Optional:** a few drops of medium CA glue round each outer race at assembly, to stop creep under the bending moment.

## Consequences
- **Reprint:** the 3 hubs (new axle-end inserts). **New prints:** 3 cups and the pan stop ring. No printed plate changes.
- **Hardware per joint:** +3 inserts, +3 M3 x 8. Pan: +3 M3 x 6.
- **Assembly order:**
  1. Bearing.
  2. Hub pressed in from the front.
  3. Cup and screws from the back.
  4. Gear, coupler and clamp screws as before.
  5. Medallion last.
- **Checks:** all pass. Mass beyond the shoulder is 574 g of 575: the elbow cup is in the moving mass.
