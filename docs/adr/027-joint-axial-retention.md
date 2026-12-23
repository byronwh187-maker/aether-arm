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

## Decision (revised Dec 23, 02:10: top hat)

Byron pointed out that the first cup only clamped the inner race: a pull-out still went through the balls into the outer race's push fit in the pocket. The retainer is now a top hat. Its tube runs from the axle end down the 34 mm bore to a flange on the plate's back face, so the pull-out load goes into the plate itself.

- **Top hat:** tube r 15.0-16.5 (diamond lightening windows), rim on the inner race, inner floor 2.5 mm with 3 M3 x 8 into the axle end, flange r 18.5 x 2 mm, 0.4 mm off the back face. Bearing annulus on the plate r 17-18.5. The inner floor prints on a 0.4 mm sacrificial skin (a full bridge across the tube), opened with a knife.
- **Medallions** (shoulder, elbow) stand off on 3 printed 3 mm spacers (OD 5, clear of the flange's path), M3 x 10 countersunk. The gaps between spacers keep the shoulder's cable path to its notch.
- **Base:** the flange sits under the housing floor, 5.6 mm above the table (feet are 8 mm).
- **Mass:** the elbow's top hat adds 2 g beyond the shoulder (576 g). The budget goes 575 -> 580; the torque gate passes at 16.1 of 16.2 kg cm, spring 69%.

Original decision, kept where not replaced above:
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

## Next revision: a bearing at each end of the joint (Byron, Dec 23)
Byron's review: the top hat should also have carried a second bearing, so each joint is supported at both ends instead of by one 7 mm bearing plus a plastic thrust face. Agreed; this is the better design and is the plan for the next revision of each joint plate.
- Back pocket: a second 6806 in a 42.2 mm pocket counterbored into the plate's back face (the 52 mm tower leaves a 5 mm wall). Bearing spacing about 36 mm, against 7 mm today, so tilt play and the moment on each bearing drop sharply.
- The top hat becomes a 30 mm sleeve carrying the second inner race. The same 3 screws clamp both inner races between the hub shoulder and the sleeve's flange. Each outer race sits on its own pocket shoulder, giving a back-to-back pair that holds both axial directions with no plastic thrust face. The wire bore stays open.
- Cost: +20 g per joint. At the elbow that is beyond the shoulder, about +0.3 to 0.4 kg cm at the shoulder, over today's 16.2 limit. Either use a lighter back bearing at the elbow (e.g. 6805, 25 x 37 x 7) or find the mass elsewhere.
- Printed parts it touches: the plates (base housing, shoulder upright, upper arm). The shoulder upright is being reprinted for ADR-026 anyway, so the shoulder could take it now.
