# Build log

| Date | Entry |
| --- | --- |
| 2026-12-13 | Plan approved. Tier 1 ordered: Amazon (servos, driver board, power supply, inserts, screws, bearings, lazy-Susan bearing, AS5600 encoders) and ServoCity (3 x 2305-0025-0040 brass 40T pinions, 3 x 2302-0032-0080 aluminum 80T gears). Repo created; day-1 and day-2 print plates generated. |
| 2026-12-13 | Arm v0 CAD (branch `sprint2-arm-v0`): 19 printed parts across 7 plates for days 4 to 6. Checks pass: bed fit, no unexpected interference, gear math. Torque from CAD mass made the links shorter, 120/100 mm (ADR-010): shoulder needs 15.9 of 18.0 kg·cm with the spring, elbow 13.1; reach to tip 368 mm. The shoulder spring anchor is still to come (v0.1). |
| 2026-12-13 | Design refinement (ADR-011): print-native, load-following structure. Moment-tapered links, organic outlines, Warren-truss webs, semi-monocoque forearm with bolt-on cover, truss fingers. Printed mass 750 to 645 g; gripper base 138 to 69 g; arm beyond shoulder 598 to 523 g. Freed torque spent on reach (ADR-012): links 130/115 mm, reach 394 mm, shoulder 16.1 of 16.2 kg·cm limit. Check now gates torque margin, mass budget and degenerate geometry. |
| 2026-12-13 | v0.1 (ADR-013): zero-length shoulder spring on a printed mast (75% balance), brass gear-guard drums and gear-motif medallions, upper arm closed into a shell with internal cable route, two-tone print plan. Links 150/130 mm, reach 428 mm, shoulder 16.0 of 16.2 kg·cm, mass beyond shoulder 552 of 560 g. Spring to order. |
| 2026-12-13 | Spring search: no stock 1.15 N/mm spring is short enough with enough stretch (energy limit ~0.9 J). Re-rigged for the stock Century 80622 (0.89 N/mm): guide at 22.9 mm, 12 mm bore, 3 mm pin, 70% balance. Links 140/125 mm, reach 414 mm, shoulder 15.9 of 16.2 kg·cm. |
| 2026-12-13 | Ordered 3 × Century Spring 80622 (1 for the shoulder, 2 spares / pick the best-balancing one). |
| 2026-12-13 | Servo driver (ADR-014): pure-Python STS3215 protocol, mock bus, joint-level safety layer (limits, gear ratio, single-turn guard, 30% torque), `aether servo` CLI. Tested on the mock; hardware bring-up when the servos arrive. |
| 2026-12-13 | Calipers, hand and power tools on hand in CA; all filament on hand. Structure must be PETG-CF (or plain PETG), not PLA: constant spring and clamp loads creep PLA. Hardened nozzle on the X2D for CF; dry CF first. Weigh printed parts to re-run the torque check. |
| 2026-12-13 | Integration ladder rung 2: `aether viewer` exports an interactive three.js model from the CAD (orbit, articulate, range sweep, pick-and-place demo, table/base warning). Kinematics checked: shoulder forward limit -53 deg with a straight arm, -87 deg with the elbow folded; forearm folds past the upper arm freely. Development and integration plan written (docs/integration-plan.md). |
| 2026-12-13 | Electrical (ADR-015): two bus chains (A base+shoulder, B elbow..gripper), 5 A fuse and latching e-stop on +12 V, harness as code (`aether harness`). Peaks: chain A 1.41 A, chain B 2.41 A, total 3.82 A vs 5 A board. Cables from CAD routes: 300/300/900/900/150/300 mm. |

## Measurements to record on day 1

| Item | Value | Notes |
| --- | --- | --- |
| Best 608 pocket (notches) | | |
| Best 6806 pocket (notches) | | |
| Best 608 axle peg (notches) | | |
| Best 6806 axle peg (notches) | | |
| Best M3 insert hole (mm) | | |
| Best gear-bore boss (notches) | | |
| Best servo gauge clearance (mm) | | |
| Servo spline offset from body center (mm) | | |
| Brass 40T gear thickness (mm) | | |
| Aluminum 80T gear thickness (mm) | | |

## 2026-12-13 Physics simulation (rung 3)
- MuJoCo model exported from the CAD: 11 bodies, 6 joints, spring as a zero-length tendon. CoACD convex pieces for concave parts; the first export took 4.5 min, later runs use the cache.
- T1 statics match the hand calc (shoulder 16.5 vs 15.9 kg·cm). T4 pick-and-place lifts and places the 300 g box (1 mm error). Sustained shoulder torque is 14.3/18 kg·cm.
- Fix on the way: a single convex hull over the gripper filled the jaw gap, so the first pick test pushed the box away instead of grasping it.
- Assumptions listed in docs/sim/assumptions.md; the biggest is that unpowered servos free-wheel (worst case).

## 2026-12-13 Rear electronics pod, single plug (ADR-017)
- New `cad/pod.py`: pod shell (PETG-CF) and domed brass lid. The base gains a pass-through, attach holes and INA219 card guides. Footprint 236 × 150 mm.
- Single 12 V plug through a GX16 inlet; 5 A servo fuse + 2 A Pi fuse; buck into the Fusion HAT+. The CanaKit wall wart is retired.
- INA219 per chain: 44% / 75% of range at peak. Same stock cables as before: only the red wire of W1 and W3 is looped through a sensor.
- `check.py`, harness, the sim gates (T3 78% free) and 14 tests pass. Viewer republished with the pod.

## 2026-12-13 DFMA pass (ADR-018)
- Base and electronics bay merged into one printed housing; 6 separate press-in feet so it prints flat.
- Screwless servo-board cradle, zip-tie anchors, bay lid locating lip, forearm cable channel (bug: the ribs blocked the wrist cables).
- Edge finishing in the build: convex fillets, first-layer chamfers; crash-safe per-part worker with fallback.
- Schedule: home Dec 20 evening, fly out Dec 27 morning. Build days Dec 21-26. AI runs locally first, cloud when needed.
- Housing redrawn from scratch as one part (one outline, floor, wall, bulkhead); deck and lid meet on the bulkhead. Viewer republished; sim gates pass (T4 1 mm placement); 14 tests pass.

## 2026-12-13 Rung 4: live MuJoCo physics in the viewer (ADR-019)
- Official MuJoCo WebAssembly loads the exact sim model in the browser. Sliders command the servos; gauges for torque, spring, chain currents and contacts; pick-and-place, payload, spring and power-cut toggles.
- Tested in headless Chrome: the demo grips and carries the box, and the power cut drops the arm. A 51 s mesh-unpacking stall was fixed by bundling the meshes.

## 2026-12-13 Rung 5: software in the loop (ADR-020)
- SimTransport: the unchanged Feetech driver and ArmBus run against the MuJoCo arm; `aether servo --sim` keeps state between commands.
- Six SIL tests pass. Findings: zero first; hold the lower joints before moving the shoulder; elbow -85 at the zero pose hits the table.

## 2026-12-15 Rung 6 started: first real STS3215 on the bench (NJ)
- Laptop (Windows, COM3) -> Waveshare Bus Servo Adapter (A), jumper B -> one STS3215 at 12.1 V, 36 C.
- scan, status, center, jog, move, the single-turn guard and relax all behave as in the SIL rehearsal; same commands with --port instead of --sim.
- Fixes found on the bench: relax now skips servos not on the bus; new `aether servo regs <id>` dumps the registers.
- Still to measure: back-drive torque of an unpowered servo (sim assumption 2 kg*cm), load and current at a known torque.

## 2026-12-20 Servo fit gauges (P2S, PLA)
- Best fit: 1 notch = 0.2 mm clearance. tolerances.slip_fit 0.30 -> 0.20 (used only for servo pockets). Recheck in PETG-CF on the X2D with the gear-rig sled.
- Print guide corrected: gauges carry 1, 2, 3 notches for 0.2, 0.3, 0.4 mm. Spline offset: measure end-to-spline-edge from both ends, offset = (a2 - a1)/2.
- Gears measured: both 0.235 in = 5.97 mm (estimate was 5.0). gears.thickness_estimate updated; hub bosses, clamp rings and guard heights regenerate.
- Spline offset measured: 0.45 in = 11.43 mm (estimate 10.6). servo.spline_offset_y updated.

## 2026-12-21 608 bearing coupon (P2S, PLA) and gear stack problem
- 608 pocket: best at 3 notches. The bearing coupon steps are 0.0/0.1/0.2/0.3 mm for 1-4 notches, so +0.2 mm. tolerances.bearing_pocket 0.10 -> 0.20. 6806 coupon still to test (same parameter).
- 608 axle peg: best at 3 notches = -0.05 mm, which is the value already in tolerances.axle_on_bearing. Confirmed, no change.
- Gear problems found on the bench: the 80T wheel web near the bore is 0.125 in (3.18 mm), not the full 5.97 mm; the brass 40T spline pinion (OD ~33.6 mm) hits the STS3215 case, whose relief only clears about 0.43 in (10.9 mm). A spacer leaves too little spline engagement. Replacement under review: goBILDA 8mm REX servo shaft + 40T 8mm REX pinion, with a 608 under the pinion.

## 2026-12-21 Coupons, gear stage rework (ADR-021), files finalized
- M3 clearance: the 3.2 mm hole passes an M3 snugly, so small holes print true. The CAD keeps 3.4 (medium fit for screws that cross two printed parts into inserts).
- M2 tap: best = 1.8 (largest). fasteners.m2_tap 1.7 -> 1.8.
- Insert hole and gear-bore boss not tested; assumed 4.2 mm and 31.8 mm (unchanged) at Byron's call, consistent with the other results.
- Gear stage: goBILDA REX servo shaft + 2303 steel 40T, teeth down, hub up, 1.0 mm above the case (ADR-021). 80T web clamp, taller coupler, guard chimney, pinion C-shim, mast and anchor retuned. Checks: shoulder 16.0 / 16.2 kg*cm, elbow 13.2, 570 g beyond the shoulder (budget 575), reach 414 mm.
- The printed base deck and pod lid are unchanged by the rework (same volume and size).

## 2026-12-22 Sled redesign from the datasheet (ADR-022)
- Bench: the printed sleds let the servo rock, had no cable room and nothing to hold the servo. The cause, from the Feetech ST3215 datasheet drawing: the underside has a 4.1 mm idler boss and a raised far-end block. The connectors are flush underneath at the far end, and there are four PA3.0 x 5 mounting holes.
- New sled: rim seat, open floor and cable pocket with a side exit and tie shelf, 4 self-tapping screws, same plate slots (insert + nut). Same seat in the forearm, wrist bracket and gripper. Strap dropped. Pinion shim now 5.7 mm; cut shaft about 18 mm, M3 x 20.
- Spline offset per datasheet 12.5 mm (was measured 11.43); pocket shifted inside the sled so printed plates still fit.
- Byron has printed the base housing and is printing the upper arm plate; both unaffected.

## 2026-12-22 Guard standoffs broke (ADR-023)
- Bench: every standoff on the printed day-5 guards snapped at the skirt. They were 6 mm posts about 40 mm long, butted onto a 1.8 mm wall.
- Fix: a taper from 6 to 10 mm, a 15 mm flared root, and a full-width buttress up the skirt into the lid. M3 x 12 thread into a 2.6 mm pilot (no insert, wall 0.9 -> 1.7 mm). Plate interface unchanged. Print with 4 walls.

## 2026-12-22 Hub joint assembly instructions
- Byron couldn't tell from the guide where the hub-joint inserts go or which way the screws run. Added `tools/hub_instructions.py` -> `Hub_joint_assembly.pdf`: an exploded view with hardware callouts, a section through the clamp screws, and 8 steps.
- Found and fixed in the guide: the clamp screws are **M3 x 8**, not M3 x 10. With the deep counterbore (2.8 mm under the head) and the 5.5 mm insert hole, an M3 x 10 bottoms out before it clamps. The base bearing goes in the housing tower, not the deck. Inserts go only in the hub top (6) and the coupler top (4).

## 2026-12-22 Pan joint: clamp screws couldn't be fitted (ADR-024)
- Byron found the base coupler tube capped its own clamp counterbores. Fix: the counterbores run through the tube. The platter fixing is now 3 inserts at r 16 between them, with flush counterbored M3 x 8 in the platter (two old screw heads sat under the upright foot). Reprint base_coupler_tube and platter.

## 2026-12-23 Shoulder attachment check (ADR-025)
- Building the shoulder instructions, a clearance probe showed 3 of 4 upright foot screws had no room for their heads or a hex key: one under the sled, two against the plate and gussets. The shoulder also covers the platter-to-tube screws, so the platter must be fixed first. Fix: the foot lugs extend past both sides with 4 accessible bolts. Reprint the upright (plus the platter, already due).
- Mast-to-platter screws corrected to M3 x 8 (an M3 x 10 bottoms out in the mast's insert).

## 2026-12-23 Upright root reinforced (ADR-026)
- Byron asked for more meat where the upright meets the platter. The foot is now 8 mm thick (6 mm under the sled), the inner gussets are 6 mm thick with a 30 mm reach, and new full-thickness webs in the plate's plane tie the lugs back to the plate (a first try with fins at the lug ends tied into nothing, which the render caught). The lug corners are rounded so the foot stays inside the platter. Each foot bolt keeps a 7 mm clear column for the head and key. Foot screws are now M3 x 12.

## 2026-12-23 Joint axial retention (ADR-027)
- Byron asked what stops a joint sliding out of its bearing. Answer: nothing positive on pull-out. The hub was friction-only in the inner race, and the pan rotor could lift 13.5 mm. Fix: a retainer cup on every hub axle (3 M3 x 8 into new axle-end inserts) clamps the inner race, and a pan stop ring under the deck sits 0.8 mm over the base gear. No printed plates change. Reprint the 3 hubs.

## 2026-12-23 Spring mast fit (ADR-028)
- Byron spotted the square mast base on the round platter. The foot hung about 8 mm off the edge, its screws broke out of the platter, and the closed bore left no way to fit the spring. Fix: a platter lobe, a stadium foot, an outboard spring slot with a porthole cover, pins at 4/11 mm, and a rigging rule (56 mm loop to loop, arm upright). New sheet: Spring_mast_and_retention.pdf.
- Checks: shoulder 16.0 / 16.2 kg*cm, elbow 13.1, 574 g beyond the shoulder (budget 575), spring 70%, interference clear, sweeps clear.

## 2026-12-23 (late) Retainer becomes a top hat (ADR-027 rev.)
- Byron: the first cup put the pull-out load on the bearing's push fit. Now a tube runs from the hub's axle end down the bore to a flange on the plate's back face (0.4 mm float), so the plate takes it. Medallions stand off on 3 mm spacers (M3 x 10 countersunk). Elbow mass +2 g: budget 575 -> 580, torque 16.1 / 16.2 kg cm, all checks pass.
- Byron's note for next time: the top hat should carry a second bearing, giving each joint a bearing at both ends. Recorded as the next revision in ADR-027.

## 2026-12-23 (late) Guard couldn't go round the gear (ADR-029)
- Byron: the reinforced guard can't be fitted with the 80T in place. Confirmed: the lid ring is smaller than the gear, and the posts sat under the gear rim, touching it. Split into a ring (fits before the gear) and a lid (3 M3 x 10, after the coupler); 0.8 mm under-gear clearance; gear insertion path probed clear.

## 2026-12-23 (night) Gripper v2 and wrist bracket (ADR-030)
- Byron asked how the gripper gear is driven and how it attaches, and wanted a stronger interface. The horn in the model was wrong (M2 holes, 24 mm, 3.6 mm too high), so the v1 pinion, gripper base and wrist bracket would not have bolted on. Redesigned: two centred jaws, boxed base, guided racks, bolt-on fingers, new bracket. Sheet: Gripper_assembly.pdf.

## 2026-12-24 Power harness drawing (ADR-031)
- Five-sheet set from the wall outlet to every servo: schematic, cut list, terminations, layout, tests. Splits now use lever connectors and the servo board is fed at its screw terminal. Not yet built or measured.

## 2026-12-25 Straight box links, elbow flipped (ADR-032)
- Byron approved the layout, then pointed out that the purple part's load paths had never been redesigned for it. Upper arm and forearm are now new one-piece boxes with the motors nested inside. New sheets: Arm_links_assembly.pdf. Do not print the old `x2d_day5_upper_arm` or `x2d_day6_forearm` plates.
- Found on the way: the mass check has been optimistic all along (about 720 g beyond the shoulder, not 570 g). To confirm: weigh the old printed upper arm, bare. Predicted about 105 g; the check's model says 73 g.

## 2026-12-25 Carry foam designed (ADR-033)
- Seven-layer cut-foam insert for an 18 in duffel; files in `out/carry/` from `tools/carry_foam.py`. Not ordered or tested. Measure the folded, finished arm before ordering.

## 2026-12-26 New arm links printed
- Byron: generally happy with the stiffness. The hollow box needed internal tree supports, some hard to remove. One forearm servo hole was a plain through hole and the seats looked thin.
- Cause and fix: ADR-034. New forearm file `x2d_forearm.3mf`. The printed upper arm, sleds and other parts are unaffected.

## 2026-12-26 Fan lid designed (ADR-035)
- Byron: the new forearm looks to have fixed the servo screw seats; holes on the wrist side still seem large. They are 3.4 mm in the wrist bracket, now 3.2 mm in CAD for the next print.
- Byron asked for the CanaKit fan in the lid with airflow over the Pi's chip. New three-part lid with a duct; print files `p2s_day4_pod_lid`, `p2s_day4_pod_crown`, `p2s_day4_fan_gauge`; sheets in Fan_lid_assembly.pdf. Not printed or measured yet.

## 2026-12-27 Forearm wires would not go through
- Byron: no clear path for the servo wires; tapered web and the hatch screw posts take the space; a wire was pinched under the servo.
- Cause: two hatch posts in the middle of the channel (about 5 mm each side, plug 8.9 to 9.9 mm wide); the ADR-034 sloped ceiling narrowed the top of the channel to 5 mm and hung a fin across it near the elbow; only 4.4 mm of height under the servo.
- Fix: ADR-036. New `x2d_forearm.3mf` and `p2s_day5_forearm_hatch.3mf` (a pair). Sled wire exits enlarged too (`x2d_sleds.3mf`). Not printed yet.

## 2026-12-29 Joint gauges designed (ADR-037)
- Byron: the gear-shaped covers need updating for the top hats, with an interesting feature (LEDs or better).
- New covers with a working gear train and angle dial, driven by the top hat. Print files `p2s_gauge_*`, sheets in Joint_gauge_assembly.pdf. Not printed yet.
- Found on the way: W4 through the elbow tower slot would be trapped by the turning top hat. Rerouted through the gauge's pipe.
- Byron liked the design. He is using green, not brass, as the accent colour (trouble with the brass/gold filament). Plate names still say brass.

## 2026-12-30 Sun gear tangs broke at the base
- Byron: all the snap tangs broke right where they meet the gear when pressing it in; asked for a fillet or taper, flex in the middle, and a look at how the curved shape resists bending.
- Simulation agrees: 48-51 MPa at the base. Rev. 2 (ADR-037): 16 MPa, spread along a flat tapered blade. New `p2s_gauge_sun.3mf` (2 + a spare). Not printed yet.
- The first p2s_gauge_sun file (00:33) was withdrawn: root corners rubbed the planets by 0.3 mm. Corrected file sent the same night; full check passed first.

## 2026-12-30 Gears scrapped, plain covers (ADR-038)
- Byron: tangs too fragile in this print direction, idea scrapped. Wants a clean one-piece cover and easy access to the servo plugs; some cannot be reached once the servos are in.
- New `p2s_joint_covers.3mf`; optional `x2d_shoulder_upright.3mf` with a plug window. The covers fit the parts already printed.

## 2026-12-30 Shoulder upright resized before its reprint (ADR-039)
- Byron asked for a look at bending stiffness and the flanges before reprinting. Sideways bending was the weak direction.
- A-frame legs: 6 times stiffer sideways, 5 times in twist (calculated), 14% more plastic. `x2d_shoulder_upright.3mf` replaced; the version sent earlier the same day should not be printed.
