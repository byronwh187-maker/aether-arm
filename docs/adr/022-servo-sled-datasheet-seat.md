# ADR-022: Servo sled and servo seats built from the ST3215 datasheet

Status: accepted, 2026-12-22. Amends ADR-021 (pinion shim, shaft length).

## Context
The first printed sleds had a flat floor, no room for cables and nothing holding the servo down. On the bench the
servo rocked. The CAD had modelled the STS3215 as a plain 24.7 x 45.2 x 35 box.

The Feetech ST3215 datasheet (sec. 9, Outside Dimension) and the SO-ARM100 STS3215 STEP model (Apache-2.0,
`cad/vendor/STS3215_03a.step`) agree on a shape that is not a box:
- **Underside:** a 6 mm idler boss under the output axis drops 4.1 mm below the 29 mm output-end case, and a raised block sits under the far end. A flat floor rests on those two, which differ in height, so the servo tips.
- **Case:** 32 mm tall at the far end, 29 mm round the output. The spline rises 3.4 mm above that, and its axis is 12.5 mm from the body centre (the Dec 20 bench reading was 11.43).
- **Connectors:** two 5264 3-pin sockets, flush with the bottom, about 12.5 mm from the output axis toward the far end.
- **Mounting:** four bottom holes take PA3.0 x 5 self-tapping screws.

## Decision
- `servo.shape` in aether.yaml carries the datasheet numbers. `vitamins.sts3215()` models the stepped case, the block, the idler boss, the spline boss and the spline, so interference checks see the real servo.
- **New sled** (`rig.servo_sled`): the servo sits level on its flat side rims. The floor is open for the idler boss, the block and the plugs, with a 6 mm cable pocket and a side exit toward the tower past a zip-tie shelf. Four PA3.0 x 5 screws go up through counterbored rim pads into the servo. The output-end rims step up 1.5 mm to meet the thinner case.
- **Same plate interface,** so the printed housing, shoulder upright and upper arm are unchanged:
  - The sled bolts through the same two slots: an M3 insert at the output end, and an M3 nut in a low boss under the far block.
  - The pocket shifts 1.07 mm inside the sled (`servo_shift`) so the spline still lands on the pinion axis.
- **Forearm (wrist pitch), wrist bracket (roll) and gripper base** get the same seat (`servo_seat_cuts`): reliefs, a cable channel or window, and the four screws. The wrist bracket gains a back wall for them. Horn and pinion heights now come from the datasheet spline top.
- **Pinion C-shim** is now `Z_GEAR - Z_SERVO - out_top` = 5.7 mm thick, sitting on the output-end case top. The REX shaft head seats on the spline boss, so the cut shaft is about 18 mm and takes an M3 x 20 screw.
- **The bolt-on strap is dropped.** The factory screws hold better, and the strap's pillar hit the shoulder upright.

## Consequences
- Reprint: the four sleds (`x2d_sled_reprint`) plus the shim. The forearm/wrist and gripper plates change, but they were not printed yet.
- Reach 414 -> 412 mm (the horn sits 1.3 mm lower). Shoulder 16.0 and elbow 13.1 of 16.2 kg*cm.
