# ADR-030: Gripper v2 and wrist bracket: real horn, centred parallel jaws

Status: accepted, 2026-12-23. Replaces the v1 gripper (one fixed jaw, one rack) and the v1 wrist bracket.

## Context
Byron asked what drives the gripper gear and how the gripper attaches to the wrist servo, and said the interface needs reinforcement. Checking the disc horn in the servo STEP (`cad/vendor`) against the model found errors in every part that bolts to a horn:
- The horn has 4 x M3 threaded holes on a 14 mm circle. The model had M2 holes.
- It is 20 mm across (model: 24), and its face is 34.6 mm above the servo's bottom rim (model: 38.2).
- The centre screw's head stands about 1.8 mm proud, with no pocket for it in the parts.
- M3 heads don't fit inside a 20T module 1 pinion (root radius 8.75).
- The wrist bracket's back wall covered two of its four horn screws.
- The v1 grip point was off the roll axis, so rolling the wrist swung the object.

## Decision
- **Horn data** in `aether.yaml` (`horn:`) now comes from the STEP. `servo_horn()` is in the assembly, so interference checks see it.
- **Drive:** the gripper servo's spline is on the roll axis. A 26T module 1 pinion (root radius 11.75) bolts to its horn with the 4 supplied M3 x 6. It drives two racks, so the jaws move equally and stay centred. Travel 50 mm each, 0 to 100 mm opening.
- **Interface:** an 8 mm solid disc on the roll horn, 4 M3 x 8 with 4.5 mm under the heads.
- **Structure:** the base is a box round the servo with four corner columns, closed by the rail deck. Finger loads go rack -> dovetail rail and floor key -> deck -> columns -> base -> horn, not through the gripper servo.
- **Fingers** bolt on (2 M3 x 8 into inserts), taper with the moment, and have V-grooves. Racks and fingers are two identical prints each.
- **Brass cover** over the pinion, countersunk screws flush. The first version had proud heads that the fingers would have hit below about 42 mm open; the assembly sheet showed it.
- **Wrist bracket:** M3 horn screws clear of the back wall, 7.5 mm floor under the servo, 16 mm side walls, two gussets.
- **Gripper joint** in `aether.yaml` is in pinion degrees: 0 = 50 mm open, +-110 = 100 / 0 mm. The simulator couples the second jaw to the first with an equality constraint.

## Consequences
- Printed volume of the gripper 120 -> 93 cm3. Mass beyond the shoulder 570 g (was 576), reach 416 mm (was 412), shoulder 16.0 of 16.2 kg cm.
- Simulated pick of a 300 g box: lifted, placed 1.4 mm from the target, sustained shoulder torque 11.1 of 18 kg cm.
- Pitch swept +-100 deg, roll 360 deg, jaws 0 to 100 mm: no contact. `check.py` now sweeps the jaws.
- Build the wrist and gripper on the bench: at zero pitch the forearm blocks two gripper servo screws.
- No mechanical stop past 100 mm open: the racks would run off the pinion. Software limits must be set before free running.
- Not verified on hardware: rail clearance (0.25 mm), tooth backlash (0.15 mm) and the horn dimensions on Byron's own servos.
