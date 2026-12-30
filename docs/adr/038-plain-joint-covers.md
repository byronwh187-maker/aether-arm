# ADR-038: Plain one-piece joint covers that double as access doors

Status: accepted, 2026-12-30. Not yet printed. Replaces the joint gauges of ADR-037.

## Why
- Byron's sun gears broke at the tangs; tangs printed standing up are weak across the layers. He scrapped the gear idea and asked for a clean one-piece cover.
- Some motor plugs cannot be reached once the motors are bolted on. The shoulder upright was solid behind its motor.

## Decision
- **One shell per joint**, 9.6 mm deep, printed face down with no supports. It hides the top hat, the plug window and the sled bolts. Open at the back: wires stay plugged in. Three M3 x 10 into the medallions' inserts.
- **Fits the parts already printed** (checked against the Dec 23 upright's and Dec 25 upper arm's geometry).
- **Shoulder upright:** the same plug window as the upper arm. Optional reprint.
- W4 leaves through the elbow window and under the cover, never through the tower slot.

## Plug access with the motor bolted on
| Motor | Reach |
|---|---|
| Shoulder | yes, with the new upright |
| Elbow | yes |
| Wrist pitch | yes, with the ADR-036 forearm |
| Wrist roll | yes |
| Base | no: plug in before the sled goes into the base |
| Gripper | no: plug in before the gripper goes on the roll motor |

## Upright, before and after the window (voxel model, 1 mm, E = 3 GPa)
| Per 1 N.m | Before | After |
|---|---|---|
| Lean sideways | 0.34 deg | 0.39 deg |
| Twist | 0.147 deg | 0.159 deg |
| Lean fore-aft | 0.009 deg | 0.010 deg |
| Peak stress near the window | 3.1 MPa | 3.6 MPa |
