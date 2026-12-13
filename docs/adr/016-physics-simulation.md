# ADR-016: Physics simulation from the CAD (rung 3)

Status: accepted, 2026-12-13

## Context
The integration plan's rung 3 is a physics model that runs before we have hardware. It must come from the same CAD and `aether.yaml` as the prints, so it can't drift.

## Decision
- **Engine:** MuJoCo (open source, fast on a laptop CPU, and the default for LeRobot and Gymnasium robot tasks later).
- **Model export:** `aether sim-model` (`tools/export_mjcf.py`) writes the MJCF from `cad.arm.LINKS`, `PINIONS` and `kinematics()`. Each part is a mesh with mass from CAD volume (assumptions in `docs/sim/assumptions.md`).
- **Concave parts** (gripper base and rack, upper arm, forearm, shoulder upright, wrist bracket) collide as CoACD convex pieces. One hull over the C-shaped gripper filled the jaw gap and failed the first pick test. Results are cached by mesh hash.
- **Spring:** a spatial tendon with zero rest length between the mast guide and the arm eyelet.
- **Actuators:** position servos through the 2:1 gear, with force limited to geared stall torque.
- **Tests (`aether sim`), gated:**
  - T1: holding torque within 15% of `check.py`.
  - T2: power cut; the spring must slow the fall and not lift the arm.
  - T3: collision map.
  - T4: pick and place of a 300 g box; sustained (50 ms) torque must stay under rated.
- **Not gated:** instant contact spikes, which a real geartrain's backlash absorbs.

## Results (first run)
- T1: shoulder 16.5 kg·cm in the sim vs 15.9 by hand (24.8 without the spring); elbow 13.5 vs 13.2.
- T2: with only the shoulder unpowered, the spring stretches the 30° fall from 0.18 s to 0.32 s.
- T3: 79% of shoulder/elbow combinations are free with the gripper level.
- T4: the box is lifted 75 mm and placed 1 mm from the target in 7.5 s; peak sustained shoulder torque is 14.3 of 18 kg·cm.

## Consequences
- Rung 4 (driving the sim from the viewer UI) and rung 5 (SIL through a `SimTransport` for the servo driver) build on this model.
- Weighing printed parts is now the highest-value measurement.
