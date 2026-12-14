# ADR-020: Software in the loop, the servo bus answered by the physics arm (rung 5)

Status: accepted, 2026-12-13

## Context
The servos arrive after the build starts. The driver (ADR-014) is tested against a mock whose moves finish instantly, which can't teach timing, gravity, the spring or torque limits. Rung 5 of the integration plan runs the real driver code against the simulation.

## Decision
- **`SimTransport`** (`src/aether/drivers/sim_transport.py`) is a drop-in for the serial port. `FeetechBus` and `ArmBus` run unchanged.
  - It reuses the mock's packet handling, with each servo's registers tied to the MuJoCo model from `aether sim-model`.
  - **Commands:** `goal_position` and `goal_speed` feed a speed-limited set-point to the position actuator. `torque_limit` scales its force range. `torque_enable` 0 makes the servo limp, 1 makes it hold, and 128 rezeros the current position as 2048.
  - **Read-backs:** `present_position`, `present_speed`, `present_load` (servo-shaft torque as a share of stall), `present_current` (no-load + torque/Kt) and `moving` come from the physics.
  - **Moving flag:** like the real servo, it stays set until the shaft is within 8 ticks of the goal.
  - **Gearing:** the shaft is the joint angle × gear ratio. The gripper's shaft drives the rack through a 10 mm pinion.
- **Fresh servos power up at random positions,** so the `zero` step is needed, as on the bench.
- **Back-drive resistance:** an unpowered servo resists 2 kg·cm at its shaft (`physics.backdrive_kgcm`). This is an assumption, to be measured on the bench (`docs/sim/assumptions.md`, row 10b).
- **`aether servo --sim ...`** runs on the physics arm. Its state is saved between commands (`out/sim/sil_state.json`), and wall-clock time passes, so a bench session can be rehearsed. `--sim-reset` starts fresh.
- **`tests/test_sil.py`** checks: scan finds six servos; fresh servos need zeroing; a move through the 2:1 gear; load and current that follow gravity; a relaxed loaded joint sagging; and the single-turn bring-up limit still refusing.

## Findings
- **Power the joints below before moving the shoulder.** With the elbow unpowered, the forearm sags and the shoulder drags it: a 30° move took 7 s instead of 1.6 s.
- **The gentle 30% torque limit is enough.** With all joints holding, the shoulder uses about a third of it.
- **Elbow −85° at the zero pose drives the forearm into the table,** and the servo stalls at its torque limit. The bring-up range allows this, so watch for it on the bench.

## Consequences
- Bring-up steps can be rehearsed by the kids before the servos arrive.
- Rung 6 (HIL, one joint) swaps `SimTransport` for the real serial port, with the same commands and tests.
