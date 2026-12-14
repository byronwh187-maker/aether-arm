# ADR-014: Pure-Python STS3215 driver and bring-up safety limits

- Status: accepted (2026-12-13)
- Owner: firmware-drivers; safety-reviewer signs off on limit changes
- Revisit when: multi-turn mode is verified on the bench, or the motion layer (Sprint 3) takes over

## Context

The servos arrive before the break. On first-motion day the kids should move a joint from the Pi, without Feetech's Windows-only debug tool and without a vendor SDK.

## Decision

1. **`aether.drivers.feetech`:** a pure-Python driver for the Feetech packet protocol.
   - Packet format: `FF FF id len instr params checksum`, with ping, read, write, sync-write and EEPROM writes (unlock, write, relock).
   - Register addresses come from Waveshare's ST servo memory table: ID 5, mode 33, torque 40, acceleration 41, goal 42, speed 46, torque limit 48, lock 55, position 56 and so on.
   - Values are little-endian, and position and speed use bit 15 as the sign.
   - A `MockTransport` simulates the bus, so the tests run in CI and the CLI can be tried with no hardware (`--mock`).
2. **`aether.drivers.arm_bus.ArmBus`:** works in joint degrees from `aether.yaml`, with the gear ratio applied.
   - **Joint limits:** refuses targets outside each joint's limits.
   - **Single-turn guard:** a geared joint (ratio 2) beyond ±90° needs more than one servo turn. Such targets are refused until multi-turn (step) mode is verified on the bench.
   - **Gentle defaults:** 30% torque limit, about 35°/s at the servo, soft acceleration.
3. **`aether servo` CLI:** `scan`, `status`, `set-id`, `center`, `zero`, `move`, `jog`, `limits`, `relax`.
   - Torque-on commands validate the target first, then count down 3 s ("hands clear, kids step back").
   - EEPROM changes (`set-id`, `zero`) need `--yes`.
   - Changing a servo's ID sends no reply wait and confirms with a ping on the new ID, because firmware differs on which ID replies.

## Open bench items (safety-reviewer before raising limits)

- Verify multi-turn mode on the elbow and base, then lift the single-turn guard for those joints.
- Confirm each joint's direction (sign) against the arm. If one is reversed, add a `direction` field to `aether.yaml`.
- Raise the torque limit above 30% only after the spring is rigged and the gear guards are on.
