---
name: bringup-servo
description: Bring up one STS3215 safely on the bench.
---

# bringup-servo

Uses the pure-Python driver and CLI (ADR-014). Try every step with `--mock` first; no hardware needed.

1. Bench supply at 12 V, current limit 1 A where possible; pulling the 12 V plug is the e-stop.
2. Connect the bus adapter board by USB with the jumper on B. Find the port (`ls /dev/ttyACM* /dev/ttyUSB*`).
3. One servo on the bus: `aether servo --port /dev/ttyACM0 scan` (new servos answer as ID 1).
4. Give it its joint's ID from aether.yaml: `aether servo set-id 1 <id> --yes`.
5. Before fitting a pinion: `aether servo center <id>`, then fit the pinion with the joint in its zero pose.
   Or, if already assembled: put the joint in its zero pose, then `aether servo zero <id> --yes`.
6. Small moves only: `aether servo jog <joint> 5`, then `-5`. Check the direction matches the arm.
7. Store the limits: `aether servo limits <joint>`. Check `aether servo status <id>` (voltage about 12, temperature under 50 C).
8. `aether servo relax` when done. Record results in docs/build-log.md.

Bring-up limits: 30% torque, slow speed; geared joints refuse targets beyond one servo turn (about +-90 deg).
Raising these needs a safety-reviewer sign-off (ADR-014).
