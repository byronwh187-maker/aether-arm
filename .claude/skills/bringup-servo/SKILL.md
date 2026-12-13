---
name: bringup-servo
description: Bring up one STS3215 safely on the bench.
---

# bringup-servo

1. Bench supply at 12 V with current limit 1 A; e-stop in reach.
2. Connect the driver board by USB, jumper on B.
3. Ping the servo at ID 1; set its ID from aether.yaml joints.
4. Sweep 10% of range at low speed; log position, load, voltage, temperature.
5. Record results in docs/build-log.md.
