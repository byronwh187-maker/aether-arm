# ADR-017: Rear electronics pod and single-plug power

Status: accepted, 2026-12-13

## Context
The base (150 mm drum) is filled by the gear tower and the pan servo. The Pi 5, the Fusion HAT+ and its battery had no place in the CAD, and the Pi used its own CanaKit supply. The owner asked for one power plug and a proper panel connector.

The Fusion HAT+ powers the Pi through the 40-pin header. It takes 5 V / 3 A on USB-C, outputs 5 V / 5 A, will not run without its 2 × 18650 battery, and must not be fed alongside a separate Pi supply (SunFounder docs).

## Decision
- **Pod:** a rear pod (`cad/pod.py`), 86 mm deep, the same height as the base, with matching rounded corners.
  - The base footprint grows from 150 × 150 to 236 × 150 mm.
  - It bolts on with 4 M3 screws driven from inside the base, and a shared-wall slot passes the cables.
  - Contents: battery in a cradle on the floor, Pi 5 on 25 mm standoffs above it (USB/Ethernet facing a side window, micro HDMI facing a rear window), buck on floor clips.
  - The brass PLA lid has a boiler dome over the HAT with 12 vent slots, and carries the e-stop.
- **Single plug:**
  - The 12 V 10 A supply goes through a barrel-to-GX16 adapter into a GX16-2 inlet (7 A; male pins on the panel, female on the live cable).
  - Servo branch: 5 A fuse, then the e-stop NC contact, then the servo board.
  - Pi branch: 2 A fuse, then a 12 V to 5 V 5 A USB-C buck, then the Fusion HAT+. About 1.4 A at 12 V.
  - The two fuses add up to 7 A, within the inlet rating.
  - The e-stop cuts only the servos. The Pi keeps running, and the e-stop's NO contact tells it the stop was pressed.
  - The HAT's battery rides through a pulled plug, so the Pi shuts down cleanly.
- **Current sensing:** one INA219 (0.1 Ω shunt, ±3.2 A, I2C 0x40 and 0x41, powered from 3.3 V) per servo chain.
  - The sensors sit in card guides on the base's rear wall.
  - Only the chain cable's red wire is cut and looped through VIN+/VIN-, so the existing stock cables are kept.
  - Peaks are 1.41 A (A) and 2.41 A (B): 44% and 75% of range, with shunt losses of 0.2 W and 0.6 W.
  - Current above 3.2 A (several servos stalled at once) reads as 3.2 A. Per-servo current from the STS3215 current register (69) covers detail and stalls.
- **Gates:** `aether harness` checks the Pi branch against its fuse, the fuse sum against the inlet, and each chain against 90% of the sensor's range. `check.py` checks the pod contents for interference.

## Consequences
- The CanaKit supply becomes a bench spare.
- The arm can fold back over the pod. The sim collision map includes the pod (1% fewer free poses), and the guide flags the lid as a pinch zone.
- Pi stack height and battery size are estimates until measured. The dome has margin, and `check.py` will catch a clash once the real numbers go into `aether.yaml`.
- If `base_housing` was already printed for the test run, it needs a reprint: the shared-wall slot, the screw holes and the card guides are new.
