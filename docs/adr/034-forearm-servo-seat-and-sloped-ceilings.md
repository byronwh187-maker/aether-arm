# ADR-034: Forearm servo screw seats, and ceilings that print without support

Status: accepted, 2026-12-26. New forearm not yet printed.

## Found on the first print
- One wrist-servo screw hole (-10.25, 4.25) had no seat at all: the cable opening into the motor bay cut it away. The other three stood on a 2.0 mm shelf with 3.4 mm holes. Coordinates alone passed every earlier check.
- The flat internal ceilings (up to 19 mm on the forearm) needed tree supports that are hard to remove. ADR-032's "no supports" claim was wrong in practice.

## Decision
- **Holes 3.2 mm** for the PA3.0 x 5 screws (was 3.4). The Dec 21 coupon showed that 3.2 passes a 3 mm screw snugly.
- **Seat 2.4 mm** (was 2.0) inside solid bosses. Cable cuts go round them, and the cable opening moved between the near and far screws.
- **No washers.** A 5 mm screw keeps 2.6 mm of thread in the servo. A 0.5 mm washer would take a fifth of that and does not fit the 6.2 mm recess. The bay walls carry the wrist torque; the screws only hold the servo down.
- **Sloped ceilings** (40 deg from flat) with about 5 mm of flat left. They are merged as a mesh (`tools/print_mesh.py`), because the CAD kernel cannot mesh that many steps.
- `tools/print_check.py` reads the final mesh layer by layer. `check.py` now fails on a lost screw seat, a blocked plug path, or anything that prints in mid-air.

## Result
Estimated printed mass 81 g (was 70), 11 % less twist, widest bridge 7.2 mm (was 19).

## Consequences
- The upper arm still has flat ceilings (23 mm). Give it the same treatment at its next print; the current one is usable.
