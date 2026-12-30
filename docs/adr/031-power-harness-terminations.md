# ADR-031: Power harness terminations and cut lengths

Status: proposed, 2026-12-24. Details ADR-015 and ADR-017; the circuit is unchanged.

## Context
Byron asked for one drawing from the 120 V outlet to every component, with connectors, lengths and terminations. The earlier diagram had round-number pod wire lengths and did not say how one inlet pin feeds two fused branches.

## Decision
- **Splits:** two 3-way lever connectors. J1 joins +12 V (inlet, F1, F2); J2 joins ground (inlet, servo board, buck). No double wires in a solder cup.
- **Servo board feed:** its screw terminal with ferrules, not its barrel jack. Never both.
- **Pod wire lengths:** straight runs between CAD positions x 1.2 plus ends, 120 mm minimum; wires to the e-stop add 150 mm so the lid lifts off.
- **E-stop signal:** GPIO17 on the HAT's digital port. Software does not read it yet; the hard cut does not depend on it.
- **Adapter barrel socket:** rated 8 A or more. The estimated peak is 5.5 A and many sockets are rated 5 A.
- Drawing: `tools/power_harness.py` writes `out/drawings/Power_harness.pdf`.

## Consequences
- Currents are still estimates until the INA219s measure them.
- To check on the real parts: GX16 pin numbers, screw terminal polarity, HAT I2C pin voltage, buck input polarity, servo cable colours and gauge, e-stop contact numbers.
