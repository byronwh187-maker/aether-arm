# ADR-035: Fan lid with an air duct to the Pi's chip

Status: accepted, 2026-12-26. Not yet printed. Replaces the domed lid of ADR-017.

## Found
- The Fusion HAT+ is about 88.8 x 56.2 mm and covers the whole Pi (the CAD had it 65 mm long). A fan in the lid alone would only cool the HAT.
- Free space for air: the open slot between the boards, reached through the 10 mm gap between the HAT's edge and the rear wall.

## Decision
- **Three parts:** a flat lid plate, a raised cover (crown) and an air duct. All print upside down with no supports.
- **E-stop position and height unchanged.** Same outline and same 4 screws, so the printed housing stays.
- **CanaKit 30 mm fan** under a gear-wheel grille, blowing down. Four pins go in its bolt holes and two arms snap over its edges.
- **Closed plenum and duct:** down the rear wall, out into the slot, across the heat sink. Exhaust is through low louvres on three sides.
- **Wire management:** a dock with a zip-tie notch for the fan's plug join, four tie anchors (two for the e-stop leads), a notch for the lead.
- **Fan gauge:** the fan seat alone, to prove the snap fit before the cover is printed.
- **Servo screw holes 3.2 mm everywhere** (`sled.servo_screw`, was 3.4), matching the forearm (ADR-034). Applies to the next print of the wrist bracket, gripper base and sleds.

## Consequences
- The fan needs a JST-SH 1.0 mm 4-pin extension, male to female, 100 to 150 mm.
- Fan size, HAT height and heat sink height are taken from published pictures and standard sizes. Measure them first.
- Airflow (about 0.5 L/s) is a hand estimate. Confirm with `vcgencmd measure_temp`.
- The turntable passes 4 mm from the cover: pinch point.
- **Open:** beyond about 100 degrees of turn the lowered arm can touch the lid or e-stop. This was already so with the old lid; the software does not prevent it.
- `check.py` gates the lid height, the lift-off path and support-free printing.
