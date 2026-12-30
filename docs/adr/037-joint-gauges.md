# ADR-037: Joint gauges replace the medallions

Status: superseded by ADR-038 on 2026-12-30 (the printed tangs were too fragile). Replaces the medallions of ADR-013 and their spacers (ADR-027).

## Found
- The flat medallions only covered the top hats, on loose spacers.
- **The elbow's wire route was wrong since the top hat (ADR-027).** W4 went through the slot in the elbow tower, but the top hat's tube turns inside that slot and would trap the wire.

## Decision
- **The joint drives its own cover.** The top hat turns with the joint and the plate does not. A 28-tooth sun gear clicks into the hat's diamond windows and spins six 12-tooth planets (2.33 times joint speed). A pointer on the sun shows the joint angle on a dial, with the power off too.
- **One design for shoulder and elbow.** It uses the medallions' 3 screws and inserts. No printed structural part changes.
- **Steam pipe:** the joint's cable leaves the bore through a covered channel above the window, away from the gears. W4 now comes out through the window under the elbow motor and into this pipe.
- **Clear window** over the gears: no finger or wire can reach them.
- **LEDs:** not used. They need more wires through every moving joint. They can be added later under the dial.

## Consequences
- About 19 g per joint in the mass model. The moving mass sits at the 580 g budget.
- `check.py` gates the mesh and clearances at three angles and support-free printing.
- To confirm on the first print: the click fit of the sun gear in the printed hat, and that the planets spin freely.

## Revision 2, 2026-12-30: snap tangs on the sun gear
- **Failure:** all three tangs broke off at the gear when pressed into the hat (Byron's print).
- **Cause (simulated, 3D contact, E = 3 GPa):** 48-51 MPa across the layers at the base. The tang was a curved strip, so it was stiff and could not flex; the base was a square corner; the layers run straight across it.
- **Now:** flat blade, 1.2 mm at the root to 0.8 mm at the hook, rooted 2 mm deeper at the gear's underside, smooth trumpet-shaped root 3.4 mm tall, hook overlap 0.4 mm (was 0.6), longer lead-in, 45 degree ramp under the hook.
- **Result:** peak 16 MPa, 3 mm down the blade and not at the base; side force per tang 4.4 N (was 15.6 N). A hat bore 0.1 mm tight on radius raises the peak to about 20 MPa.
- Not simulated: friction, repeated clicks, layer defects. The first print is the test.
