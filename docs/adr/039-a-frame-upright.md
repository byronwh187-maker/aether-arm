# ADR-039: A-frame shoulder upright

Status: accepted, 2026-12-30. Not yet printed. Replaces the plate-and-rim upright of ADR-026; keeps the plug window of ADR-038.

## Found
- Sideways bending governs. The old upright was about 25 times stiffer front to back than sideways.
- Its edge flanges were 6 to 10 mm tall and 2.5 mm thick, nearly the same height top to bottom, on a wavy edge, and the gussets stood beside them instead of joining them.

## Decision
- **Two deep legs**, 4 mm thick, 36 mm tall at the bearing tower and 26 mm at the foot, run straight from the tower to the foot beside the motor and land near the bolts.
- Tower, legs and foot are one plan shape with 8 mm radii at the junctions. The old rims and gussets below the tower are gone.
- Same bolts, inserts, motor position, plug window and cover. Same print direction: flat on its back, no supports.

## Result (1.5 mm voxel model, E = 3 GPa, held at the 4 foot bolts, load at the bearing)
| Per 1 N.m | Before (with window) | A-frame |
|---|---|---|
| Lean sideways | 0.447 deg | 0.075 deg |
| Twist | 0.187 deg | 0.036 deg |
| Lean front to back | 0.017 deg | 0.010 deg |
| Volume | 94 cm3 | 107 cm3 |

Worst case (2.4 N.m front to back, 0.6 sideways, 0.4 twist): 1.9 MPa before, 0.9 MPa now. Stiffness governs, not strength.
Legs of 3.2 mm and 32 mm tall save 4 cm3 and lose a third of the sideways stiffness: rejected. The upright does not load the arm motors.

Not in the model: play in the 6806 bearing, the turntable bearing, the platter, bolt slip and layer direction.
`check.py` gates the motor sled's way in, hex-key access to the foot bolts and support-free printing.
