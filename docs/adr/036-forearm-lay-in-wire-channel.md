# ADR-036: Forearm wires are laid in from outside

Status: accepted, 2026-12-27. Not yet printed. Changes the forearm and hatch of ADR-032 and ADR-034.

## Decision
- **Open channel** from the elbow bore to the wrist servo along the outer face, near the bending neutral axis: 19 mm wide inside, 16.5 mm opening (14 mm at the elbow end).
- **Cover posts moved out** of the channel: one behind the elbow bore, one in each side truss, one beside the wrist bay. 4 M2 x 8.
- **Window under the wrist servo:** plugs go in from outside after the servo is screwed down, so no wire is under the servo when it is fitted. 9 mm of height under the servo (was 4.4), a raised blister in the cover, 45 degree reliefs at both doorways.
- **Exit at the tip** for the lead to the wrist-roll servo. There was none.
- Ceilings: flat width 9 mm (was 6) and no slope across the channel at the elbow clamp.
- **Servo sleds:** wire exit 12 x 10 mm (was 9.5 x 8), tie shelf lowered 1 mm.
- `check.py` measures the channel on the final printed mesh, sloped ceilings included.

## Results (calculated, voxel FEA 1 mm, E = 3 GPa, forearm without its cover)
| | ADR-034 | ADR-036 |
|---|---|---|
| Twist at 1 N.m | 0.38 deg | 0.65 deg |
| Vertical bend at 10 N | 0.035 mm | 0.041 mm |
| Sideways bend at 10 N | 0.21 mm | 0.24 mm |
| CAD volume | 67.4 cm3 | 62.4 cm3 |

A 300 g payload held 30 mm off centre twists it about 0.06 deg. The screwed cover adds some stiffness back, not counted.
