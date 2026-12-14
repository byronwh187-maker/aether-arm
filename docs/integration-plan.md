# Development and integration plan

The living version is in the plan doc ("Development and integration plan"); this is the repo copy.

V-model: design goes down the left (requirements, architecture, CAD and code); each level is proven by a matching
test on the way up. The integration ladder swaps one simulated piece for a real one per rung, with a gate at each.

| Rung | Real | Still simulated | Tools | Gate | Stage |
| --- | --- | --- | --- | --- | --- |
| 1. Design model | Geometry, masses, gear and spring maths | Motion | build123d, `aether check`, CI | All checks pass | Design |
| 2. Interactive model | Kinematics, planned ranges | Physics | `aether viewer` (three.js page from CAD) | Joints articulate; demo path clear | Design review |
| 3. Physics simulation | Dynamics, servo limits, spring | Hardware | MuJoCo model from CAD | No self-collision; torque within limits | Design verification |
| 4. Drive the simulation | Operator | Hardware | Viewer controls drive the sim; record and replay | Click-to-reach, exact replay | Design verification (done Dec 13: Physics mode in the viewer, ADR-019; record and replay still to do) |
| 5. Software in the loop | Full Pi software stack | Servos and physics behind the STS3215 protocol | pytest, Task Arena in CI | Arena passes in sim | Design verification (done Dec 13: SimTransport, `aether servo --sim`, ADR-020) |
| 6. HIL, one joint | One servo + gear rig | Rest of the arm | `aether servo` | Multi-turn, backlash, current signed off | EVT |
| 7. HIL, full arm | Arm, Pi, spring | Objects and tasks | Viewer as live twin, e-stop | Homing, limits, sweep, spring balance | EVT |
| 8. System integration | Head, camera, AI, leader arm | None | Task Arena on hardware | 8 of 10 demo runs; kid-safety review | DVT |
| 9. Kit validation | New builder with only the docs | None | BOM, print files, guides | Built and run from the kit alone | PVT / pilot |

Gates protect hardware: nothing runs on the real arm until it passes in simulation, and torque limits rise only with
a safety-reviewer sign-off (ADR-014).
