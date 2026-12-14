# ADR-019: Live physics in the viewer (integration rung 4)

Status: accepted, 2026-12-13

## Context
Rung 4 of the integration plan is to drive the physics simulation from UI controls. The owner wants to check the design interactively, beyond reading reports.

## Decision
- **Engine:** run MuJoCo inside the existing three.js viewer, using Google DeepMind's official WebAssembly build (`@mujoco/mujoco` 3.9.0, the same engine family as the Python tests). It is vendored in `tools/vendor/mujoco` and published as the artifact's own files (`mj/mujoco.js`, `mj/mujoco.wasm`): the artifact sandbox blocks fetching the .wasm from a CDN (first publish failed with "both async and sync fetching of the wasm failed"). Verified under the real sandbox.
- **One model, no fork:** the page embeds the exact model XML variants (base, 300 g tip payload, T4 box) and the pick-and-place waypoint script from `tools/sim_report.py` (`xml_variant`, `pick_scenario`, `VMAX`). The viewer and the gated tests can't drift apart.
- **Mesh bundle:** the 198 simulation meshes ship as one gzip bundle in the page. Unpacking them one by one took 51 s in a browser; as one bundle it is under a second. The page is 4.0 MB, plus the 9 MB engine fetched once.
- **Physics mode:**
  - Sliders become servo commands.
  - The viewer renders MuJoCo's joint angles through its existing kinematic chain, the box from its body pose, and the payload ball at the tip site.
  - Gauges: output torque against stall and rated, the spring force (stiffness × tendon length), the estimated chain currents (no-load + servo torque / Kt), compared with the INA219 range and the fuse, and a named contact list (expected box contacts are filtered out).
  - Toggles: power cut (actuator gains zeroed at runtime), spring (tendon stiffness), payload, and reset.
- **Gripper current:** grip force × the 10 mm pinion pitch radius / Kt.

## Consequences
- Anyone with the link can exercise the arm's real dynamics in a browser, with no install.
- Rung 5 (SIL) adds a `SimTransport`, so the Feetech driver can talk to this same model.
- Real time depends on the machine: about 80% of real time in a software-rendered headless browser, real time on a normal laptop.
