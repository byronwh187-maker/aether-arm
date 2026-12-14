# Aether Arm

A steampunk, AI-ready desktop robot arm you can build yourself: Raspberry Pi 5, SunFounder Fusion HAT+, six Feetech STS3215 smart servos, a 2:1 brass-and-aluminum gear stage on the big joints, and parts printed on Bambu Lab X2D and P2S printers. It lifts a phone (300 g at 300 mm reach) and runs AI-written tasks only after they pass the Task Arena.

![Gear test rig](docs/images/gear_rig_assembly.png)

- **Plan and decisions:** [Aether Arm plan doc](https://claude.ai/artifact/3dXyoqnU3poZBPctUeRjeP) and [project map whiteboard](https://claude.ai/artifact/MFtC2vXF3b3eoXeytCqX63); decision records in [`docs/adr/`](docs/adr/)
- **Christmas break print guide:** [`docs/guides/print-guide.md`](docs/guides/print-guide.md)
- **Telescope eye (camera and tracking):** [`docs/guides/eye-quickstart.md`](docs/guides/eye-quickstart.md), try it anywhere with `aether-eye track color:red --mock`

## Quick start

```bash
pip install -e ".[cad,dev]"
python tools/check.py     # design checks: bed fit, interference, gear math, torque budget
python tools/build.py     # STL, STEP and ready-to-print 3MF plates into out/
python tools/render.py    # PNG previews into out/renders/
pytest -q
```

## How it is organized

| Path | What lives there |
| --- | --- |
| `aether.yaml` | Single source of truth: every dimension, tolerance, servo, gear and joint limit |
| `cad/` | build123d parametric parts (`coupons.py`, `rig.py`) and bought-part envelopes (`vitamins.py`) |
| `tools/` | `build.py`, `check.py`, `render.py` (also available as `aether build` / `check` / `render`); `pi_setup_vision.sh` |
| `src/aether/` | Runtime package: config, bus, drivers, control, motion, vision, skills, policies, agent, arena, twin |
| `.claude/agents/` | The 11 agent roles (integrator, mechanical, electrical, controls, AI, test, safety, docs) |
| `.claude/skills/` | Repeatable procedures: `print-part`, `bringup-servo`, `run-arena` |
| `docs/` | ADRs, guides, build log |
| `tasks/` | Task Arena specs; `tasks/vision/` holds eye scenarios with expected outcomes |

## Rules for every change

1. Change `aether.yaml`, not numbers in code.
2. `python tools/check.py` must pass before a pull request.
3. The owner approves every merge. Safety reviewer signs off on limits, speeds and power.

## Status

Sprint 0 (Dec 2026). Parts ordered; first print plates ready: tolerance coupons, servo gauges, gear test rig.
