# Aether Arm

A steampunk, AI-ready desktop robot arm you can build yourself: Raspberry Pi 5, SunFounder Fusion HAT+, six Feetech STS3215 smart servos, a 2:1 brass-and-aluminum gear stage on the big joints, and parts printed on Bambu Lab X2D and P2S printers. It lifts a phone (300 g at 300 mm reach) and runs AI-written tasks only after they pass the Task Arena.

![Gear test rig](docs/images/gear_rig_assembly.png)

- **Plan and decisions:** [Aether Arm plan doc](https://claude.ai/artifact/3dXyoqnU3poZBPctUeRjeP) and [project map whiteboard](https://claude.ai/artifact/MFtC2vXF3b3eoXeytCqX63); decision records in [`docs/adr/`](docs/adr/)
- **Christmas break print guide:** [`docs/guides/print-guide.md`](docs/guides/print-guide.md)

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
| `tools/` | `build.py`, `check.py`, `render.py` (also available as `aether build` / `check` / `render`) |
| `src/aether/` | Runtime package: config, bus, drivers, control, motion, vision, skills, policies, agent, arena, twin |
| `.claude/agents/` | The 11 agent roles (integrator, mechanical, electrical, controls, AI, test, safety, docs) |
| `.claude/skills/` | Repeatable procedures: `print-part`, `bringup-servo`, `run-arena` |
| `docs/` | ADRs, guides, build log |
| `tasks/` | Task Arena specs |

## Rules for every change

1. Change `aether.yaml`, not numbers in code.
2. `python tools/check.py` must pass before a pull request.
3. The owner approves every merge. Safety reviewer signs off on limits, speeds and power.

## Interactive model

`aether viewer` writes `out/viewer/index.html`: orbit, zoom and articulate the arm, generated from the CAD. The integration ladder is in `docs/integration-plan.md`.

## Servo bring-up

`pip install -e .[pi]`, then `aether servo --mock scan` to practise, or `aether servo --port /dev/ttyACM0 scan` on the Pi. See `.claude/skills/bringup-servo/SKILL.md` and ADR-014.

## Status

Sprint 0 (Dec 2026). Parts ordered; first print plates ready: tolerance coupons, servo gauges, gear test rig.

Sprint 2 (in review): arm v0 CAD with 20 printed parts on 7 plates for break days 4 to 6. Print-native, load-following structure (ADR-011), links lengthened to the torque limit (ADR-012); v0.1 adds the zero-length shoulder spring, brass gear guards and caps, reach 414 mm with a stock Century 80622 spring (ADR-013). See `docs/guides/arm-v0-assembly.md`.

![Arm v0](docs/images/arm_v0_assembly.png)
