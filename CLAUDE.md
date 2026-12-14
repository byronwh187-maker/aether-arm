# Aether Arm: notes for Claude

- Read `README.md` and `aether.yaml` first. Every dimension comes from `aether.yaml`.
- Agent roles are in `.claude/agents/`; repeatable procedures in `.claude/skills/`.
- Before proposing any change: `python tools/check.py` and `pytest -q` must pass; regenerate with `python tools/build.py`.
- Record decisions as ADRs in `docs/adr/`; record build results in `docs/build-log.md`.
- Keep the plan doc and project-map whiteboard (links in README) in sync with decisions.
- Kids help with this build: flag pinch points, hot parts and sharp carbon-fiber edges in any guide.
- Structure is print-native and load-following (ADR-011): taper sections with the bending moment, organic outlines, truss webs, semi-monocoque shells where there is room. No flat constant-section plates. Use `cad/organic.py`.
- Spend freed torque on reach, up to `arm.torque_margin` (ADR-012); `check.py` gates torque and the mass budget.
