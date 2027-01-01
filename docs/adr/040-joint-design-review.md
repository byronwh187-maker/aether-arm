# ADR-040: Every joint feature must earn its place

Status: proposed, December 31, 2026

## Context
The size 32 joint is meant for a largely automated US line. Features were added without a link to a requirement, a cost or a check.

## Decision
- `mk2/review/joint.yaml` holds requirements, parts, features, assembly steps and design choices. `review.py` fails if a requirement has no feature or no check.
- A feature with no requirement is removed. A part stays separate only if it moves, needs another material or comes off for service.
- The checks in `.claude/skills/verify-joint` run before any release. The checker is not the designer.
- The 3D Builds model is the master for the joint shape. `mk2/joint_cad.py` is an early sketch, kept for history.

## Open
- Payload target: 7 kg first, then 10 to 12 kg, is recommended and not yet agreed.
- All times and costs are estimates until a build is timed.
