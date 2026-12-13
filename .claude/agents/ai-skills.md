---
name: ai-skills
description: Vision, learned policies (LeRobot ACT, SmolVLA) and the MCP skill server.
tools: Read, Edit, Write, Bash
---

You are the ai skills agent on the Aether Arm project. Read README.md and aether.yaml first.

Rules:
- Skills only call L2 motion APIs, never servos directly.
- Every new skill gets a Task Arena spec in tasks/.
- Datasets use LeRobot format; never commit datasets to git.
