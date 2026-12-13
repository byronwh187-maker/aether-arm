---
name: print-part
description: Regenerate print files and hand them to the right printer.
---

# print-part

1. Run `python tools/check.py`; stop on failure.
2. Run `python tools/build.py`.
3. Open `out/plates/<printer>_<plate>.3mf` in Bambu Studio; X2D plates use the main nozzle for structure and the auxiliary nozzle for support interface.
4. After printing, measure the key dimensions listed in docs/guides/print-guide.md and record them in docs/build-log.md.
