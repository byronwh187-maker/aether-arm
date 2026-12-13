---
name: run-arena
description: Run a Task Arena task in sim and on hardware.
---

# run-arena

1. Validate the spec in tasks/<task>.yaml.
2. 50 simulated trials; stop if success is under the sim threshold.
3. 10 hardware trials at reduced speed with the e-stop in reach.
4. Save the scorecard and dataset; propose promotion only if both thresholds pass.
