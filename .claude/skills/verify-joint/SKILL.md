---
name: verify-joint
description: Run the design verification checks on the Aether joint before any part is ordered or a revision is called final.
---

# verify-joint

Rules
- The checker is never the designer. Report pass, fail or not run, with the number and its source. "Not run" is not a pass.
- Any fail in A or B stops the release. Byron approves the release.

## 0. Trace
1. `python mk2/review/review.py` exits clean: every requirement has a part or feature and a check.
2. Every feature names a requirement. Delete the feature or write down why it stays.
3. Ask of each part: does it move, need another material, or come off for service? If none, merge it.

## A. Safety: must pass
4. Trace brake to arm. Every link is locked by shape or bolts, not by press fit or glue alone. The brake plate closes on its disc, not the hub, at full wear.
5. Brake holds 1.5 x worst arm moment at the output, power off, at its low-torque limit (V02).
6. Remove any one screw on paper: the load still holds.
7. Hard stop takes a full-speed hit at full load, screws included, and keeps the gear under 433 N·m (V11). Steady peak torque alone is not enough. Guard the stop so no finger fits.
8. Brake opens only with the motor holding; supply loss closes it. One safety relay cuts motor torque and brake power together.
9. Manual brake release needs a tool and two hands; label says support the arm.
10. Voltage rise when the arm is lowered stays inside drive and capacitor limits.
11. Cables: no edge under 1 mm radius, twist per metre inside the cable maker's rating, strain relief, fuse at the supply.
12. Magnet handling: a guide tool carries the rotor; no fingers between rotor and stator.

## B. Loads and life
13. Gear: rated, repeated peak and momentary torque against the maker's sheet (V01).
14. Output bearing: tipping moment, static and life.
15. Each bolt circle: slip margin 1.5 at 433 N·m plus tipping; screw grade and torque written on the drawing (V09).
16. Thread engagement: 1.5 x diameter in aluminum.
17. Flange spokes: margin 2 at peak on yield, 1.5 in fatigue at the repeated load (finite element, then strain gauge).
18. Shaft bearing life over 10,000 h at the duty cycle (V04).
19. Motor torque and temperature at the average load in 40 °C air (V08, V13).
20. First resonance of arm on joint stays above the control bandwidth.

## C. Fit and tolerance
21. No overlaps in any position through full travel.
22. Worst-case stack: encoder gap, brake gap, gear tooth depth, bearing preload.
23. Motor air gap with runout and thermal growth: no rub.
24. Fits at -10 °C and 90 °C, aluminum on steel.
25. Seal squeeze and shaft finish on the seal track (V14).
26. Gear maker's limits for squareness, concentricity and flatness are on the drawings.

## D. Made and built
27. Every feature is reachable by a stock tool, depth under 4 x diameter.
28. Count setups per part. Over two needs a reason.
29. No tolerance tighter than IT7 unless a check in B or C needs it.
30. Every critical dimension has a named gauge.
31. Assembly order works: nothing blocks a driver; driver clears by 2 mm.
32. Parts cannot go in backward; if they can, add a feature that stops it.
33. Robot-ready: from above, self-locating, stiff, plug-together, standard screw. At least 80% of minutes (V06).
34. Screw types: two or fewer above M3.
35. Serial number on housing, gear, motor, brake, drive and encoder.

## E. Cost and schedule
36. Rerun the review: direct cost, slowest station, one-time cost, lead time; compare with the last revision.
37. Each bought part has a quote and a second source or a written risk.
38. US content share by cost, worked out to the buyer's rule.

## F. Hardware proof before "final"
39. Three joints built and timed by someone who did not design them.
40. Brake proof on every unit: 225 N·m at the output for 60 s, no slip.
41. Torque calibration up and down, 20 to 60 °C: error and hysteresis (V12).
42. Heat run to steady temperature at 150 N·m average.
43. Overload to 433 N·m, tear down, inspect.
44. Cable life, 1 million cycles (V15). Dust and water test (V14).
45. Life: two joints at raised load to gear wear-out; fit a Weibull line.
46. Every failure logged with its serial number, root cause, fix and retest.
