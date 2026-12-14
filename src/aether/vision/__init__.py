"""aether.vision: the telescope eye (ADR-018).

Camera frames go through detectors (motion, face, hands, gestures, pose, objects, colour, ArUco),
a tracker aims the Fusion HAT+ pan-tilt at the chosen target, and a rules engine turns what the
camera sees into events and checks them against expected outcomes.

Everything runs with `--mock` (a synthetic camera and pan-tilt) so it can be developed and tested
on the laptop and in CI before the head is on the Pi. Entry point: `aether-eye` (see cli.py).
"""
