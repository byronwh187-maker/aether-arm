# ADR-018: Telescope eye as a parallel vision track

- Status: proposed (2026-12-13)
- Owner: ai-skills; firmware-drivers for `drivers/camera.py` and `drivers/head.py`; safety-reviewer for head limits
- Revisit when: the AI HAT+ 2 arrives (Hailo backends), the wrist camera is added, or `aether serve` puts events on the ZeroMQ bus

## Context

Rung 8 of the integration ladder ("Fusion HAT head and face, camera, vision") is scheduled for January, after the arm is moving. But the kit camera, the pan-tilt and the Fusion HAT+ are already on the desk, and none of that work depends on the arm. Starting it now gives the kids something that reacts to them over the break, and shakes out the Pi software stack (Bookworm, Picamera2, MediaPipe, fusion_hat) before it has to share the CPU with the 100 Hz joint loop.

## Decision

1. **Separate track, same repo.** Vision lives in `src/aether/vision/` with drivers in `drivers/camera.py` and `drivers/head.py`. It never imports the arm servo driver. Branch `vision-eye` is based on `main`, so it can merge independently of the Sprint 2 and 3 stack.
2. **Config in `aether.yaml`.** A new `head:` section holds camera size, field of view, flips, pan and tilt channels, limits, trims, direction flips and tracking gains. Tilt is held to -35 to +40 degrees so the brass tube clears the pod lid.
3. **One code path, three cameras.** The kit OV5647 through Picamera2, through an `rpicam-vid` pipe (fallback if a pip-installed numpy upsets the apt Picamera2), a USB or laptop webcam, a video file, and a synthetic room (`--mock`) whose picture really shifts when the mock head turns. CI runs the full tracking loop against the synthetic room.
4. **Detectors.** OpenCV for motion (MOG2 with ego-motion hold), colour blobs and ArUco. MediaPipe Tasks (not the removed `mediapipe.solutions` API) for face, hands with gestures, pose, and EfficientDet-Lite0 objects. Face falls back to OpenCV's Haar cascade. Models are downloaded by `aether-eye models` and never committed.
5. **Tracking.** Proportional plus small integral correction of the angular error, measured from where the head pointed when the frame was taken, with a deadband, a slew limit, a hold when the target is lost, then a search sweep. `aether-eye calibrate` measures the real field of view and servo directions by phase correlation.
6. **Expected outcomes.** Scenarios in `tasks/vision/*.yaml` define rules (see, gone, zone, count, motion, dwell, cooldown, follow-ups) and an expected sequence plus "never" list. The run ends with a PASS or FAIL scorecard, the same idea as the Task Arena, so these become Arena vision scorers later.
7. **Views.** Live colour video in the terminal (half-block characters, works over SSH), plain ASCII, an MJPEG page for the laptop browser, and an event log. `--record` saves the annotated video for the build log.

## Consequences

- The kids can play with face, hand and object tracking over the break with no new parts.
- Rung 8 gets most of its software done early; what remains is bus integration and CPU budgeting against the joint loop (risk "Pi can't hold 100 Hz with vision running": vision stays its own process, capped at 15 Hz when the arm is live).

## Open items

- Confirm the pan and tilt channels (lesson default P2 and P3) do not clash with the Fusion HAT+ motor-driver channels once the vacuum pump is wired (Tier 2).
- Measure the real field of view with `aether-eye calibrate` once the camera is in its tube, and write it into `aether.yaml`.
- If Picamera2 breaks inside the venv, record which numpy it needed, and pin it.
