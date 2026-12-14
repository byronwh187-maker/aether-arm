# Telescope eye quick start

Make the kit camera watch, recognise and follow things, before the arm moves. Everything here also runs on the laptop with `--mock` (a synthetic room) or `--source 0` (the laptop webcam).

## Safety first (read this with the kids)

- **Power off before touching the camera ribbon.** Plugging it in live can kill the camera.
- **Pinch point:** the pan-tilt bracket can nip fingers between the tilt arm and the base when it moves. Keep fingers off it while a program is running. Press Ctrl-C to stop.
- The pan-tilt servos are small, but they move on their own while tracking. Hair and loose sleeves away from the bracket.
- An adult does the first `aether-eye head sweep`, to confirm the tube clears the pod lid at full tilt.

## 1. Wire it (power off)

| Part | Where it goes |
| --- | --- |
| Camera ribbon | Pi 5 camera port, through the Fusion HAT+ slot. The Pi 5 port is the narrow 22-pin type: use the Pi 5 cable (narrow end at the Pi) |
| Pan servo (left-right) | Fusion HAT+ PWM **P2** (brown to GND, red to 5V, orange to signal) |
| Tilt servo (up-down) | Fusion HAT+ PWM **P3** |

The channels are in `aether.yaml` under `head:`, so a different wiring is a one-line change.

## 2. Install (once, on Raspberry Pi OS Bookworm)

```bash
git clone https://github.com/byronwh187-maker/aether-arm && cd aether-arm
git checkout vision-eye            # until it is merged
bash tools/pi_setup_vision.sh      # apt packages, Fusion HAT+ library, venv, MediaPipe, models
source .venv/bin/activate
aether-eye check --servos          # every line should say OK
```

If the check says the camera works only through `rpicam-vid`, that is fine: add `--source rpicam` to the commands below.

## 3. Try it

| Command | What happens |
| --- | --- |
| `aether-eye head sweep` | Head looks left, right, down, up. Confirms the limits |
| `aether-eye calibrate` | Measures the field of view and tells you if a servo turns the wrong way |
| `aether-eye view` | Live camera in the terminal with moving things boxed |
| `aether-eye view --detect face,hands,objects --view web` | Open `http://raspberrypi.local:8080` on the laptop |
| `aether-eye track face` | The eye turns to follow your face. Walk around the room |
| `aether-eye track gesture:Open_Palm` | Follows only a hand showing an open palm |
| `aether-eye track object:cup` | Follows a cup (80 everyday object types work) |
| `aether-eye track color:red` | Follows anything bright red (a ball, a block) |
| `aether-eye track motion` | Glances at whatever moves, pauses, looks again |
| `aether-eye watch greeter --say-cmd 'espeak-ng "{text}"'` | Says hello when someone arrives, goodbye when they leave |
| `aether-eye watch gestures` | Wave, then thumbs up: a two-step "Simon says" with PASS or FAIL |
| `aether-eye demos` | Lists every scenario in `tasks/vision/` |

Add `--record runs/today.mp4` to keep a video for the build log. Add `--no-move` to see where it would look without moving the servos.

## 4. Make your own scenario

Copy `tasks/vision/greeter.yaml`, change the rules, and run `aether-eye watch my_file.yaml`. The header of `src/aether/vision/rules.py` lists every condition. Each run ends with a scorecard: which expected outcomes happened, in order, and whether anything on the "never" list fired.

## If something is wrong

| Symptom | Fix |
| --- | --- |
| Head turns away from the target | `aether-eye calibrate`, then set `invert: true` for that axis in `aether.yaml` |
| Head overshoots and wobbles | Lower `head.tracking.kp` (try 0.25) |
| Head is sluggish | Raise `kp` (up to 0.6) or `max_speed_dps` |
| Head jitters when the target is still | Raise `deadband_deg` to 2.5 |
| Picture upside down or mirrored | `vflip` / `hflip` under `head.camera` |
| `Permission denied` from fusion_hat | Run once with `sudo .venv/bin/aether-eye ...`, or add your user to the `i2c` and `gpio` groups |
