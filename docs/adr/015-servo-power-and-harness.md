# ADR-015: Servo power, two bus chains, 5 A fuse and e-stop, harness as code

- Status: accepted (2026-12-13); changes the 8 A fuse in the plan to 5 A
- Owner: electrical-design; safety-reviewer signs off the e-stop
- Revisit when: the INA226 measures real currents (rung 7), or the custom power HAT (v1) replaces the board

## Context

The Waveshare Bus Servo Adapter (A) has two identical servo ports and is rated 5 A maximum (Waveshare FAQ). Each STS3215 stalls at 2.7 A at 12 V. On a daisy chain, the first cable carries the current of every servo after it, through 5264 connectors rated about 3 A per contact. Kids will run the arm on break days 6 and 7, so the e-stop can't wait until January.

## Decision

1. **Two chains, one per board port.**
   - Chain A: base and shoulder, which stay at the turntable.
   - Chain B: elbow, wrist pitch, wrist roll and gripper. Its cable runs up through the hollow pan, shoulder and elbow joints.
2. **12 V feed:**
   - The 12 V 10 A supply runs through an inline 5 A ATC fuse, then a latching mushroom e-stop (normally closed, 10 A DC), then the board's 5.5 × 2.1 mm jack.
   - Only +12 V is switched; ground returns directly.
   - Barrel pigtails splice the fuse and e-stop in without cutting the supply's lead.
3. **Harness as code.** `tools/harness.py` (`aether harness`) does three jobs:
   - **Current check:** it estimates each servo's peak current from the CAD-mass joint torques (gear ratio, Kt = 11.1 kg·cm/A, no-load current, ×1.2 dynamic factor) and checks each chain against 3 A, the total against the fuse and board, and the supply against the fuse.
   - **Cable lengths:** it routes each cable through waypoints taken from the CAD, adds slack loops for the joints it crosses, and picks the stock cable.
   - **Diagram:** it draws the WireViz diagram and cable list into `out/electrical/`.
4. **Dynamic factor 1.2, not 1.5.** At bring-up acceleration, the torque needed to accelerate the arm at the shoulder is about 0.17 kg·cm against 16 kg·cm static (about 1%), and about 5% at five times that acceleration. The 1.2 covers friction and backlash.

## Result

| | Peak (A) | Limit (A) |
| --- | --- | --- |
| Chain A: base 0.27 + shoulder 1.14 | 1.41 | 3.0 per connector |
| Chain B: elbow 0.97 + wrist pitch 0.81 + roll 0.29 + gripper 0.35 | 2.41 | 3.0 per connector |
| Total | 3.82 | 5.0 fuse and board |

A jammed servo at stall with the rest at peak draws about 5.4 A. The servo's own overload protection cuts in, and the slow fuse covers a sustained jam.

| Cable | Route | Needs | Stock |
| --- | --- | --- | --- |
| W1 | Board P1 to base | 157 mm | 300 mm |
| W2 | Base to shoulder, through the pan bore | 280 mm | 300 mm |
| W3 | Board P2 to elbow, through the pan and shoulder bores and the upper arm shell | 665 mm | 900 mm |
| W4 | Elbow to wrist pitch, through the elbow bore and the forearm shell | 359 mm | 900 mm (coil the spare, or crimp a 400 mm cable) |
| W5 | Wrist pitch to roll | 135 mm | 150 mm (the servo's own) |
| W6 | Wrist roll to gripper | 182 mm | 300 mm |

One Waveshare 5264 mixed pack (3 × 300 mm and 3 × 900 mm) covers W1, W2, W3, W4 and W6.

## Consequences

- Software keeps the 30% bring-up torque limit (ADR-014), so the real currents stay well under these peaks until the gates are passed.
- The INA226 on the 12 V line (January) turns these estimates into measurements; the check then uses measured values.
