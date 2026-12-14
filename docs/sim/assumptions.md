# Physics assumptions in the simulation (rung 3)

Every number the simulator uses that was not measured on our own parts. The values live in `aether.yaml` under `physics:`. Each row says how we will replace the guess with a measurement, and which rung does it.

| # | Assumption | Value used | Why it matters | How we retire it |
| --- | --- | --- | --- | --- |
| 1 | Printed part mass = CAD volume × density × fill | 1.30 g/cm³ × 0.55 | Sets every torque | Weigh the test prints on a kitchen scale; put measured grams into the yaml (rung 6) |
| 2 | Mass spread evenly through each part | uniform density | Centre of mass is slightly off where walls are thick | Fine for now; balance tests on the real arm |
| 3 | Bought parts (vitamins) | servo 55 g (datasheet), pinion 18 g, wheel 21 g, bearing 20 g (estimates) | Servo mass dominates | Weigh gears and bearings when they arrive |
| 4 | Screws, inserts and cables | +5% of each link | Small | Weigh the assembled links |
| 5 | Servo torque and speed | stall 30 kg·cm, rated 10, 0.222 s/60° at 12 V, linear | Saturation in fast moves | Bench test one servo with a lever and a known weight (rung 6) |
| 6 | No thermal derating | full torque at any temperature | Long holds near limit will heat the shoulder servo | Log temperature during the 10-minute hold test |
| 7 | Gears: 90% efficient, rigid, no backlash | η 0.9 | Small accuracy errors; impacts look sharper than real | Measure backlash with a dial indicator or the servo encoder |
| 8 | Servo is an ideal stiff position loop | kp 30 N·m/rad at the horn | Tracking error and overshoot | Step-response test with `aether servo` logging (rung 6) |
| 9 | Joint friction, damping, rotor inertia | 0.02 N·m, 0.05 N·m·s/rad, 2e-4 kg·m² | Damping of falls and settling | Pendulum swing test on each joint |
| 10 | **Unpowered servo back-drive** | free-wheeling, only the friction above | **Drop test is a worst case.** The real STS3215 gearbox (about 345:1) resists being turned by hand | Power-off test on the assembled arm, hand near the e-stop |
| 10b | Unpowered servo back-drive in the SIL bus (rung 5) | 2 kg·cm at the servo shaft, as joint friction | The simulated arm holds a light pose when unpowered, as real STS3215s do | Measure with a torque gauge or a spring scale on the horn (rung 6) |
| 11 | Spring is ideal zero-length and linear | Century 80622, 0.89 N/mm ±10%, cord massless, guide frictionless | Balance at the shoulder | Hang known weights on one spring and measure stretch |
| 12 | Contacts | MuJoCo soft contacts, friction 0.8, CoACD convex pieces | Grip and collision map | Grip test with the real box |
| 13 | Links are rigid | no bending | Tip sag is ignored | FEA on upper arm and forearm (analysis ladder), then measure tip sag |
| 14 | Base bolted down | base never tips | Real kit may be on a loose table | Tip-over check with the base on a table, no clamps |
| 15 | Cables exert no force | none | Cables add drag at the elbow and wrist | Watch the elbow load reading with cables fitted |
| 16 | Payload | 300 g box, 60×40×40 mm | Defines the test | Use the same box on the real arm |

**What this means:** the torque results (T1) are only as good as rows 1, 3 and 5. They already agree with the hand calculation within 5%. Weighing printed parts is the most valuable next measurement. The drop result (T2) is pessimistic because of row 10.
