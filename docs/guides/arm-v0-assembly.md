# Arm v0: print and assembly guide (break days 4 to 6)

Before day 4, finish days 1 and 2 (coupons and gear rig, see `print-guide.md`). Copy the winning coupon values into `aether.yaml` (tolerances, insert hole, spline offset, gear thickness). Then run `python tools/check.py` and `python tools/build.py` so every plate below uses your printers' real fits.

![Arm v0 assembly](../images/arm_v0_assembly.png)

## Safety for young builders

- **Pinch points:** the brass pinion and aluminum gear mesh at every geared joint. The rack and pinion in the gripper can also pinch. Keep fingers out of gear meshes and jaws whenever the 12 V supply is plugged in. Only an adult plugs in power.
- **Hot parts:** the nozzle (up to 300 °C) and the bed (up to 100 °C) stay hot after a print ends. Wait for the bed to cool below 40 °C before removing plates. Heat-set inserts go in with a soldering iron at about 230 °C, so this is an adult job; kids can place the inserts on the holes first.
- **Truss windows** in the gripper and arm are finger-sized: keep fingers out of them while the arm moves.
- **Sharp carbon-fiber edges:** PETG-CF leaves sharp edges and fine dust when trimmed or sanded. Adults do the deburring, with gloves and a mask, then wipe the parts. Throw supports away rather than snapping them by hand near the face.
- **Servos can move suddenly** on power-up. Start every test with the arm clear of hands and the e-stop (pull the 12 V plug) within reach.
- Steps marked **(kids)** are safe for kids with an adult nearby.

## Print settings

| Plate | Printer | Material | Settings |
| --- | --- | --- | --- |
| `x2d_day4_base_housing` | X2D | PETG-CF | 0.2 mm, 4 walls, 20% gyroid, tree supports for the window tops |
| `p2s_day4_base_deck` | P2S | PLA (bronze) | 0.2 mm, 3 walls, 20% |
| `x2d_day4_turntable` | X2D | PETG-CF | 0.2 mm, 5 walls, 30% gyroid |
| `x2d_day5_shoulder` | X2D | PETG-CF | 0.2 mm, 5 walls, 30% gyroid, supports on for the foot |
| `x2d_day5_upper_arm` | X2D | PETG-CF | 0.2 mm, 5 walls, 30% gyroid |
| `x2d_day6_forearm_wrist` | X2D | PETG-CF (forearm), brass PLA (cover) | 0.2 mm, 4 walls, 25% gyroid. Shell prints skin-down with no supports |
| `p2s_day6_gripper` | P2S | PLA or PETG | 0.16 mm for the pinion and rack teeth, 4 walls, tree supports under the rack teeth, cradle and truss rail |

Use the X2D's second nozzle for brass-colored PLA accents if you want the steampunk look. Structure stays PETG-CF.

## Day 4: base and turntable (about 5 h of printing)

1. Print the housing, deck and turntable plates. **(kids)** Check each print against `out/renders/arm_v0_side.png`.
2. Adult: set M3 inserts into the 4 housing corner posts, the 4 platter holes and the hub/coupler holes.
3. **(kids)** Build the base gear joint exactly like the day-2 rig. Press a 6806 bearing into the deck, the hub through it, the 80T gear on the hub, then the base coupler tube on top with 6 M3 × 10.
4. **(kids)** Slide the base servo sled into the housing slots, with the brass pinion on the spline. Set the mesh with a business card of play, then tighten 2 M3 × 12.
5. Screw the deck onto the housing (4 M3 × 10). Drop the 4-inch lazy-Susan bearing into its recess, then bolt the platter to the coupler tube.
6. Spin it by hand. It should turn freely with a small, even click of gear backlash.

## Day 5: shoulder and upper arm (about 6 h of printing)

1. Print the shoulder and upper-arm plates. Adult sets the inserts.
2. **(kids)** Build the shoulder gear joint into the upright (bearing, hub, gear, coupler) and fit its servo sled. Bolt the upright foot to the platter with 4 M3 × 10.
3. **(kids)** Build the elbow joint into the top of the upper arm the same way. Bolt the bottom of the upper arm to the shoulder coupler (4 M3 × 10).
4. Before fitting each pinion, set the servo's ID and move it to its center position (2048) with Feetech's FD debug tool over the driver board's USB, following the `bringup-servo` skill. Then fit the pinion with the arm upright, so the zero pose is upright. (An `aether servo` command replaces this step in Sprint 3.)

## Day 6: forearm, wrist and gripper (about 4 h of printing)

1. Print the forearm/wrist and gripper plates.
2. Bolt the forearm to the elbow coupler through the open shell (4 M3 × 10). **(kids)** Feed the wrist servo cables into the shell through the root hole and out at the cradle. Close the shell with the brass cover and 3 M2 × 8 self-tapping screws. The closed box is what makes the forearm stiff in twist, so always fit the cover before running the arm. Mount the wrist-pitch servo in the forearm cradle and the wrist bracket on its horn (4 M2 screws on the 14 mm horn circle).
3. Mount the wrist-roll servo in the bracket, then the gripper base on its horn.
4. **(kids)** Slide the rack into the T-slot. Press the 20T printed pinion onto the gripper servo horn. Check that the jaws open and close by hand before power.
5. First powered test: one joint at a time, small moves at low speed from the FD tool, payload off, 12 V supply current-limited to 1 A where possible.

## Limits for v0

- Payload: up to 300 g with the elbow bent or the arm near vertical. At full stretch (394 mm), keep it at or under 180 g until the shoulder spring is fitted in v0.1 (ADR-012).
- Measure and record each joint's backlash and the max load lifted in `docs/build-log.md`.
