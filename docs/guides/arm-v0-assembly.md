# Arm v0: print and assembly guide (break days 4 to 6)

Before day 4, finish days 1 and 2 (coupons and gear rig, see `print-guide.md`). Copy the winning coupon values into `aether.yaml` (tolerances, insert hole, spline offset, gear thickness). Then run `python tools/check.py` and `python tools/build.py` so every plate below uses your printers' real fits.

![Arm v0 assembly](../images/arm_v0_assembly.png)

## Safety for young builders

- **Pinch points:** the brass pinion and aluminum gear mesh at every geared joint. The rack and pinion in the gripper can also pinch. Keep fingers out of gear meshes and jaws whenever the 12 V supply is plugged in. Only an adult plugs in power.
- **Hot parts:** the nozzle (up to 300 °C) and the bed (up to 100 °C) stay hot after a print ends. Wait for the bed to cool below 40 °C before removing plates. Heat-set inserts go in with a soldering iron at about 230 °C, so this is an adult job; kids can place the inserts on the holes first.
- **Truss windows** in the gripper and arm are finger-sized: keep fingers out of them while the arm moves.
- **The shoulder spring stores energy.** Only an adult hooks, tensions or unhooks it, with the arm resting horizontal on a support. Never let go of a tensioned cord, and keep faces away from the mast top while rigging. Replace the cord at the first frayed strand.
- **Gear guards stay on.** The brass guards cover the gear meshes. Don't power the arm with a guard removed.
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

## Kit table: every printed part

| Part | Printer, plate | Material, colour | Settings | Hardware |
| --- | --- | --- | --- | --- |
| base_housing | X2D, day4_base_housing | PETG-CF, black | 0.2 mm, 4 walls, 20% gyroid, tree supports for the arches | 4 M3 inserts, 4 feet pads |
| base_deck | P2S, day4_base_deck | PLA, bronze | 0.2 mm, 3 walls, 20% | 4 M3 × 10 |
| platter | X2D, day4_turntable | PETG-CF, black | 0.2 mm, 5 walls, 30% gyroid | 4 M3 inserts; 4" lazy-Susan bearing |
| spring_mast | X2D, day4_turntable | PETG-CF, black | on its side, 0.2 mm, 5 walls, 40%, no supports | 2 M3 inserts, 2 M3 × 10 from under the platter, 1 M3 × 20 pin |
| shoulder_upright, upper_arm | X2D, day5 plates | PETG-CF, black | 0.2 mm, 5 walls, 30% gyroid | inserts per joint; 3 M3 × 10 per guard; 3 M3 inserts per medallion |
| hubs, couplers, sleds | X2D, with their joint | PETG-CF, black | 0.2 mm, 5 walls, 40% | 6 M3 × 10 per joint clamp, 2 M3 × 12 per sled |
| guard_shoulder, guard_elbow | P2S, day5_brass_trim | PLA, brass | lid down, 0.2 mm, 3 walls, 20% | 3 M3 inserts in the posts |
| medallion_shoulder, medallion_elbow | P2S, day5_brass_trim | PLA, brass (ironing on) | 0.16 mm, 3 walls | 3 M3 × 8 countersunk each |
| upper_arm_cover, forearm_cover | P2S, day5_brass_trim | PLA, brass | 0.2 mm, 3 walls, 20% | 3 M2 × 8 self-tapping each |
| forearm, wrist_bracket | X2D, day6_forearm_wrist | PETG-CF, black | 0.2 mm, 4 walls, 25% gyroid | 4 M3 × 10 elbow bolts; 4 M2 horn screws |
| gripper_base, rack, pinion | P2S, day6_gripper | PETG, black | 0.16 mm for teeth, 4 walls, tree supports | horn screws, 1 M3 |

Bought for the spring: one Century Spring 80622 extension spring (MW Components 80622CS; 0.89 N/mm, 10.67 mm OD, 44.45 mm long) and 1.5 mm braided Dyneema or fishing cord.

## Day 4: base and turntable (about 5 h of printing)

1. Print the housing, deck and turntable plates. **(kids)** Check each print against `out/renders/arm_v0_side.png`.
2. Adult: set M3 inserts into the 4 housing corner posts, the 4 platter holes and the hub/coupler holes.
3. **(kids)** Build the base gear joint exactly like the day-2 rig. Press a 6806 bearing into the deck, the hub through it, the 80T gear on the hub, then the base coupler tube on top with 6 M3 × 10.
4. **(kids)** Slide the base servo sled into the housing slots, with the brass pinion on the spline. Set the mesh with a business card of play, then tighten 2 M3 × 12.
5. Screw the deck onto the housing (4 M3 × 10). Drop the 4-inch lazy-Susan bearing into its recess, then bolt the platter to the coupler tube.
6. Spin it by hand. It should turn freely with a small, even click of gear backlash.
7. Screw the spring mast to the platter from underneath (2 M3 × 10 into its inserts). Leave the spring out until day 5.

## Day 5: shoulder and upper arm (about 6 h of printing)

1. Print the shoulder and upper-arm plates. Adult sets the inserts.
2. **(kids)** Build the shoulder gear joint into the upright (bearing, hub, gear, coupler) and fit its servo sled. Bolt the upright foot to the platter with 4 M3 × 10.
3. **(kids)** Build the elbow joint into the top of the upper arm the same way. Bolt the bottom of the upper arm to the shoulder coupler (4 M3 × 10).
4. Fit each brass gear guard after its gear mesh is set: three M3 × 10 screws come up through the plate into the guard posts. Screw the brass medallions onto the back of the shoulder and elbow (the shoulder one has its cable notch pointing down).
5. **Rig the spring (adult).** With the arm resting level on a support:
   - Hook the spring onto the lower (3 mm) pin in the mast.
   - Tie the cord to the spring and feed it up through the guide.
   - Tie it to the eyelet post with the spring just starting to stretch when the arm is upright. That rigging makes the spring act as if it had zero free length.
   - Check: lift the arm level and let go gently. It should sink slowly, not drop and not spring up.
6. Close the upper arm with the brass cover (3 M2 × 8).
7. Before fitting each pinion, give the servo its ID and center it from the Pi (follow the `bringup-servo` skill):
   - `aether servo set-id 1 <id> --yes`, with only that servo connected.
   - `aether servo center <id>`.
   - Fit the pinion with the arm upright, so the zero pose is upright.

   **(kids)** can practise every command first with `--mock`, which needs no hardware.

## Day 6: forearm, wrist and gripper (about 4 h of printing)

1. Print the forearm/wrist and gripper plates.
2. Bolt the forearm to the elbow coupler through the open shell (4 M3 × 10). **(kids)** Feed the wrist servo cables into the shell through the root hole and out at the cradle. Close the shell with the brass cover and 3 M2 × 8 self-tapping screws. The closed box is what makes the forearm stiff in twist, so always fit the cover before running the arm. Mount the wrist-pitch servo in the forearm cradle and the wrist bracket on its horn (4 M2 screws on the 14 mm horn circle).
3. Mount the wrist-roll servo in the bracket, then the gripper base on its horn.
4. **(kids)** Slide the rack into the T-slot. Press the 20T printed pinion onto the gripper servo horn. Check that the jaws open and close by hand before power.
5. First powered test: one joint at a time with `aether servo jog <joint> 5`, payload off, 12 V supply current-limited to 1 A where possible. The countdown before each move is the cue for everyone to step back.

## Wiring (day 6, adult with kids helping)

The diagram is in `out/electrical/harness.svg` (`aether harness` regenerates it). ADR-015 explains the choices.

1. **Power feed (adult):** connect the supply to the fuse (5 A), then the e-stop, then the board's DC jack, using barrel pigtails so the supply's own lead stays uncut. Only the red +12 V wire goes through the fuse and e-stop. Mount the e-stop where an adult can slap it without reaching over the arm.
2. **Board:** screw the Bus Servo Adapter (A) to its bracket on the base floor, jumper on **B**, USB-C to the Pi.
3. **Chain A (kids):** board port 1 to the base servo (300 mm cable W1), then the base servo's second port to the shoulder servo (300 mm, W2), up through the base bore.
4. **Chain B (kids, adult checks):** board port 2 to the elbow servo with the 900 mm cable (W3). It feeds up through the base bore, out of the shoulder's medallion notch, through the shoulder bore, along the inside of the upper arm shell, and in through the elbow tower window. Then:
   - Elbow to wrist pitch: 900 mm (W4), through the elbow bore and along the forearm shell. Coil the spare in the shell.
   - Wrist pitch to roll: the servo's own 150 mm lead (W5).
   - Roll to gripper: 300 mm (W6).
5. **Slack loops:** leave a loose loop where each cable crosses a joint (about 6 cm at the base and wrist roll, 5 cm at the shoulder and elbow). Move each joint by hand through its range before power-up and check that nothing pulls tight.
6. **Before switching on:** e-stop pressed in, everything plugged, hands clear. Release the e-stop, then `aether servo scan` should find all six IDs.

Safety: 12 V can't shock you, but a short circuit heats wires fast. Never plug or unplug servos with power on, and always press the e-stop first. The e-stop is the first thing every builder learns to use.

## Limits for v0

- Payload: 300 g anywhere in reach (414 mm) with the spring rigged (ADR-013). Without the spring, keep loads at or under about 130 g at full stretch.
- Measure and record each joint's backlash and the max load lifted in `docs/build-log.md`.
