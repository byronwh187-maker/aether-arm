# Arm v0: print and assembly guide (break days 4 to 6)

Before day 4, finish days 1 and 2 (coupons and gear rig, see `print-guide.md`). Copy the winning coupon values into `aether.yaml` (tolerances, insert hole, spline offset, gear thickness). Then run `python tools/check.py` and `python tools/build.py` so every plate below uses your printers' real fits.

![Arm v0 assembly](../images/arm_v0_assembly.png)

## Safety for young builders

- **Pinch points:** the steel pinion and aluminum gear mesh at every geared joint. The pinion hub's M5 set screw spins inside the guard chimney; keep the guards on whenever the arm runs. The rack and pinion in the gripper can also pinch. Keep fingers out of gear meshes and jaws whenever the 12 V supply is plugged in. Only an adult plugs in power.
- **Hot parts:** the nozzle (up to 300 °C) and the bed (up to 100 °C) stay hot after a print ends. Wait for the bed to cool below 40 °C before removing plates. Heat-set inserts go in with a soldering iron at about 230 °C, so this is an adult job; kids can place the inserts on the holes first.
- **Truss windows** in the fingers and arm are finger-sized: keep fingers out of them while the arm moves.
- **The shoulder spring stores energy.** Only an adult hooks, tensions or unhooks it, with a second person holding the arm upright (cord tension is lowest there, about 10 N). The porthole cover stays on whenever the arm is powered: a stretched spring closing is a pinch point. Never let go of a tensioned cord, and keep faces away from the mast top while rigging. Replace the cord at the first frayed strand.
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
| `x2d_day5_arm_links` | X2D | PETG-CF | upper arm, spring post (ADR-032). 0.2 mm, 5 walls, 25% gyroid, **no supports** |
| `x2d_forearm` | X2D | PETG-CF | forearm (ADR-034, ADR-036). 0.2 mm, 5 walls, 25% gyroid, **supports off** |
| `x2d_day5_elbow_drive` | X2D | PETG-CF | elbow coupler, hub, top hat. 0.2 mm, 5 walls, 40%. Skip if already printed |
| `p2s_day5_forearm_hatch` | P2S | PLA, brass | 0.2 mm, 3 walls, 20% |
| `x2d_day6_wrist_gripper` | X2D | PETG-CF | wrist bracket, gripper base, rail deck. 0.2 mm, 5 walls, 40% gyroid, no supports |
| `p2s_day6_gripper` | P2S | PETG | pinion, 2 racks, 2 fingers. 0.16 mm, 5 walls, 40%, no supports |
| `p2s_day6_gripper_cover` | P2S | PLA, brass | 0.2 mm |

Use the X2D's second nozzle for brass-colored PLA accents if you want the steampunk look. Structure stays PETG-CF.

## Kit table: every printed part

| Part | Printer, plate | Material, colour | Settings | Hardware |
| --- | --- | --- | --- | --- |
| base_housing (one piece: base + electronics bay) | X2D, day4_base_housing | PETG-CF, black | flat on its floor, 0.2 mm, 4 walls, 15% gyroid, brim or the 4 corner mouse ears, tree supports only for the arched windows; about 12 to 14 h | 8 M3 inserts (4 deck, 4 lid); 4 M2.5 × 6 for the Pi |
| base_deck, spring_cover | P2S, day4_base_deck | PLA, bronze | 0.2 mm, 3 walls, 20% | deck: 4 M3 × 10, 3 pilots under it for the pan stop (ADR-027); cover: 4 M2 × 8 |
| platter, pan_stop | X2D, day4_turntable | PETG-CF, black | 0.2 mm, 5 walls, 30% gyroid; pan_stop flange down | platter: 4 M3 inserts, lobe under the mast (ADR-028); 4" lazy-Susan bearing. pan_stop: 3 M3 × 6 up into the deck |
| spring_mast | X2D, day4_turntable | PETG-CF, black | on its side, 0.2 mm, 5 walls, 40%, no supports | 2 M3 inserts, 2 M3 × 8 from under the platter, 1 M3 × 25 pin + M3 nyloc (ADR-028) |
| shoulder_upright | X2D, day5_shoulder | PETG-CF, black | 0.2 mm, 5 walls, 30% gyroid | inserts per joint; 3 M3 × 12 per guard; 3 M3 inserts per joint gauge |
| hubs, couplers, retainer cups, sleds | X2D, with their joint | PETG-CF, black | 0.2 mm, 5 walls, 40% | per joint: 6 inserts in the hub top, 3 in the hub's axle end, 4 in the coupler top, a top-hat retainer + 3 M3 × 8 (ADR-027), 6 M3 × 8 clamp screws, 4 M3 × 10 link screws (see Hub_joint_assembly.pdf); per sled 2 M3 × 10, 1 insert, 1 M3 nut, 4 PA3.0 × 5 |
| guard_shoulder, guard_elbow (rings) + guard_lid_shoulder, guard_lid_elbow | P2S, day5_brass_trim | PLA, brass | ring: skirt top down, posts up; lid: flat, bosses up; 0.2 mm, 4 walls, 20% | no inserts: ring 3 M3 × 12 from the back into the posts; lid 3 M3 × 10 down into the ring (ADR-029) |
| joint gauges (2 sets: frame, sun, 6 planets, pointer, window, dial, pipe) | P2S, five `p2s_gauge_*` plates | PLA: brass, copper, black, red; clear PETG window | as placed, supports off, 3 walls, 20%; gears at 0.12-0.16 mm | per joint: 3 M3 × 10 countersunk (reused), 6 M2 × 8 self-tapping. See Joint_gauge_assembly.pdf (ADR-037) |
| upper_arm, upper_arm_eyelet (spring post) | X2D, day5_arm_links | PETG-CF, black | outer face down, 0.2 mm, 5 walls, 25% gyroid, no supports | 5 M3 inserts in the outer face (2 post, 3 joint gauge); 4 M3 × 10 to the shoulder; 2 M3 × 10 for the post; 3 M3 × 12 guard ring |
| forearm | X2D, x2d_forearm | PETG-CF, black | as above | no inserts; 4 M3 × 10 elbow bolts; 4 PA3.0 × 5 (with the servo) |
| forearm_hatch (channel cover) | P2S, day5_forearm_hatch | PLA, brass | inner face down, 0.2 mm, 3 walls, 20%, no supports | 4 M2 × 8 self-tapping |
| wrist_bracket, gripper_base, gripper_deck | X2D, day6_wrist_gripper | PETG-CF, black | 0.2 mm, 5 walls, 40% | bracket: 4 M3 × 6 + 4 PA3.0 × 5 (with the servos); base: 4 M3 inserts, 4 M3 × 8, 2 PA3.0 × 5; deck: 4 M3 × 8 countersunk (ADR-030) |
| gripper pinion, racks, fingers, cover | P2S, day6_gripper + day6_gripper_cover | PETG, black; cover brass PLA | 0.16 mm, 5 walls | racks: 2 M3 inserts each; pinion: 4 M3 × 6 (with the servo); fingers: 4 M3 × 8; cover: 2 M3 × 8 countersunk |
| feet × 6 | P2S, day4_feet | TPU if you have it, else PETG | flat face down, peg up, 0.2 mm, 100% | press in by hand; optional 10 mm rubber bumpers in the recess |
| pod_lid | P2S, day4_pod_lid | PLA or PETG, black | top face down (as placed), 0.2 mm, 4 walls, 20%, no supports | 4 M3 × 8 to the housing; 4 M3 × 8 from below into the crown; the e-stop's own panel nut |
| pod_crown, pod_duct | P2S, day4_pod_crown | PLA, brass (PETG if you have it) | roof down (as placed), 0.2 mm, 4 walls, 20%, no supports | 4 M3 inserts in the crown; 4 M2 × 8 self-tapping for the duct; CanaKit fan snaps in. See Fan_lid_assembly.pdf (ADR-035) |
| fan_gauge | P2S, day4_fan_gauge | any | as placed, no supports | print first: proves the fan's snap fit |

Bought for the spring: one Century Spring 80622 extension spring (MW Components 80622CS; 0.89 N/mm, 10.67 mm OD, 44.45 mm long) and 1.5 mm braided Dyneema or fishing cord.

## Before day 4: prepare the three pinion shafts (adult, about 30 min)

Bought per geared joint (base, shoulder, elbow): one goBILDA 8mm REX servo shaft (1922-0025-0036) and one goBILDA 2303 steel 40T pinion (2303-4008-0040), plus an M3 socket-head screw about 20 mm long. The brass spline pinions are no longer used (ADR-021).

1. Push the shaft's splined head onto the servo spline and screw it down with its long M3 screw.
2. Lay the printed **C-shim** (`pinion_shim`, 5.7 mm) on the servo case top around the spline boss and shaft head. Slide the pinion down the shaft **teeth first, hub up** until it rests on the shim. The shaft head drops into the recess under the teeth.
3. Tighten both M5 set screws (2.5 mm hex) onto the flats of the shaft. Slide the shim out sideways.
4. Mark the shaft level with the top of the pinion hub. Take the shaft off the servo.
5. **Adult:** cut the shaft at the mark with a hacksaw, the shaft held in a vise with soft jaws. File the cut end flat and take the burr off. **Cut aluminum is sharp:** deburr before kids handle it.
6. Measure the cut shaft. Fit an M3 screw about 2 mm longer than the shaft (nominal 18 mm shaft -> M3 x 20). A screw that is too long can bottom out in the servo.
7. Refit: shaft on the spline, new screw, the shim again, pinion teeth down on the shim, set screws tight, shim out. The screw head now sits on the hub top, below the link face.

## Servo into its sled (all three geared joints and the rig, ADR-022)

1. **(kids)** Plug both servo cables into the sockets on the servo's underside first.
2. **(kids)** Lower the servo into the sled, **spline toward the sled's long end with the round boss**. The cables drop into the pocket and leave through the side exit, toward the joint's tower.
3. **(kids)** Turn the sled over and drive **4 PA3.0 x 5 self-tapping screws** (in the servo's bag) up through the counterbored holes into the servo. Snug, not tight: they cut threads in plastic.
4. **(adult)** Set one M3 insert in the output-end boss (from below). **(kids)** Drop an M3 nut into the hex pocket of the far-end boss (from the top, before step 2).
5. **(kids)** Zip-tie the cables to the shelf beside the exit.
6. Then bolt the sled to the joint plate from below: an **M3 x 10 into the insert** and an **M3 x 10 into the nut**. Set the gear mesh before tightening.

Pinch point: keep fingers out from under the servo while it's being screwed in. The cable pocket is open underneath.

## Day 4: base and turntable (about 5 h of printing)

1. Print the housing, deck and turntable plates. **(kids)** Check each print against `out/renders/arm_v0_side.png`.
2. Adult: set M3 inserts into the 4 housing corner posts, the 4 platter holes, the 6 holes in the top face of each hub, the 3 holes in the bottom (axle end) of each hub, the 4 plain holes in the top face of each coupler. The coupler's 6 counterbored holes take no inserts: they are clearance holes for the clamp screws.
3. **(kids)** Build the base gear joint (step by step in `Hub_joint_assembly.pdf`). Press a 6806 bearing into the pocket on top of the housing's tower, push the hub's axle down into it, drop the 80T gear on the hub **flat (web) face down**, then set the base coupler tube in the gear's rim pocket, tube up, and drop **6 M3 × 8** down the counterbores that run through the tube, into the hub's inserts (2.5 mm key, about 26 mm reach). The coupler clamps the gear's web against the hub flange. (M3 × 10 is too long: it bottoms out in the hub before it clamps.) Turn the housing on its side and fit the **top-hat retainer** up through the floor hole: first open the thin printed skin over its wire hole and 3 screw holes with a knife. Its rim sits on the bearing's inner race and its flange just under the floor; drive **3 M3 × 8** down the tube into the axle-end inserts (2.5 mm key, about 30 mm reach). A pull on the arm now goes into the floor, not the bearing's fit (ADR-027).
4. **(kids)** Slide the base servo sled into the housing slots, with the pinion and cut shaft already fitted (see above). Set the mesh with a business card of play, then tighten the 2 M3 × 10.
5. Screw the **pan stop ring** to the deck's underside first: 3 M3 × 6 up through its flange into the 3 pilots (on a deck printed before Dec 23, drill 2.6 mm × 3.5 mm deep through the ring's holes). Then screw the deck onto the housing (4 M3 × 10). Drop the 4-inch lazy-Susan bearing into its recess. Adult: set 3 M3 inserts in the tube top (the 3 plain holes). Bolt the platter to the tube with 3 M3 × 8 down through its counterbored holes (ADR-024).
6. Spin it by hand. It should turn freely with a small, even click of gear backlash.
7. Screw the spring mast to the platter from underneath (2 M3 × 8 into its inserts; an M3 × 10 bottoms out in the mast). Leave the spring out until day 5.

## Day 5: shoulder and upper arm (about 6 h of printing)

1. Print the shoulder and upper-arm plates. Adult sets the inserts.
2. **(kids)** Build the shoulder gear joint into the upright the same way (bearing, hub, gear web down, coupler grooved face down, 6 M3 × 8) and fit its servo sled. The platter must already be screwed to the coupler tube (the shoulder covers those screws). Fit the shoulder's top-hat retainer from the back face (3 M3 × 8 down its tube), then the guard ring (step 4) BEFORE the gear; the joint gauge then goes on over 3 printed 3 mm spacers with M3 × 10 countersunk. Bolt the upright to the platter with **4 M3 × 12** down through the 8 mm foot lugs, outside the gussets, into the platter's inserts (pictures: `Shoulder_assembly.pdf`, ADR-025/026).
3. **(kids)** Build the elbow joint into the top of the upper arm the same way. Lead the elbow cable (W3) through the upper arm first, then bolt its bottom to the shoulder coupler: 4 M3 × 10 down the deep wells, with a hex key shaft over 25 mm. Pictures: `Arm_links_assembly.pdf` (ADR-032).
4. Each brass gear guard is two parts (ADR-029). The **ring** goes on **before the gear**, right after the hub and top hat: three M3 × 12 come up through the plate and thread straight into its posts (snug, don't strip them). The gear then drops in through the open top. After the coupler and mesh are set, the **lid** goes on: three M3 × 10 down through its bosses into the ring. Screw the brass joint gauge onto the back of the shoulder and elbow over their 3 mm spacers, M3 × 10 countersunk (the shoulder one has its cable notch pointing down).
5. **Rig the spring (adult).** With a second person holding the arm upright:
   - Cover off. Tie the cord to the spring's top loop, feed it up the slot, through the guide and out of the mouth.
   - Lower the spring into the slot and pin its bottom loop on the lower (4 mm) hole: M3 × 25 from the outboard face, nyloc inboard, snug.
   - Arm held upright: tie the cord to the eyelet post so the spring is **56 mm loop to loop** (stretched 12 mm). That rigging makes the spring act as if it had zero free length. Pictures and numbers: `Spring_mast_and_retention.pdf` (ADR-028).
   - Cover on: 4 M2 × 8.
   - Check: lift the arm level and let go gently. It should sink slowly, not drop and not spring up.
6. The spring post is a separate part: 2 M3 × 10 into the upper arm's outer face, fitted before rigging. The upper arm has no cover (ADR-032).
7. Before fitting each pinion, give the servo its ID and center it from the Pi (follow the `bringup-servo` skill):
   - `aether servo set-id 1 <id> --yes`, with only that servo connected.
   - `aether servo center <id>`.
   - Fit the pinion (teeth down on the C-shim, set screws tight) with the arm upright, so the zero pose is upright.

   **(kids)** can practise every command first with `--mock`, which needs no hardware.

## Day 6: forearm, wrist and gripper (about 4 h of printing)

1. Print the wrist and gripper plates (the forearm is on the arm links plate).
2. **(kids)** Feed the wrist cable (W4) out through the window under the elbow servo, up the elbow gauge's steam pipe, through the elbow bore and out of the forearm's round opening. Bolt the forearm to the elbow coupler: 4 M3 × 10 down the deep wells. Centre the wrist-pitch servo and lower it into its bay from the inside with no wires under it, output shaft toward the arm's centre line. 4 PA3.0 × 5 from the outer face. From outside, push W4 and the wrist-roll lead (W5) into the servo through the window; W5 leaves at the tip. Lay W4 and its spare length in the open channel and fit the brass cover (4 M2 × 8, snug), with no wire under its edge (ADR-036). **Pinch point:** the forearm folds past the shoulder.
3. Build the wrist and gripper on the bench, following `Gripper_assembly.pdf` (ADR-030): roll servo in the bracket (4 PA3.0 × 5), gripper base on its horn (4 M3 × 8 from inside the box), gripper servo, rail deck (4 M3 × 8 countersunk, flush).
4. **(kids)** Slide the two racks in from opposite sides until each thick end sticks out 14 mm past the deck. Drop the pinion between them, nudge until it lines up with the horn, 4 M3 × 6. Brass cover, then the fingers (2 M3 × 8 each). **Pinch point:** racks and pinion; unplug 12 V first and keep the cover on. Last, bolt the bracket to the wrist-pitch horn (4 M3 × 6).
5. First powered test: one joint at a time with `aether servo jog <joint> 5`, payload off, 12 V supply current-limited to 1 A where possible. The countdown before each move is the cue for everyone to step back.

## Electronics pod (day 4 print, day 6 fit; adult does all power wiring)

One plug powers everything (ADR-017). The electronics bay is printed in one piece with the base (ADR-018) and holds the Pi 5 with its Fusion HAT+, the HAT's battery, the 12 V to 5 V buck, the GX16 power inlet and the e-stop.

1. **Feet:** press the six feet into the holes under the housing (four under the base corners, two under the bay). The crush ribs hold them. Kids can do this.
2. **Inlet (adult, soldering):** the GX16 panel part with **male pins** goes in the pod's rear wall. The supply side gets the **female** plug, so no live pin is ever exposed. Make the adapter from one barrel-socket pigtail and the GX16 plug: pin 1 = +12 V (red), pin 2 = ground (black). Check polarity with a meter before the first plug-in.
3. **Two fuses (adult):** inside the pod, split +12 V from the inlet into two fuse holders. The **5 A** fuse feeds the e-stop and then the servo board through the bulkhead opening. The **2 A** fuse feeds the buck. Ground goes straight from the inlet to the board and the buck.
4. **Pi branch:** buck on its floor clips, USB-C into the Fusion HAT+. Battery in its cradle, then the Pi on its four standoffs (M2.5 × 6) with the HAT on top. Don't plug the CanaKit supply into the Pi: the HAT powers it through the header.
5. **E-stop on the lid:** NC contact in the servo +12 V line. NO contact to a Fusion HAT+ GPIO pin and ground, so the software sees the e-stop pressed.
6. **INA219 sensors (in the base):** one per servo chain, slid into the card guides on the base's rear wall. Address jumpers: chain A = 0x40 (no jumper), chain B = 0x41 (A0 bridged). Power them from the HAT's **3.3 V**, not 5 V, so the I2C lines stay at Pi-safe levels.

Safety for young builders:
- **Batteries:** the two 18650 cells live under the Pi. Only an adult fits or removes them. Never pinch, puncture or short them. Don't run the pod with the lid off and cells exposed.
- **Hot parts:** the buck and the Pi's cooler get warm. Keep the fan grille and the lid's louvres clear.
- **Pinch point:** the turntable passes 4 mm from the fan cover, and the arm can fold back over the pod lid. Keep hands off the lid while the arm is powered, and reach for the e-stop from the side.

## Wiring (day 6, adult with kids helping)

The diagram is in `out/electrical/harness.svg` (`aether harness` regenerates it). ADR-015 and ADR-017 explain the choices.

1. **Power feed (adult):** done in the pod section above: inlet, two fuses, e-stop, then through the bulkhead opening to the board's DC jack.
2. **Board:** set the Bus Servo Adapter (A) jumper to **B**, then press the board down into its cradle on the base floor until both side latches click. No screws. USB-C to the Pi through the bulkhead opening.
3. **Chain A (kids, adult cuts):** board port 1 to the base servo (300 mm cable W1). About 6 cm from the board end, an adult cuts **only the red wire** and puts its two ends in the INA219's VIN+ (board side) and VIN- (servo side). Black and white stay uncut. Then the base servo's second port to the shoulder servo (300 mm, W2), up through the base bore.
4. **Chain B (kids, adult checks):** board port 2 to the elbow servo with the 900 mm cable (W3). Its red wire is looped through the second INA219 the same way. It feeds up through the base bore, into the shoulder gauge's steam pipe, through the shoulder bore, along the corridor inside the upper arm, and out of the slot under the elbow servo, where it plugs in from outside. Then:
   - Elbow to wrist pitch: 900 mm (W4), through the elbow gauge's steam pipe and the elbow bore into the forearm (never through the tower slot: the top hat turns there). Fold the spare into the channel under the cover.
   - Wrist pitch to roll: the servo's own 150 mm lead (W5).
   - Roll to gripper: 300 mm (W6).
5. **Tie-downs:** zip-tie each cable to the anchors as you go: two on the base floor, two on the bay floor, one at the two slots beside the upper arm's shoulder opening. In the forearm, the hatch keeps the cable in its corridor.
6. **Slack loops:** leave a loose loop where each cable crosses a joint (about 6 cm at the base and wrist roll, 5 cm at the shoulder and elbow). Move each joint by hand through its range before power-up and check that nothing pulls tight.
7. **Before switching on:** e-stop pressed in, everything plugged, hands clear. Release the e-stop, then `aether servo scan` should find all six IDs.

Safety: 12 V can't shock you, but a short circuit heats wires fast. Never plug or unplug servos with power on, and always press the e-stop first. The e-stop is the first thing every builder learns to use.

## Limits for v0

- Payload: 300 g anywhere in reach (414 mm) with the spring rigged (ADR-013). Without the spring, keep loads at or under about 130 g at full stretch.
- Measure and record each joint's backlash and the max load lifted in `docs/build-log.md`.
