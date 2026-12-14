# ADR-018: DFMA pass before the build week, one-piece base housing

Status: accepted, 2026-12-13

## Context
The arm is printed and assembled by the family over the Christmas break (home Dec 20, flying out Dec 27). Before the files are final, every printed part was reviewed for fastening, mounting, cable management, ease of assembly and printability. Edges should be broken and filleted.

## Decisions
- **One-piece housing, drawn as one part:** a single 236 × 150 mm R20 outline, one floor (6 mm under the gear stack, 3 mm under the bay), one continuous 3 mm perimeter wall and an internal bulkhead, carrying every interface of the earlier base and pod. The deck and bay lid meet on the bulkhead seam. The base and the electronics bay print as one part (236 × 150 mm on the X2D's 256 mm bed). The base's rear wall becomes an internal bulkhead with a 52 × 40 mm cable opening.
  - This removes 4 screws, 4 inserts, 2 locating pegs and a doubled wall.
  - The two tops stay separate: the deck under the turntable, and the bay lid for service.
- **Separate press-in feet (6).** The housing prints flat on its floor with no supports under it. The feet have crush ribs (5.8 mm peg into a 6.2 mm hole), print in TPU or PETG, and take an optional rubber bumper.
- **Screwless servo-board cradle.** Corner pads, L-posts and two flexing latch tabs. Waveshare publishes the board size (42 × 33 mm) but not its hole spacing, so the cradle doesn't need it.
- **Cable management:**
  - Zip-tie anchors on the base floor (2), the bay floor (2) and inside the upper arm shell (1, placed automatically on solid skin).
  - **Bug fixed:** the forearm's internal truss ribs blocked the wrist cables entirely. They now have a channel along their tops, under the cover, and keep their lower 60% as shear webs.
- **Locating features:** the bay lid has a lip that drops inside the walls. The INA219 sensors slide into card guides and the deck holds them in.
- **Edge finishing** (`cad/finish.py`, applied by `aether build`, cached):
  - Every convex edge gets a 0.8 mm fillet, falling back to 0.4 and 0.2 mm on thin ribs.
  - Every first-layer edge gets a 0.4 mm chamfer against elephant's foot.
  - Concave corners stay sharp on purpose, so bearings, servos, sleds and inserts seat flush.
  - The gear teeth of the gripper pinion and rack get the chamfer only.
  - OCCT can crash on some fillets, so each part is finished in a child process. A part that crashes falls back to the chamfer only, and `out/finish_report.md` says which.

## What the kernel allowed (first build, `out/finish_report.md`)
- **Every part has the first-layer chamfer.**
- **Most smaller parts have their convex edges filleted:** sleds, hubs, couplers, covers, deck, mast, wrist bracket, forearm, pod lid, feet.
- **Chamfer only:** housing, upper arm, gripper base, both gear guards, both medallions.
  - Their fillets either crash OCCT or leave faces the 3MF mesher rejects.
  - The build checks every part with the real 3MF mesher and falls back automatically.
  - This is accepted as a limit for v0. If it matters for the kit, fillet these by hand in Onshape (ADR-005).
- **Root cause of the first mesh failure:** a tangent knife-edge where the base's and the pod's rounded corners met. The pod now overlaps 3 mm into the base wall with square front corners, so the housing fuses through solid wall.

## Consequences
- Fewer parts, fewer fasteners and a shorter assembly: the bay can't be misaligned because it isn't a separate part.
- A single longer print (about 12 to 14 h). A brim or corner mouse ears guard against lifting.
- The board cradle's latch tabs sit on the board's long sides: check them against the real board's connectors on arrival.
