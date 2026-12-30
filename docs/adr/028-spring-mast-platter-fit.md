# ADR-028: Spring mast lands on the platter; the spring can be installed

Status: accepted, 2026-12-23. Revises ADR-013's mast details.

## Context
Byron flagged that the mast's square base and the round platter didn't make sense together. In the model:
- **Overhang:** the mast foot was a 60 x 17 mm rectangle centred at y -64.5 on a 65 mm radius platter, so about half the foot hung off the edge.
- **Screws:** the two M3 screw holes (x +-14, y -64.5) broke through the platter edge.
- **No way in for the spring:** the mast bore was a closed tube with a 4 mm guide at the top and a 1 mm floor.

The mast can't move inboard. The cord must run in the eyelet post's plane, and the mast's inner face is only 1.5 mm from the upper-arm cover.

## Decision
- **Platter:** grows a smooth lobe under the mast (foot plan + 4 mm margin, 18 mm blend fillets). A 360 degree sweep shows no contact with the base, deck, pod lid or e-stop.
- **Foot:** a stadium shape, 56 x 17 mm and 8 mm tall, with 12 mm concave fillets into the column.
- **Mast screws:** 2 M3 x 8 up from under the platter at the foot-end centres (x +-19.5), inside the column root.
- **Spring slot:** on the outboard face, 11.6 mm wide, from 17 mm up to 9 mm below the top. The spring goes in sideways. Its bottom loop drops into the closed ring section and onto an M3 x 25 pin with a nyloc nut. The pin holes moved to 4 / 11 mm, so the nut clears the platter and the head clears the cover.
- **Cover:** a 2 mm brass PLA porthole cover (3 x 7 mm portholes) closes the slot with 4 M2 x 8 into 1.8 mm pilots. It guards the stretched spring's pinch point, and you can see the spring through it.
- **Mast tip:** 26 mm deep (was 18), to give the top cover screws edge distance.
- **Bore:** now runs to 4.5 mm below the mouth (was 6), keeping spring room with the higher pin. Spring check: 86 of 86.7 mm.
- **Rigging rule:** with the arm upright, tie off so the spring is stretched 11.8 mm (56 mm loop to loop), i.e. (b - a) - F0/k. Cord is 0.5 mm braided PE, 50 lb or more.

## Consequences
- **Reprint:** the platter and the spring mast. **New print:** the spring cover (on the deck plate).
- **Checks:** all pass. The upper arm and its eyelet post clear the mast over +-130 degrees.
