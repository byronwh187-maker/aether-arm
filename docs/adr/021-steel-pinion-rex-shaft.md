# ADR-021: Steel pinion on a REX servo shaft, webbed 80T clamp

Status: accepted, 2026-12-21. Amends ADR-009 (gear stage) and ADR-012/013 (mass budget).

## Context
Bench fit on Dec 21 found two problems with the ADR-009 gear stage:
- The brass 40T spline pinion (ServoCity 2305-0025-0040, 33.6 mm OD) hits the STS3215 case. The case only clears about 0.43 in (10.9 mm) around the spline, and a spacer under the pinion leaves too little spline engagement.
- The aluminum 80T (2302-0032-0080) is 5.97 mm thick only at the toothed rim (about 4 mm deep radially). The web round the bore is 3.18 mm, flush with one face. The hub clamped as if the gear were solid.

## Decision
- **Drive:** goBILDA 8mm REX servo shaft (1922-0025-0036) on each geared servo, plus a goBILDA 2303-4008-0040 steel 40T MOD 0.8 pinion (REX bore, two M5 set screws). Same module, tooth count and 48 mm centres, so the ratio and torque maths are unchanged.
  - The shaft's 10 mm splined head fits the case relief with full engagement.
  - The pinion mounts **teeth down, hub up**: the shaft head nests in the pinion's 11 x 3 mm recess, and the teeth sit `module.pinion_gap` = 1.0 mm above the case.
  - A printed 1 mm C-shim (`pinion_shim`) sets that gap before the set screws are tightened.
  - Each shaft is cut flush with the pinion hub top (adult, hacksaw and file). The 35 mm M3 screw is replaced by one about 2 mm longer than the cut shaft (M3 x 16 for the nominal 15 mm).
- **Wheel:** the flush (web) face sits on the hub flange. The hub boss is the web thickness minus 0.3 mm. The coupler drops into the rim pocket and clamps the web.
- **Stack:** `module.coupler_thickness` 6.0 -> 12.5. The link faces clear the pinion hub (14 mm above the gear face) and the shaft's screw head. A deep counterbore keeps the M3 x 10 clamp screws, and a lightening groove (ADR-011) takes about 4 g out of each coupler.
- **Guard:** a slotted chimney through the lid surrounds each pinion hub, so the M5 set screw is shrouded. The slot allows for the sled's mesh adjustment.
- **Spring:** the mast moves 7 mm outward (`spring.mast_y` -57.5 -> -64.5) to clear the taller stack. `anchor_above_axis` 22.9 -> 23.2 restores 70% balance with the heavier elbow.
- **Mass budget** 560 -> 575 g. The extra mass is the bought steel pinion and shaft at the elbow (+16 g); printed parts did not grow. The torque check stays the real gate: shoulder 16.0 of 16.2 kg*cm, elbow 13.2, and reach unchanged at 414 mm.

## Alternatives weighed
- A spacer under the brass pinion: too little spline engagement (bench).
- goBILDA 4001 spline-to-REX coupler: 13.8 mm across at the spline end, so it hits the case like the pinion.
- 8mm round servo shaft: fits the relief, but no 40T MOD 0.8 pinion with a round 8 mm bore.
- Printed pinion: at about 110 MPa root stress at stall, roughly twice what PETG-CF can take.
- Pinion hub down: the hub can't pass the shaft head, so the whole stack would rise about 11 mm.

## Consequences
- The brass pinions become spares.
- Each shaft needs one adult shop step (cut, deburr, shorter screw).
- A 608 support bearing above the pinion is not fitted in v0. It would over-constrain the sliding sled, and the servo bearing sees about the same overhang as the original design. Revisit if the servo output shows wear.
