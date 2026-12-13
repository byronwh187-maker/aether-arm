# ADR-013: Zero-length shoulder spring, gear-guard drums, brass caps, longer reach

- Status: accepted (2026-12-13); amends ADR-003 (60% to 75%) and supersedes the link lengths in ADR-012
- Owner: mechanical-design and mechanical-analysis; safety-reviewer signs off the spring
- Revisit when: the real spring is measured, or gear-rig torque data arrives

## Context

- ADR-003 promised a shoulder spring, but v0 had no place for one, so the payload at full stretch was capped at about 180 g.
- The 09:15 inspiration review of Sweep Dynamics' Armold (sweepdynamics.com) showed a cobot-style arm: closed link shells, joints in drums with end caps, two-tone colour, hidden cables, and a bill of materials and print settings for every part. We take the ideas, not their forms, colours or logo.
- The geared joints left the gear mesh open, a pinch point for small fingers.

## Decision

1. **Zero-length counterbalance.** A printed mast stands on the turntable. A cord runs from an eyelet post on the upper arm (40 mm from the shoulder axis), through a rounded guide 20 mm above the axis, down to an extension spring inside the mast.
   - The rigging makes the spring's extension equal the cord length minus a fixed offset (its initial tension divided by its rate). The spring then acts like one of zero free length.
   - Its moment, k·a·b·sin θ, matches the gravity moment, also proportional to sin θ, at every shoulder angle.
   - The mast is a cantilever whose profile deepens toward the platter, with a teardrop bore so it prints on its side without supports.
2. **Balance fraction 75%** (ADR-003 said 60%). It frees about 1.6 kg·cm of shoulder torque. An unpowered arm still sinks, because the spring cancels only 75% of its weight; check.py fails above 95%.
3. **Gear-guard drums.** A brass skirt and lid ring enclose each geared joint's 80T gear and pinion. Three posts from the module plate carry it; the posts end below the gear. The servo body stays visible.
4. **Brass medallions** with our own gear motif cap the hollow joint bores. The shoulder cap has a cable notch.
5. **Upper arm closed into a semi-monocoque shell** with a bolt-on brass cover. Cables leave the elbow through a window in the tower and run inside the shell to the shoulder bore.
6. **Two-tone print plan.** Black PETG-CF structure on the X2D; brass and bronze PLA trim (guards, caps, covers, deck) on the P2S with its AMS.
7. **Longer links: 150 / 130 mm**, giving 428 mm reach to the gripper tip (was 394). With the spring, the shoulder needs 16.0 kg·cm against the 16.2 limit; the elbow needs 13.5.
8. **Mass budget raised to 560 g** beyond the shoulder (was 530). The guard, shell, cover and caps are about 25 g, and they buy safety and cable protection.

## Spring to buy (check.py validates the spec in `aether.yaml`)

| Property | Needed |
| --- | --- |
| Rate | 1.15 N/mm (±20%) |
| Initial tension | 8 to 20 N (more is better, down to the 20 mm minimum cord distance) |
| Free length incl. hooks | 44 mm or less |
| Max safe extension | 33 mm or more |
| Outside diameter | 10.5 mm or less |
| Peak force at ±90° | about 51 N |

## Consequences

- The spring now carries real load. Without it, the shoulder needs 25.4 kg·cm at full stretch with 300 g, above the 18.0 rating (the geared stall is about 54). So a missing or broken spring caps the payload.
- A stretched spring stores energy. Adults rig and tension it, and the guide covers its safety rules.
- The upper arm, guards, caps and mast add 6 printed parts and about 12 screws.
