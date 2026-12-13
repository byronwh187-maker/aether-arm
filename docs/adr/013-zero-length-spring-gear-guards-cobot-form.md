# ADR-013: Zero-length shoulder spring, gear-guard drums, brass caps, longer reach

- Status: accepted (2026-12-13); amends ADR-003 (60% to 70%) and supersedes the link lengths in ADR-012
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
2. **Balance fraction 70%** (ADR-003 said 60%), with the stock Century Spring 80622. The cord guide height (22.9 mm) is tuned to its 0.89 N/mm rate. An unpowered arm still sinks, because the spring cancels only 70% of its weight; check.py fails above 95%. (Earlier the same day the target was 75% with an ideal 1.15 N/mm spring, but no stock spring that short and stiff has the needed stretch.)
3. **Gear-guard drums.** A brass skirt and lid ring enclose each geared joint's 80T gear and pinion. Three posts from the module plate carry it; the posts end below the gear. The servo body stays visible.
4. **Brass medallions** with our own gear motif cap the hollow joint bores. The shoulder cap has a cable notch.
5. **Upper arm closed into a semi-monocoque shell** with a bolt-on brass cover. Cables leave the elbow through a window in the tower and run inside the shell to the shoulder bore.
6. **Two-tone print plan.** Black PETG-CF structure on the X2D; brass and bronze PLA trim (guards, caps, covers, deck) on the P2S with its AMS.
7. **Longer links: 140 / 125 mm**, giving 414 mm reach to the gripper tip (was 394). With the spring, the shoulder needs 15.9 kg·cm against the 16.2 limit; the elbow needs 13.2. 145 / 125 also passes but sits right at the limit, with no room for the spring's rate tolerance.
8. **Mass budget raised to 560 g** beyond the shoulder (was 530). The guard, shell, cover and caps are about 25 g, and they buy safety and cable protection.

## Spring to buy

**Century Spring 80622**, sold by MW Components as 80622CS (music wire, full loops): 0.89 N/mm, 10.67 mm OD, 44.45 mm long, 4.4 N initial tension, 48.26 mm suggested max deflection, 48.9 N suggested max load. It is listed as in stock.

The check confirms:
- **Travel:** 12 to 41 mm, which is 86% of the suggested max deflection.
- **Peak force:** 41 N.
- **Fit:** it fits the 12 mm mast bore, hooked on the 3 mm pin.

**Why not an exact 1.15 N/mm spring:**
- Swinging the arm from upright to level, the spring must store about 0.9 J whatever the anchor geometry (the integral of k·d with k·a·b fixed).
- Short 10 mm springs at that rate run out of stretch. Longer ones with the right rate, such as Century 5814 at 1.05 N/mm and 73 mm, need about 106 mm of mast below the guide, and the turntable doesn't have it.

## Consequences

- The spring now carries real load. Without it, the shoulder needs 24.2 kg·cm at full stretch with 300 g, above the 18.0 rating (the geared stall is about 54). So a missing or broken spring caps the payload.
- A stretched spring stores energy. Adults rig and tension it, and the guide covers its safety rules.
- The upper arm, guards, caps and mast add 6 printed parts and about 12 screws.
