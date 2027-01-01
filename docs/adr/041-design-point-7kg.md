# ADR-041: Mk II is designed for 7 kg at 950 mm

Status: 7 kg agreed by Byron, December 31, 2026. The 950 mm reach is Claude's choice, open to change.

## Why
- Shoulder load is about 150 N·m holding and 181 moving. The size 32 gear allows 281 average and 433 repeated peak.
- Catalog 115 mm motors give 3.0 to 6.0 N·m; about 2.4 is needed.
- A stock 5 N·m spring brake fits behind the motor. 2.3 N·m is needed.
- The arm needs two joint sizes, 32 and 17, not three.

## Correction
ADR-040's review treated 178 N·m as a hard limit. It is the torque for rated life at 2,000 rpm, not a strength limit.

## Against
Standard Bots sells 7 kg at 950 mm for $29,900. We compete head-on, so price, joint sales and openness must carry the case.

## Consequences
- The joint is redesigned as Rev C. Loads come from a rough weight model, plus or minus 15%.
- 10 kg at 850 mm may fit the same gear later. It is not claimed until motor, flange and wrist are checked.
