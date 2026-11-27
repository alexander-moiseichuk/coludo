# Launch 2026-12-05 (draft)

**TMS-8** is the model; **TMS-8A, 8B, 8C** (and maybe 8D) are its instances: the letter comes with the instance (the
naming, 2026-11-15). Every instance flies an F15. Two frames fly:
- **V2** (`models/TMS-8`, 63c89b8, 2026-11-26): a more classical layout with thinner wings. TMS-8A and 8C fly it.
- **V1** (`models/TMS-8/v1`, eeb79d7): the fixed cranked delta, ~180 g with its lid and fins. TMS-8B keeps it.

V1's analysis and the simulator's flights: [models/TMS-8](../../models/TMS-8/README.md),
[doc/sims/TMS-8-stl_v1](../../doc/sims/TMS-8-stl_v1/README.md).

## Manifest (planned)

| airframe | glider | booster, no motor | with the F15 | board | firmware | carries | control |
|---|---|---|---|---|---|---|---|
| TMS-8A | 180.8 g (V2) | 135 g | 414.6 g | — | — | Luckfox, camera, logger, battery | none |
| TMS-8B | 282 g (V1) | 123 g | 503.8 g | TMS-7C's (v0.1), id `TMS-8B` since 2026-11-26 ([its config](TMS-8B/README.md)) | plan B, MicroPython | Luckfox camera + telemetry | none |
| TMS-8C | 249 g (V2) | 136.5 g | 484.3 g | TMS-7F's (v1.1), id `TMS-8C` since 2026-11-26 | Rust avionics | 3 x MG90S, the battery; no flight recorder | active ([its config draft](TMS-8/README.md)) |
| TMS-8D | if there is time | | | close to 8C | Rust avionics | | active |

Airframe masses are without the motor; the F15-4 is 98.8 g. The V2 gliders' weights include their lids
(the operator, 2026-11-26). [`TMS-8B/tms8b.config`](TMS-8B/README.md) is TMS-8B's:
TMS-7C's electronics with the SEN0697, telemetry only, installed 2026-11-26. [`TMS-8/tms8.config`](TMS-8/README.md)
is TMS-8C's draft: 7F's electronics, the SEN0697 as on 7F, the NEO-M8N, three MG90S.

## The risk the model shows (2026-11-15)

This is V1's analysis, and its 8A is V1's 240 g. Since 2026-11-26 8A and 8C fly V2, whose analysis is in progress;
8B keeps V1.

- **The stack is unstable in the boost.** The glider rides on top with its delta wing open: in the wing's plane that
  wing is a canard with 4.8x the booster fins' normal force, ahead of the stack's CG. The margin there is **-2.2 cal
  (8A) and -1.5 cal (8B)**.
- **It tumbles in the 6-DoF.** Passive, both stacks pass horizontal ~1 s after ignition, ~10 m up with the motor
  burning, at every wind from calm to 6 m/s (20 of 20 SITL flights). A stack needs **+0.5 to +1.0 cal** to climb. No
  practical change to fins, ballast or payload gets there within this configuration.
- **TMS-8C's boost law (the lean law) makes it worse.** Its tip fins and yaw fin sit ahead of the stack's CG, so in
  the boost they act reversed.
  - **Its config keeps BOOSTING passive** with `"boost_active": false` (2026-11-15).
  - **The operator's plan:** watch 8A's and 8B's passive boosts first. If they go well, 8C stays passive; if not,
    the switch goes to `true` before 8C flies.
- **The glide:** the cambered wing pitches nose-down further than the tip fins can trim at the planned 150-180 mm
  balance: as balanced, it dives. The hump under the wing (flat top), with the balance at 180-190 mm, trims it
  ([models/TMS-8](../../models/TMS-8/README.md)).

**The operator's plan (2026-11-15):** assemble only the three electronically ready airframes, gather flight data, then
improve. The safe data first:
1. a swing test of each stack, which checks the margin's sign;
2. glide tests of the gliders by hand or the catapult, for the trim, the balance and the L/D;
3. the boosters alone with `booster.stl`'s nose cone and a logger, the configuration TMS-7 flew cleanly on 10-03.

## Boards after the day

The fleet's WaveShare P4-WIFI6 boards of silicon v1.3 are the taster, 7C, 7F and three spares. Pessimistically three
v1.3 boards remain afterwards (the taster's and two others), enough for a January launch. From February the newer
boards take over: the WaveShare P4 of silicon v3.2 (five on the shelf), which needs the v3 build of the firmware
(doc/plan.md), on the Coludo 2.0 board.
