# Launch 2026-12-05

## Results

- **TMS-8A looped off the rail** and flew into the ground under thrust at 3.0 s: about five loops, 8-11 m at the top,
  16 m from the pad. Its nose logger recorded all of it at 800 Hz ([TMS-8A](TMS-8A/README.md)).
- **TMS-8B looped off the same rod the same way:** horizontal at 0.55 s (8A: 0.51 s), three and a half turns, 7.4 m
  at the top, nose first into the ground at 2.86 s, ~12 m out. Its Luckfox recorded all of it, every sensor, at
  ~85 Hz ([TMS-8B](TMS-8B/README.md)).
- **TMS-8C did not fly:** 8B had looped as 8A had, so the operator held it back, and TMS-9's brainstorm began on
  the field.
- **The wind** (the operator): calm, under 5 m/s, gusts to 10 m/s in short bursts; the stacks turned on the rod in
  them. 8A flew an F15-2, 8B an F15-4.
- **The models' verdict held:** every stack as built looped off the rod, in the wing's plane. In the gusts the 6-DoF
  turns 8A over as it flew (horizontal at 0.48-0.54 s in 4.5-10 m/s across the wing). V1's model is 2-3 times too
  mild for 8B: it turns over at 0.67 s at the earliest, even at 10 m/s, and fits only near -4 cal against the -1.35
  computed.
- **Next: TMS-9** ([doc/plan.md](../../doc/plan.md)), with a triangle body and flipping wings. 8A, 8B and 8C become
  9A, 9B and 9C.

## The plan

**TMS-8** is the model; **TMS-8A, 8B, 8C** (and maybe 8D) are its instances: the letter comes with the instance (the
naming, 2026-11-15). Every instance flies an F15. Two frames fly:
- **V2** (`models/TMS-8`, 63c89b8, 2026-11-26): a more classical layout with thinner wings. TMS-8A and 8C fly it.
- **V1** (`models/TMS-8/v1`, eeb79d7): the fixed cranked delta, ~180 g with its lid and fins. TMS-8B keeps it.

The analyses and the simulator's flights: V2's [models/TMS-8](../../models/TMS-8/README.md) and
[doc/sims/TMS-8-stl_v2](../../doc/sims/TMS-8-stl_v2/README.md); V1's [models/TMS-8/v1](../../models/TMS-8/v1/README.md)
and [doc/sims/TMS-8-stl_v1](../../doc/sims/TMS-8-stl_v1/README.md).

## Manifest (planned)

| airframe | glider | booster, no motor | with the F15 | board | firmware | carries | control |
|---|---|---|---|---|---|---|---|
| TMS-8A | 180.8 g (V2) | 135 g | 414.6 g | — | — | Luckfox, camera, logger, battery; the three fins fixed at neutral (2026-11-27) | none |
| TMS-8B | 282 g (V1); ~275 g without its tip fins | 123 g | 503.8 g; ~496 g | TMS-7C's (v0.1), id `TMS-8B` since 2026-11-26 ([its config](TMS-8B/README.md)) | plan B, MicroPython | Luckfox camera + telemetry; the tip fins removed for less boost drag (2026-11-27), the yaw fin kept | none |
| TMS-8C | 249 g (V2); after the final assembly (2026-11-29) 240 g without its lid, ~250 g with it | 136.5 g | 484.3 g; ~485 g | TMS-7F's (v1.1), id `TMS-8C` since 2026-11-26 | Rust avionics | 3 x MG90S, the battery; no flight recorder | active ([its config draft](TMS-8/README.md)) |
| TMS-8D | if there is time | | | close to 8C | Rust avionics | | active |

Airframe masses are without the motor; the F15-4 is 98.8 g. The V2 gliders' weights include their lids
(the operator, 2026-11-26). [`TMS-8B/tms8b.config`](TMS-8B/README.md) is TMS-8B's:
TMS-7C's electronics with the SEN0697, telemetry only, installed 2026-11-26. [`TMS-8/tms8.config`](TMS-8/README.md)
is TMS-8C's draft: 7F's electronics, the SEN0697 as on 7F, the NEO-M8N, three MG90S.

## The risk the models show (V2 2026-11-26, V1 2026-11-15)

**Per instance:**
- **TMS-8A** (V2, no servos, no board, its fins fixed at neutral, the operator 2026-11-27): its boost loops as built
  (-2.89 cal) and stands for 8C's passive one, the same envelope with 0.70 cal less margin; at neutral it trims no
  positive lift at any stable balance (-0.08 at 172 mm), so after the separation it dives. Fixed for the glide
  (-7.9° at 172 mm) the fins' own lift would loop its boost at any margin up to +5 cal in the SITL: no fixed-fin 8A
  both boosts and glides in this model. The operator plans to rebalance it with its electronics in the front half
  ([the balance](../../models/TMS-8/README.md#balance-recommendations-for-8a-and-8c)).
- **TMS-8B** (V1, passive, its tip fins removed 2026-11-27): V1's verdict below. The boost loops (-1.5 cal; -1.36 on
  the measured booster fins, -1.35 without the tip fins, and V1 loops up to -0.5); the boost CdA drops ~5 % without
  them. The glide dives, with them at 150-180 mm and without them at ~162 mm
  ([models/TMS-8](../../models/TMS-8/README.md#tms-8b-without-its-tip-fins)).
- **TMS-8C** (V2, three MG90S, BOOSTING passive): the boost loops as built (-2.19 cal, 16 of 16 SITL flights; it flies
  from 0 cal). The glide trims (-7.5°, L/D 5.4 at 13.3 m/s) and lands no worse than V1 in the SITL, at 172 mm; at the
  frame's estimate it balances at 190.8 mm, its neutral point.
- **If the boosts go straight** ([doc/sims/TMS-8-glide_compare](../../doc/sims/TMS-8-glide_compare/README.md), the
  SITL's flat F15, calm to 4.5 m/s):
  - 8C glides ~64 s, ~11 s of it lost to the simulator's sensor noise. It lands in the zone at 4.5 m/s, 3 times in 5
    at 3 m/s, and 50-67 m out in calm air and at 1.5 m/s.
  - 8A and 8B with no control, if they trimmed upright, would glide 93-125 s in a straight line and land 0.8-1.9 km
    from the pad wherever their heading points: plan their recovery.
  - As built the models trim both nose-down, so after the separation they push over instead.

**V2's analysis** (8A and 8C; [models/TMS-8](../../models/TMS-8/README.md),
[doc/sims/TMS-8-stl_v2](../../doc/sims/TMS-8-stl_v2/README.md)) **fixes the trim and not the boost**:
- its elevons trim a gliding lift coefficient of 0.3 at -7.9° at 172 mm, where V1 dives; 8C's L/D is 5.4 trimmed,
  and in the SITL it lands no worse than V1;
- its stacks are 0.83-0.88 cal worse than V1's on the same, measured booster fins (V1: -2.01 for its 8A, -1.36 for
  8B; V1's -2.2 / -1.5 below are on the STL's 85 mm fins): -2.19 cal (8C) and -2.89 cal (8A) in the wing's plane,
  -3.02 / -3.72 with the wing's downwash on the booster fins (the + orientation). Every V2 stack as built loops: 8C at
  every wind on both sides (16 of 16 SITL flights), and 8A at its neutral fins from -2.89 to -1.0 cal (it flies from
  about 0, 8C's envelope). Fixed where its glide trims (-7.9°, not as built), 8A's fins would loop it at every margin
  up to +5 cal;
- no booster fin up to 300 mm at print density and no nose ballast up to 250 g brings a V2 stack to zero with the
  downwash, the edge where 8C stops looping in the SITL (V1's +0.5 to +1.0 below is for a clean climb); BOOSTING
  stays passive;
- at V1's print density, with the payload as far forward as it fits (s 55), 8A balances at 186.3 mm and 8C at
  190.8 mm, its neutral point, not 172: weigh the frames first (172 mm needs Body + Lid at about 104 g for 8A and
  90 g for 8C, against the estimate's 120.4);
- the plan below reads on V2 as it did: with its fins at neutral, 8A's boost stands for 8C's passive one (the same
  wing and booster, 0.70 cal less margin), so an 8A that climbs straight says 8C would (8B's is V1's stack, 0.83 cal
  more stable on the same fins). V2's lean law flies worse than passive wherever passive flies, and worse than on
  V1: the switch to `true` would fly against the model;
- 8C's draft config does not fly V2's glide yet: its gains are empty, the firmware has no glide-only elevon trim, and
  its gliding pitch is plan B's -6° ([models/TMS-8](../../models/TMS-8/README.md#the-control-tms-7-against-v2));
- open ([models/TMS-8](../../models/TMS-8/README.md#open-questions-for-the-operator)): the frames' weight; the
  balance; 8C's glide control; the separation's timing (at 2026-10-03's F15-4 delay the charge fires ~2 s after V2's
  apogee); 8C's config plans the glide at `glide_ratio` 8.0 where the model gives 5.4.

**V1's** (2026-11-15; its 8A was V1's 240 g; 8B keeps V1):

- **The stack is unstable in the boost.** The glider rides on top with its delta wing open: in the wing's plane that
  wing is a canard with 4.8x the booster fins' normal force, ahead of the stack's CG. The margin there is **-2.2 cal
  (8A) and -1.5 cal (8B)**.
- **It tumbles in the 6-DoF.** Passive, both stacks pass horizontal ~1 s after ignition, ~10 m up with the motor
  burning, at every wind from calm to 6 m/s (20 of 20 SITL flights). A stack needs **+0.5 to +1.0 cal** to climb. No
  practical change to fins, ballast or payload gets there within this configuration.
- **TMS-8C's boost law (the lean law) makes it worse.** Its tip fins and yaw fin sit ahead of the stack's CG, so in
  the boost they act reversed.
- **The glide:** the cambered wing pitches nose-down further than the tip fins can trim at the planned 150-180 mm
  balance: as balanced, it dives. The hump under the wing (flat top), with the balance at 180-190 mm, trims it
  ([models/TMS-8/v1](../../models/TMS-8/v1/README.md)).

**8C's config keeps BOOSTING passive** with `"boost_active": false` (2026-11-15), on V2 as on V1. The operator's plan
(2026-11-27): keep it passive, watch TMS-8A's boost first, and if something goes wrong, decide the switch in the field.
With its fins at neutral (2026-11-27) 8A's boost stands for 8C's passive one, with 0.70 cal less margin; in the SITL
the switch to `true` flies worse than passive; a swing test of 8C's stack is the check before it flies.

**On the day:** run the hub with `tools/control_center.sh` from the field station's own copy of the repository: it
keeps the hub's whole console, every board's prestart and start, in `~/coludo_cc_logs/cc_<YYYYMMDD_HHMMSS>.log`
(`latest.log` points at it) for the analysis after the flights.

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
