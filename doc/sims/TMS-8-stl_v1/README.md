# TMS-8 V1: the printed frame flown in the simulator, the boost in 6-DoF and the glide over the SITL and the taster

**What it asks.** TMS-8's STL arrived on 2026-11-15 (`models/TMS-8`, `eeb79d7`) with the instances' weights. The
earlier study ([TMS-8-preflight](../TMS-8-preflight/README.md)) flew planning figures: L/D 8, a 12 m/s trim, a
boost CdA of 0.0020, and 7D's stack for the boost. Here the shape itself sets the numbers
([models/TMS-8/v1](../../../models/TMS-8/v1/README.md), `tools/model_analysis.py`). How does the real TMS-8 fly?
1. Does the stack survive its boost? The glider rides it on top with its delta wing open.
2. If it does, how does the glide land against the planning airframe?

**The airframe in the simulator:**
- **The glide** is `tools/hitl_host.HOST_AIRFRAMES['tms8v1']` (host-side: plan B's `sim_model` stays at its tag):
  L/D 6.9 at a lift coefficient of 0.30, 13.6 m/s at 282 g, a 1-g stall of 8.3 m/s, and the speeds scaling with the
  square root of the mass (12.6 m/s at 240 g, 14.0 m/s at 300 g).
- **The boost in 6-DoF** is `tools/stack_dynamics.STACKS['tms8a' | 'tms8b']`, computed from the meshes and the
  weighings:
  - margins in the wing's plane of -2.19 cal (8A) and -1.54 cal (8B);
  - the camber's zero-angle moment;
  - the tip fins and the yaw fin ahead of the stack's CG, so reversed in the boost;
  - the measured F15 on a 1.5 m rail.
- `hitl_host.py --booster-g` gives the vertical boost TMS-8's boosters: 234 g with the motor for 8A, 222 g for 8B.

## The boost: every TMS-8 stack as built tumbles off the rail

`tools/boost_sweep.py` over the SITL: the Rust flight code in the loop, with 8C's config (`launches/20261205/TMS-8`)
flown passive (`boosting` out of the stages) and with its lean law. The crosswind blows against the stack's dorsal
side, and every margin from the as-built value to +2 cal was flown at 0, 3, 4.5 and 6 m/s, two seeds each. Each cell
gives the burn's path minimum and the apogee, or the loops:

**TMS-8B's stack, the wing as printed (cambered), passive** (`boost_camber/`):

| margin in the wing's plane | 0 m/s | 3 m/s | 4.5 m/s | 6 m/s |
|---|---|---|---|---|
| **-1.54 cal (as built)** | **loop 2/2** | **loop 2/2** | **loop 2/2** | **loop 2/2** |
| -1.0 | loop 2/2 | loop 2/2 | loop 2/2 | loop 2/2 |
| -0.5 | loop 2/2 | loop 2/2 | loop 2/2 | loop 2/2 |
| 0.0 | 40°, 91 m | 43°, 99 m | 44°, 101 m | 44°, 104 m |
| +0.5 | 59°, 124 m | 68°, 142 m | 72°, 148 m | 75°, 153 m |
| **+1.0** | **67°, 140 m** | **80°, 156 m** | **84°, 161 m** | **82°, 162 m** |
| +1.5 | 72°, 147 m | 86°, 161 m | 82°, 162 m | 78°, 161 m |
| +2.0 | 75°, 152 m | 84°, 162 m | 79°, 161 m | 74°, 157 m |

- **TMS-8A as built (-2.19 cal): loop 12 of 12** at every wind (`boost_8a/`).
- **In calm air the stack does not stay up.** The camber's moment turns the nose over as soon as the rail lets go:
  - 8A's nose passes horizontal 0.88 s after ignition, 8B's at 1.06 s, both ~10 m up with the motor burning;
  - neither climbs past 18 m (`tools/stack_dynamics.py` alone: `src/control/test/test_stack_dynamics.py` holds it).
- **Wind against the dorsal side helps here.** Its weathercock opposes the camber's push, so 3-6 m/s flies straighter
  than calm air. A stack facing the other way would add the two: the table is the kinder orientation.
- **+0.5 cal is the edge, +1.0 cal comfortable:** a 67-84° path and 140-162 m, against the planning study's 231 m.
  The planning study's apogee came from a flat 49.7 N·s F15 and a lighter drag. Here the F15 is the 41.6 N·s measured
  on 10-03, and the CdA 0.0031.

**8C's lean law flies it worse.** On the stack TMS-8C will be (8B's numbers, the lean law as its config sets it,
`boost_camber/` lean), it loops up to -0.5 cal like passive, and also 1 of 2 at 0 cal in 4.5 m/s, where passive does
not. Where passive flies, the lean law flies lower:

| margin | passive: path, 0 / 3 / 4.5 / 6 m/s | lean |
|---|---|---|
| 0.0 | 40 / 43 / 44 / 44° | 7 / 13 / loop / 16° |
| +0.5 | 59 / 68 / 72 / 75° | 35 / 77 / 69 / 67° |
| +1.0 | 67 / 80 / 84 / 82° | 53 / 79 / 67 / 58° |
| +2.0 | 75 / 84 / 79 / 74° | 67 / 65 / 60 / 48° |

The cause is that the elevons and the yaw fin sit ahead of the stack's CG, so in the boost they push the stack the
opposite way to the glide. With 7D's stack, its fins aft, the law gained ~0.5 cal
([TMS-7-boost_control](../TMS-7-boost_control/README.md)); here it loses. **Fly TMS-8C's BOOSTING passive**, or
reverse the boost's pitch and yaw signs first.

**A symmetric wing** (no camber: `--stack-pitch-forcing 0`, `boost_symmetric/`): in calm air the as-built margin
then climbs straight, but only because nothing disturbs a symmetric stack in the model. From 3 m/s, -1.0 cal and
below loop, -0.5 cal bends to 23-55°, and from 0 cal it flies 59-84°. The camber decides the calm day; the margin
decides every other day.

## The glide: if the boost went up

`tools/sitl_matrix.py` over the SITL with TMS-8C's config, on the vertical boost (it cannot loop: this is the glide
alone, as if the stack were fixed). The pre-flight report's ten scenarios, five seeded runs each, at the instances'
masses with their boosters: the planning `tms8` against the printed `tms8v1`.

| airframe | glider | median miss | in the zone | median time aloft | median apogee |
|---|---|---|---|---|---|
| planning `tms8` | 240 g | 72.2 m | 11 / 50 | 123 s | 238 m |
| **printed `tms8v1`** | **240 g (8A)** | **70.8 m** | **12 / 50** | **97 s** | **206 m** |
| planning `tms8` | 282 g | 26.9 m | 30 / 50 | 114 s | 219 m |
| **printed `tms8v1`** | **282 g (8B)** | **41.4 m** | **38 / 50** | **86 s** | **192 m** |
| **printed `tms8v1`** | **300 g (8C, a guess)** | **43.1 m** | **25 / 50** | **80 s** | **184 m** |

| scenario | `tms8` 240 g | `tms8v1` 240 g | `tms8` 282 g | `tms8v1` 282 g | `tms8v1` 300 g |
|---|---|---|---|---|---|
| noise05 | 51 m, 3/5 | 70 m, 0/5 | 9 m, 5/5 | 16 m, 5/5 | 23 m, 2/5 |
| noise10 | 79 m, 0/5 | 72 m, 0/5 | 16 m, 5/5 | 31 m, 5/5 | 10 m, 5/5 |
| noise25 | 51 m, 1/5 | 74 m, 0/5 | 34 m, 0/5 | 4 m, 5/5 | 40 m, 0/5 |
| wind00 | 79 m, 0/5 | 72 m, 0/5 | 16 m, 5/5 | 31 m, 5/5 | 10 m, 5/5 |
| wind03 | 40 m, 0/5 | 36 m, 5/5 | 27 m, 5/5 | 52 m, 3/5 | 48 m, 5/5 |
| wind06 | 14 m, 5/5 | 35 m, 3/5 | 14 m, 5/5 | 46 m, 5/5 | 77 m, 2/5 |
| wind09 | 38 m, 2/5 | 47 m, 4/5 | 47 m, 0/5 | 66 m, 5/5 | 79 m, 1/5 |
| wind12 | 138 m, 0/5 | 124 m, 0/5 | 138 m, 0/5 | 65 m, 0/5 | 50 m, 0/5 |
| corner_spike | 80 m, 0/5 | 69 m, 0/5 | 24 m, 5/5 | 33 m, 5/5 | 10 m, 5/5 |
| corner_stress | 218 m, 0/5 | 219 m, 0/5 | 223 m, 0/5 | 158 m, 0/5 | 140 m, 0/5 |

- **The printed frame stays up 21-25 % shorter** (97 against 123 s, 86 against 114 s). It glides at L/D 6.9 instead
  of 8, from an apogee 12-13 % lower (the boost CdA 0.0031 against 0.0020).
- **The landing does not get worse with it.** The medians move within the matrix's ~30 m trust bar (the endgame's
  orbit phase: [TMS-7-preflight](../TMS-7-preflight/)). The faster printed airframe (13.6 against 12 m/s at 282 g)
  even holds 12 m/s wind better: 65 m against 138 m.
- **The heavier instances land better**, as in the planning study: 282-300 g in the zone 25-38 times of 50, 240 g only
  12. The trim speed rises with the mass, and the endgame's orbit fits the strip better.
- **The trim assumption.** The simulator flies a glider trimmed at its best L/D, which the printed TMS-8 cannot hold:
  [the model's README](../../../models/TMS-8/v1/README.md) has its camber against its tip fins. For TMS-8C the
  controller would hold the pitch with the elevons far up, and that authority is missing from this table.

**8B as it flies since 2026-11-27, without its tip fins and with no control:**
[TMS-8-glide_compare](../TMS-8-glide_compare/README.md) flies `tms8v1_wing`, the wing alone (L/D 6.8 at 14.9 m/s,
275 g), with every fin at neutral, as if it trimmed upright. It stays up 102 s from the ignition and flies 1.4 km in
a straight line, landing 0.96-1.8 km from the pad wherever its heading points. As built it trims a lift coefficient
of -0.16 and dives ([models/TMS-8](../../../models/TMS-8/README.md#tms-8b-without-its-tip-fins)).

## On the taster (HITL)

The taster (Rust firmware, realtime HITL, real servos) flew the ten scenarios once at 300 g, TMS-8C's guess, as
`tms8v1` (`hitl_matrix_host.sh` with `HOST_FLAGS='--airframe tms8v1 --booster-g 222'`). Its own config made HITL; the
glide only, on the vertical boost. 10 of 10 flights reached DONE; per flight: `board/hitl_300g.csv`.

| scenario | board: miss, in zone | SITL at 300 g: median (5 seeds' range), in zone |
|---|---|---|
| noise05 | 19.2 m, yes | 22.8 m (15.0-27.7), 2/5 |
| noise10 | 15.6 m, yes | 10.3 m (3.6-18.4), 5/5 |
| noise25 | 36.7 m, no | 40.0 m (30.0-49.1), 0/5 |
| wind00 | 6.8 m, yes | 10.3 m (3.6-18.4), 5/5 |
| wind03 | 41.9 m, yes | 48.1 m (42.2-52.6), 5/5 |
| wind06 | 79.5 m, yes | 76.9 m (73.7-77.5), 2/5 |
| wind09 | 80.6 m, no | 78.7 m (73.9-80.3), 1/5 |
| wind12 | 51.7 m, no | 50.5 m (50.3-59.2), 0/5 |
| corner_spike | 8.8 m, yes | 9.6 m (6.7-12.1), 5/5 |
| corner_stress | 140.7 m, no | 140.2 m (137.8-141.7), 0/5 |

- **The board flies what the SITL predicts.** Every landing falls inside the five seeds' range or within 2 m of it.
  The board: median 39.3 m, 6 of 10 in the zone, 80 s aloft, apogee 184 m. The SITL at the same mass: 43.1 m, 25 of
  50, 80 s, 184 m.
- **The loop has room:** no overrun in ten flights, the latest tick 13 µs, the longest work 0.56 ms of the 10 ms.
- **The fins reach their whole ±45°** in every flight, on plan B's HITL test gains. The glide's trim problem
  ([the model's README](../../../models/TMS-8/v1/README.md)) is not in this table: the simulator's glider flies trimmed.

## Re-run

```
tools/model_analysis.py                                   # the numbers behind the profiles
SITL=src/avionics/target/panda/release/sitl ~/.local/share/pipx/venvs/plotly/bin/python tools/boost_sweep.py \
    --laws passive=<config, BOOSTING passive> lean=<TMS-8C's config> -o <dir> --stack tms8b --glider-g 282 \
    --margins -1.54 -1.0 -0.5 0 0.5 1.0 1.5 2.0 --winds 0 3 4.5 6 --runs 2 \
    --host-flags '--airframe tms8v1 --booster-g 222'      # add --stack-pitch-forcing 0: the symmetric wing
SITL=... tools/sitl_matrix.py --config launches/20261205/TMS-8/tms8.config -o <dir> --airframes tms8 tms8v1 \
    --masses 282 --runs 5 --booster-g 222
```

Data: `boost_camber/`, `boost_symmetric/` (runs.csv, summary.csv, the envelope as svg and html); `boost_8a/` and
`glide/` (runs.csv, summary.csv); `board/`.
