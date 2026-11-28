# TMS-8 V2: the new frame flown in the simulator, the boost in 6-DoF and the glide over the SITL

**What it asks.** V2's STL arrived on 2026-11-26 (`models/TMS-8`, `63c89b8`) with the instances' weights: TMS-8A and
8C fly it, 8B keeps V1 ([TMS-8-stl_v1](../TMS-8-stl_v1/README.md)). Here V2's shape sets the numbers
([models/TMS-8/README.md](../../../models/TMS-8/README.md), `tools/model_analysis_v2.py`). How does V2 fly?
1. Does the stack survive its boost? The glider rides it on top with its wing open, as V1's did.
2. If it does, how does V2's trimmed glide land against V1's?

**The airframe in the simulator:**
- **The glide** is `tools/hitl_host.HOST_AIRFRAMES['tms8v2']` (host-side), TMS-8C's trimmed polar at 172 mm (the
  operator's balance; at the frame's estimate the glider reaches only 190.8 mm, its neutral point:
  [models/TMS-8](../../../models/TMS-8/README.md), the reachable balance): L/D 5.4 at a lift coefficient of 0.28,
  13.3 m/s at 249 g, a 1-g stall of 9.0 m/s trimmed at the wing's stall angle, the boost CdA 0.0033; the speeds scale
  with the square root of the mass. TMS-8A, with no servos and no board, has none.
- **The boost in 6-DoF** is `tools/stack_dynamics.STACKS['tms8c_v2' | 'tms8a_v2' | 'tms8a_v2_neutral']`, computed
  from the meshes and the weighings:
  - margins in the wing's plane of -2.19 cal (8C) and -2.89 cal (8A), no downwash credited, V1's convention (with the
    wing's downwash on the booster fins, in the operator's + orientation: -3.02 / -3.72);
  - the camber's zero-angle moment, toward the ventral side (pitch_forcing -0.0066 for 8C);
  - 8A's three fins fixed, the elevons at -7.9° (the yaw fin straight), the setting its glide trims at: a built-in
    moment of -0.0674 and a normal force, `cn_zero` -6.44 (`tms8a_v2`); `tms8a_v2_neutral` is the same fins at
    neutral, the camber's -0.0084 alone, and since 2026-11-27 8A as built (the operator: its fins at neutral);
  - 8C's elevons and yaw fin ahead of the stack's CG, so reversed in the boost;
  - the measured F15 on a 1.5 m rail.
- `hitl_host.py --booster-g` gives the vertical boost and the glide V2's boosters with the F15: 235 g for 8C, 234 g
  for 8A.

## The boost: every V2 stack as built loops

`tools/boost_sweep.py` over the SITL: the Rust flight code in the loop (lockstep, built at `eede8ed`), with 8C's config
(`launches/20261205/TMS-8`, BOOSTING passive by `"boost_active": false`) and with its lean law (the same config
without the switch). Every margin in the wing's plane from the as-built value up was flown at 0, 3, 4.5 and 6 m/s, two
seeds each, with the crosswind on either side: 672 boost flights (288 for 8C, 208 for 8A, 176 for 8A at neutral).
Each cell gives the median path minimum during the burn and the apogee, or the loops, over the flights that reached
DONE; "n/a k/n" counts the flights that did not (below).

**The two azimuths.** The crosswind blows toward east. At azimuth 90, boost_sweep's default, the stack's dorsal side
faces east, so the wind meets its ventral side; 270 is the reverse. The envelopes' titles now name the side the wind
meets (the earlier title, which V1's README repeats, said "against its dorsal side": the wrong side. V1's flights too
had the wind on the ventral side; its kind-side reading stands). Read them by the margin's sign:
- At a positive margin the stack weathercocks into the wind. At 90 that is toward the ventral side, where V2's camber
  already pushes: **90 is the unkind side for V2.** V1's camber pushed dorsal, so for V1 it was the kind side.
- At a negative margin the stack turns away from the wind, so 90 is the kinder side there.
- The margin is the bare one: with the downwash the as-built stacks sit 0.83 cal lower.

**TMS-8C passive** (its config as flown; `boost_8c/` at 90, `boost_8c_270/` at 270):

| margin in the wing's plane | 90: 0 m/s | 3 m/s | 4.5 m/s | 6 m/s | 270: 0 m/s | 3 m/s | 4.5 m/s | 6 m/s |
|---|---|---|---|---|---|---|---|---|
| **-2.19 cal (as built)** | **loop 2/2** | **loop 2/2** | **loop 2/2** | **loop 2/2** | **loop 2/2** | **loop 2/2** | **loop 2/2** | **loop 2/2** |
| -1.5, -1.0 | loop 2/2 | loop 2/2 | loop 2/2 | loop 2/2 | loop 2/2 | loop 2/2 | loop 2/2 | loop 2/2 |
| -0.5 | 10°, 57 m | 38°, 88 m | 56°, 108 m | 51°, 129 m | 10°, 57 m | loop 2/2 | loop 2/2 | loop 2/2 |
| 0.0 | 56°, 124 m | 55°, 119 m | 56°, 118 m | 58°, 118 m | 56°, 124 m | 56°, 129 m | 55°, 130 m | 53°, 129 m |
| +0.5 | 68°, 146 m | 60°, 131 m | 57°, 124 m | 55°, 118 m | 68°, 146 m | 75°, 157 m | 77°, 161 m | 79°, 163 m |
| +1.0 | 74°, 155 m | 63°, 137 m | 58°, 127 m | 53°, 117 m | 74°, 155 m | 84°, 164 m | 84°, 166 m | 81°, 166 m |
| +1.5 | 77°, 159 m | 64°, 139 m | 58°, 128 m | 52°, 117 m | 77°, 159 m | 86°, 166 m | 83°, 165 m | 79°, 163 m |
| +2.0 | 79°, 161 m | 64°, 141 m | 58°, 129 m | 52°, 116 m | 79°, 161 m | 84°, 166 m | 79°, 164 m | 74°, 159 m |

- **As built, 8C loops at every wind on both sides: 16 of 16.**
- **It flies from 0 cal on either side:** 2.2 cal more than it has bare, 3.0 with the downwash. 0 cal holds 53-58°.
- **At -0.5 cal it flies only with the wind on the ventral side** (10-56°), or barely in calm air (10°).
- **From +0.5 cal the side decides:** the wind on the dorsal side gives 74-86° and 157-166 m; on the ventral side the
  wind bends the path to 52-64° at 3-6 m/s whatever the margin.
- **Calm air is the same on both sides:** 56° at 0, 74° at +1, 79° at +2, 161 m.
- **V1's 8B for comparison** ([TMS-8-stl_v1](../TMS-8-stl_v1/README.md)): loops up to -0.5 cal, 40-44° at 0, 67-84°
  at +1.

**TMS-8A, its fins fixed at -7.9°** (`tms8a_v2` with its normal force, passive; `boost_8a/`, `boost_8a_270/`):
- **It loops at every margin from as built (-2.89 cal) to +5.0, at every wind, on both sides:** 104 of 104 at 270,
  and at 90 98 of the 98 that reached DONE (the six that did not, -1.0 cal at 3-6 m/s, loop in the 6-DoF alone).
- **The elevons set for the glide make the boost hopeless at any margin:** their lift bends the path toward the
  ventral side, in a circle of at most 76 m (the force alone, as at an infinite margin). A positive margin trims the
  stack 0.8-2.1° nose-ventral and tightens it, 36 m at +3 cal to 53 m at +8, so no margin up to +5 cal (the SITL) or
  +8 cal (the 6-DoF alone) flies.
- Before the normal force (the moment alone) it flew from +2.5-3.0 cal: 4-29°, 66-97 m at +3.0 with the wind on the
  dorsal side (the earlier profile's sweep, replaced in the boost_8a folders by the final one: not in this folder).

**TMS-8A, its fins fixed at neutral** (`tms8a_v2_neutral`; `boost_8a_neutral/`, `boost_8a_neutral_270/`): a glider
that cannot glide ([models/TMS-8](../../../models/TMS-8/README.md)), flown for what the camber alone costs. Since
2026-11-27 this is 8A as built (the operator: its fins at neutral), so its envelope stands for 8C's passive boost.
- It loops from as built (-2.89 cal) to -1.0 on both sides.
- -0.5 cal: 4-55° at 90; at 270 it flies only in calm air (4°).
- 0 cal: 48-53° at 90, 43-48° at 270.
- From +0.5 cal at 90: 54-79°, 137-192 m. At 270: 62-68° at +0.5, 69-82° at +1.0, 76-87° at +2.0, 161-198 m.
- The same envelope as 8C's, a little higher: 8A's lighter stack climbs to 188 m against 8C's 161 at +2.0 in calm
  air.

**TMS-8C's lean law** (its config without `boost_active`; `boost_8c/`, `boost_8c_270/`, lean):

| margin | 90: 0 m/s | 3 m/s | 4.5 m/s | 6 m/s | 270: 0 m/s | 3 m/s | 4.5 m/s | 6 m/s |
|---|---|---|---|---|---|---|---|---|
| -2.19 to 0 | loop | loop | loop (-1.0: loop 1/1, n/a 1/2) | loop | loop | loop | loop | loop |
| +0.5 | loop | loop | loop | loop | loop | 20°, 66 m (the other seed loops) | 6°, 49 m (the other loops) | loop |
| +1.0 | 16°, 64 m | loop | loop | loop | 16°, 64 m | 16°, 58 m | 9°, 49 m (the other loops) | loop |
| +1.5 | 32°, 82 m | loop | loop | loop | 32°, 82 m | 22°, 64 m | 14°, 53 m (the other loops) | loop |
| +2.0 | 46°, 98 m | 7°, 50 m | loop | loop | 46°, 98 m | 27°, 73 m | 13°, 50 m (the other loops) | loop |

Where one seed flew and the other looped (270 at 3 and 4.5 m/s), the cell gives the flying seed's own path minimum
and apogee. summary.csv's median there mixes the loop with the flight: 9°, 54 m at +0.5 cal in 3 m/s, and -4° to 5°,
40-45 m at 4.5 m/s, which neither seed flew. The envelope reads LOOP 1/2 there, coloured by that median.

- **The lean law flies far worse than passive wherever passive flies,** and where passive loops, lean loops too. It
  loops at -0.5 and 0 cal, where passive holds 10-58°. At +2 cal it gives 46° in calm air where passive gives 79°,
  and it loops from 4.5 m/s on the ventral side.
- **It is worse than on V1:** there lean held 53-79° at +1.0. V2's elevons have 2.7x V1's power in the glide, and in
  the boost 4.4x the reversed pitch moment of `tms8b`, the stack V1's lean runs flew (`fin_moment` pitch -6.19e-3
  against -1.42e-3, yaw -1.5e-3): they sit ahead of the stack's CG, so in the boost they act reversed.
- **Fly 8C's BOOSTING passive**, as its config does.

**In calm air, the 6-DoF alone** (`tools/stack_dynamics.py` as `src/control/test/test_stack_dynamics.py` flies it:
10 ms steps, the 1.5 m rail, 3 s):

| profile | the nose passes horizontal | highest |
|---|---|---|
| `tms8a_v2` (fins at -7.9°, with `cn_zero`) | 0.70 s | 16.2 m |
| `tms8a_v2_neutral` | 0.81 s | 19.6 m |
| `tms8a_v2_finless` | 0.79 s | 12.5 m |
| `tms8c_v2` | 0.98 s | 20.4 m |
| V1's `tms8a` / `tms8b` | 0.88 / 1.06 s | 16.4 / 18.1 m |

- With 3-6 m/s at either azimuth every V2 stack passes horizontal at 0.55-0.73 s.
- `tms8a_v2` departs a little later than before the normal force (0.68 s, 15.3 m): at its negative margin the
  sideways motion the force starts turns the nose back. At a positive margin it does the opposite.
- **8A's stack with its fins at -7.9° (not as built), at positive margins:** with its `cn_zero` it loops under thrust
  at +3, +4, +5, +6 and +8 cal, in 0, 3
  and 6 m/s on both sides. Without it (the moment alone) +3 cal gave 3° in calm air and 17-28° with the wind on the
  dorsal side, and +5 cal 15-59° but for a loop at 6 m/s on the ventral side.
- The test asserts the departure under 1.3 s and below 30 m for all four V2 profiles, and `tms8a_v2` (0.70 s) before
  `tms8a_v2_neutral`, 8A as built (0.81 s): the elevons set for the glide push it over sooner than the camber alone.
  Its negative case: 8C's
  stack with no camber at +1.5 cal has its nose's lowest at 88.2° off a rod tilted 1° in calm air, and at 74.0° in
  3 m/s at 270; the same symmetric stack at its as-built margin loops both ways (-85.9° and -90.0°).

**Rows not done.** 13 of the 672 boost flights read outcome `none`, and all 13 looped:
- `boost_8a`: passive, -1.0 cal, 3, 4.5 and 6 m/s, both seeds (6 flights);
- `boost_8a_neutral`: -1.5 cal, 0 and 3 m/s, both seeds (4);
- `boost_8a_neutral_270`: -1.5 cal, 0 m/s, both seeds (2);
- `boost_8c`: lean, -1.0 cal, 4.5 m/s, seed 1 (1 of the cell's 2).

summary.csv leaves them out of the loops and the medians and counts them in `not_done` (a cell none of whose flights
is done reads -1 medians). The envelopes read "n/a k/n" in those cells: "n/a 2/2" in boost_8a's -1.0 cal at 3, 4.5
and 6 m/s, boost_8a_neutral's -1.5 at 0 and 3 m/s and boost_8a_neutral_270's -1.5 at 0 m/s; "LOOP 1/1 n/a 1/2" in
boost_8c's lean -1.0 at 4.5 m/s. No other cell reads -1 or n/a.

The cause is the 6-DoF model, not V2's data. The 12 passive ones, flown again in `tools/stack_dynamics.py` alone
(passive: no fin commands, the same boost), loop with a burn path minimum of -87.7 to -89.3°. Their state then
diverges 1.3-1.8 s after burnout (4.00-4.50 s), the stack falling tail-first: the model has no ground, and its linear
normal force, -½ρA·cn_alpha·u·w, feeds energy into tail-first flight (u < 0). hitl_host then dies on the diverged
state: all 12, flown again, on a NaN GNSS position (`ValueError: cannot convert float NaN to integer`, in its
`publish`, where it sends the sensors) before their BOOST line; the earlier 8A profile (no `cn_zero`, CdA 0.0031)
overflowed an int32 sim-link field instead (`struct.error`). The lean one printed `BOOST ... looped=True`, and then
the SITL stopped answering (LOCKSTEP STALL). V1's 268 boost flights had none; V1's committed summaries stay as they
are.

## The glide: if the boost went up

`tools/sitl_matrix.py` over the SITL with TMS-8C's config (`launches/20261205/TMS-8/tms8.config`, BOOSTING passive),
on the vertical boost: the glide alone, as if the stack flew straight. The ten scenarios with five seeds each, at
8C's 249 g with its booster and the F15 (235 g), V1's `tms8v1` (untrimmed) against V2's `tms8v2` (trimmed): all 100
flights reached DONE. TMS-8A has no servos and no board: it cannot fly the endgame the matrix scores, so it is not
flown here.

| airframe | glider (booster with the F15) | median miss | in the zone | median time aloft | median apogee |
|---|---|---|---|---|---|
| V1 `tms8v1` (untrimmed, L/D 6.9) | 249 g (235 g) | 67.0 m | 8 / 50 | 93.5 s | 201 m |
| **V2 `tms8v2` (trimmed, L/D 5.4, stall 9.0 m/s)** | **249 g, 8C (235 g)** | **63.1 m** | **14 / 50** | **75.3 s** | **197 m** |

| scenario | `tms8v1` 249 g | `tms8v2` 249 g |
|---|---|---|
| noise05 | 62 m, 0/5 | 63 m, 0/5 |
| noise10 | 72 m, 0/5 | 63 m, 0/5 |
| noise25 | 54 m, 1/5 | 86 m, 0/5 |
| wind00 | 72 m, 0/5 | 63 m, 0/5 |
| wind03 | 55 m, 0/5 | 17 m, 5/5 |
| wind06 | 42 m, 5/5 | 19 m, 5/5 |
| wind09 | 55 m, 2/5 | 24 m, 4/5 |
| wind12 | 109 m, 0/5 | 98 m, 0/5 |
| corner_spike | 72 m, 0/5 | 62 m, 0/5 |
| corner_stress | 205 m, 0/5 | 195 m, 0/5 |

glide_249 was flown again for the trimmed stall (stall_ms 7.8 → 9.0), and tms8v1's 50 rows came out byte-identical to
the earlier run's. The earlier tms8v2s read 50.4 m, 28/50, 89.3 s, 197 m untrimmed (6.6, 12.8, 7.8 m/s), and 58.6 m,
13/50, 75.4 s, 197 m trimmed with the stall still at a lift coefficient of 0.8 (5.4, 13.3, 7.8).

- **At the same mass V2 flies a little faster and stalls 1.2 m/s higher.** tms8v1's 13.6/8.3 m/s at 282 g scale to
  12.8/7.8 at 249 g; tms8v2's are 13.3/9.0: its best L/D's lift coefficient 0.28 against V1's 0.30, and its stall
  trimmed (0.61 at the wing's stall angle) against V1's untrimmed 0.8. V1 trimmed would stall higher too; it is not
  computed here.
- **The stall sets the endgame's bank.** The SITL's endgame banks only as steep as its airspeed allows over the
  airframe's stall, with the config's margin of 1.2: at the 13.3 m/s trim, 48.7° with 9.0 against the 60° cap with
  7.8, so its turns are 15.8 m in radius against 10.4. Against the stall at 7.8, V2's calm-air medians grow by 1-17 m
  (noise25 the most, 68 → 86 m). In wind they move by -5 to +4 m, and wind09 lands one more in the zone (3 → 4 of 5).
- **What differs is the L/D (5.4 trimmed against V1's untrimmed 6.9) and the boost CdA (0.0033 against 0.0031).** V2
  stays up 18 s less (75.3 against 93.5 s, -19 %) and peaks 4 m lower (197 against 201 m, -2 %).
- **The landings differ in wind, not in calm air.**
  - The no-wind five (noise05/10/25, wind00, corner_spike): in the zone 0 against 1 of 25; the medians 62-86 m
    against 54-72 m. V2 is 9 m closer in noise10, wind00 and corner_spike, 31 m further in noise25 and level in
    noise05.
  - The windy five: in the zone 14 against 7 of 25. At 3-9 m/s V2 lands 23-38 m closer (17, 19 and 24 m against 55,
    42 and 55); at 12 m/s and in the corner stress both miss by 98-205 m, V2 10-11 m closer.
  - A ~22 % shorter glide changes where the endgame's orbit falls: the energy lottery of the earlier studies. Most of
    the medians move inside the matrix's ~30 m trust bar ([TMS-8-stl_v1](../TMS-8-stl_v1/README.md)). wind03's 38 m
    and wind09's 32 m closer, and noise25's 31 m further, are just past it.
  - **Report it as "the landing is no worse"**, not as V2 landing better: V1's row is V1's untrimmed polar, and V1
    trimmed would glide shorter still (its tip fins trim a lift coefficient of 0.3 only with -20° and more).
- **Compare tms8v2 with this folder's tms8v1, not with V1's published rows** (240 g 12/50, 282 g 38/50, 300 g 25/50):
  those flew TMS-8C's config before `boost_active`, with the lean law in the vertical boost; this matrix flies the
  config as it is now, passive.
- **The trim is the simulator's:** tms8v2 is the trimmed glider's polar and stall. 8C holds that trim with -7.5° of
  elevon at its best L/D at 172 mm, well inside its ±45° (V1 needed -20° and more), and its 1-g stall with -14.2° at
  an angle of attack of 17.1°.

**Per instance, calm to 4.5 m/s, with the usual flight charts** (2026-11-27):
[TMS-8-glide_compare](../TMS-8-glide_compare/README.md) flies 8C's flight law (20 SITL flights) beside 8A with no
control, as if 8A trimmed upright.
- **8C:** 73 s from the ignition to the touchdown. In the zone 5 of 5 at 4.5 m/s and 3 of 5 at 3 m/s; 50-67 m out
  in calm air and at 1.5 m/s.
- **8A**, on its own polar with its fins fixed for the glide: 134 s in a straight line, landing 0.8-1.9 km from the
  pad wherever its heading points.

## Re-run

The commands as run on 2026-11-26, from the repo root on panda.

**The code:** the runs used `d182d352187a` (`lmoiseichuk/phase7_launch_preparation`; `eede8ed59dce`'s code: d182d35
changed only the README, its turntable picture and `tools/render_model.py`'s docstring) with this study's changes. The
commit that adds this folder carries those changes on top of `326fb848fc8f`; the two commits between (b95f049:
`tools/control_center.sh` and `doc/skills.md`; 326fb84: the firmware's version stamp, which the sitl crate does not
build) change nothing the study runs. This study's changes:
- `tools/model_analysis_v2.py`;
- `tools/stack_dynamics.py`: the profile key `cn_zero`, the STACKS `tms8a_v2`, `tms8a_v2_neutral`, `tms8a_v2_finless`
  and `tms8c_v2`;
- `tools/hitl_host.py`: HOST_AIRFRAMES `tms8v2`;
- `tools/boost_sweep.py`: the summary's `not_done`, `--summarise`, the envelope's title.

**The SITL binary:** `src/avionics/target/panda/release/sitl`, built at `eede8ed59dce` with stable rustc 1.99.0
(b940084d7), sha256 `cead25a745eca37127ad0d620a80feb99a7b1768595241872c79e7d929721f60` (src/avionics is the same at
d182d35):

```
export PATH="$HOME/.cargo/bin:$PATH"
(cd src/avionics && CARGO_TARGET_DIR=target/panda cargo build --release -p sitl)
```

**The numbers behind the profiles and the airframe:**

```
python3 -B tools/model_analysis_v2.py
```

**Not reproduced by a command here:** the 6-DoF-alone figures (the calm-air table, the departures in 3-6 m/s, 8A at
positive margins and before its normal force) are one-off runs of `tools/stack_dynamics.py` (10 ms steps, the 1.5 m
rail, 3 s; `src/control/test/test_stack_dynamics.py` holds the calm-air departures). So are the rows not done flown
again, alone and through hitl_host, the boost rows flown again for the spot checks below, and the SITL's 8A before its
normal force (the earlier profile, its rows replaced).

**The lean law's config:** 8C's own (`launches/20261205/TMS-8/tms8.config`, `"boost_active": false`, BOOSTING
passive) without the switch, written outside the repo:

```
LEAN=/tmp/tms8_lean.config
python3 -B -c "
import json, sys
config = json.load(open('launches/20261205/TMS-8/tms8.config'))
for entry in config['components']:
    if entry.get('activity') == 'flight':
        entry.pop('boost_active')
json.dump(config, open(sys.argv[1], 'w'), indent=1)
" $LEAN
```

**The runs** (boost_sweep's crosswind blows toward east; `--stack-azimuth` is where the stack's dorsal side faces: 90
the sweep's default, the wind on the ventral side; 270 the wind on the dorsal side):

```
export PYTHONDONTWRITEBYTECODE=1
export SITL=src/avionics/target/panda/release/sitl
PLOTLY=~/.local/share/pipx/venvs/plotly/bin/python
OUT=doc/sims/TMS-8-stl_v2
PASSIVE=launches/20261205/TMS-8/tms8.config
MARGINS_8C='-2.19 -1.5 -1.0 -0.5 0 0.5 1.0 1.5 2.0'
MARGINS_8A='-2.89 -1.5 -1.0 -0.5 0 0.5 1.0 1.5 2.0 2.5 3.0'
for azimuth in 90 270; do
    suffix=$([ $azimuth = 90 ] && echo '' || echo _270)
    $PLOTLY tools/boost_sweep.py --laws passive=$PASSIVE lean=$LEAN -o $OUT/boost_8c$suffix --stack tms8c_v2 \
        --glider-g 249 --margins $MARGINS_8C --winds 0 3 4.5 6 --runs 2 --workers 4 \
        --host-flags "--airframe tms8v2 --booster-g 235 --stack-azimuth $azimuth"
    $PLOTLY tools/boost_sweep.py --laws passive=$PASSIVE -o $OUT/boost_8a$suffix --stack tms8a_v2 \
        --glider-g 181 --margins $MARGINS_8A 4.0 5.0 --winds 0 3 4.5 6 --runs 2 --workers 4 \
        --host-flags "--airframe tms8v2 --booster-g 234 --stack-azimuth $azimuth"
    $PLOTLY tools/boost_sweep.py --laws passive=$PASSIVE -o $OUT/boost_8a_neutral$suffix \
        --stack tms8a_v2_neutral --glider-g 181 --margins $MARGINS_8A --winds 0 3 4.5 6 --runs 2 --workers 4 \
        --host-flags "--airframe tms8v2 --booster-g 234 --stack-azimuth $azimuth"
done
python3 -B tools/sitl_matrix.py --config $PASSIVE -o $OUT/glide_249 --airframes tms8v1 tms8v2 --masses 249 \
    --runs 5 --booster-g 235
```

`--glider-g`, `--booster-g` and `--masses` take whole grams: 180.8 → 181, 135 + 98.8 → 234, 136.5 + 98.8 → 235. With
`--boost 6dof` the stack's mass is the profile's `mass_kg`; the glider and booster flags drive the glide and the
vertical boost.

**The boost folders' glide is an earlier tms8v2's, for every stack: what the envelopes show is the boost's.**
boost_8c and boost_8c_270 flew before the trimmed polar (air_quality 6.6, trim_ms 12.8, stall_ms 7.8), the 8A folders
with the trimmed polar and stall_ms 7.8 (the 1-g stall at a trimmed lift of 0.8, before the stall was taken at the
wing's stall angle). Their runs.csv columns `aloft_s`, `miss_m` and `inside` (and summary.csv's `median_aloft_s` and
`in_zone`) are that glide's, after the separation. The boost's columns (`path_min_deg`, `tilt_max_deg`, `looped`,
`burnout_ms`, `apogee_m`) do not depend on the airframe: five 8C rows flown again with the trimmed polar (passive
+1.0 cal at 0 m/s and -0.5 at 4.5, lean +2.0 and +1.0 at 0, at 90; passive +1.0 at 4.5 m/s at 270), and four flown
with the final tms8v2 (passive: 8C +1.0 at 0 m/s at 90 and at 4.5 m/s at 270, 8A +3.0 at 3 m/s at 270, 8A at neutral
+1.0 at 0 m/s at 90), gave them to the digit. So no boost folder was flown again for the stall; boost_8c's summaries
and figures were made again from their runs.csv, flying nothing:

```
for azimuth in 90 270; do
    suffix=$([ $azimuth = 90 ] && echo '' || echo _270)
    $PLOTLY tools/boost_sweep.py --laws passive=$PASSIVE lean=$LEAN -o $OUT/boost_8c$suffix --stack tms8c_v2 \
        --glider-g 249 --summarise --host-flags "--airframe tms8v2 --booster-g 235 --stack-azimuth $azimuth"
done
```

**The flights:** 672 boost flights (288 for 8C, 208 for 8A, 176 for 8A at neutral) and 100 glide flights. The 384 of
8A on 4 workers and the 100 glide flights one by one took 2 min 45 s; glide_249 alone, flown again for the stall,
1 min 13 s.

**Data**, each folder with `runs.csv` and `summary.csv` (';'), the boost folders with the envelope as `envelope.svg`
and `envelope.html`:
- `boost_8c/`, `boost_8c_270/`: TMS-8C's stack (`tms8c_v2`), passive (its config as flown) and the lean law, margins
  in the wing's plane from its as-built -2.19 cal to +2.0, 0/3/4.5/6 m/s, two seeds each (144 flights per azimuth).
- `boost_8a/`, `boost_8a_270/`: TMS-8A's stack (`tms8a_v2`: its three fins fixed, the elevons at -7.9°, the setting
  its glide trims at, with that setting's moment and normal force, `cn_zero` -6.44), passive, from its as-built
  -2.89 cal to +5.0 (104 flights per azimuth).
- `boost_8a_neutral/`, `boost_8a_neutral_270/`: the same fins fixed at neutral (`tms8a_v2_neutral`: pitch_forcing
  -0.0084, the camber's alone; that glider cannot glide), from -2.89 to +3.0 (88 flights per azimuth): 8A as built
  since 2026-11-27.
- The four 8A folders' glide columns are 8C's flight code on an earlier 8C polar (`tms8v2`) at 181 g, not 8A's, which
  has no board: read their boost columns only.
- `glide_249/`: the glide over the vertical boost (sitl_matrix's ten scenarios, five seeds), V1's `tms8v1`
  (untrimmed) against V2's `tms8v2` (trimmed: its polar and its 1-g stall, 9.0 m/s) at 8C's 249 g (booster with the
  F15 235 g): 100 flights, flown with the final tms8v2. TMS-8A has no servos and no board: it cannot fly the endgame
  the matrix scores, so it has no glide folder.
