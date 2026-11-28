# TMS-8's three instances in the glide: time aloft, distance and landing, calm to 4.5 m/s

**What it asks.** On 2026-12-05 three TMS-8 instances fly the F15 ([the launch](../../../launches/20261205/README.md)):
8C with its board's flight law (V2, three MG90S), 8A and 8B with no control at all (8A: V2, its fins fixed at
neutral, no board; 8B: V1 without its tip fins, plan B's board on telemetry only). If each boost goes straight up,
how long does each stay up, how far does it fly, and how close to the zone does it land? The calm and light winds of
a launch day, to 4.5 m/s; no corner cases.

**How it was flown** (`tools/glide_compare.py`, 2026-11-27). Every flight is sim_model's HPRC scenario: its pad, its
zone (a strip ~40 m N-S by ~187 m E-W, its centre ~50 m NNW of the pad), the glide's heading of 30° from the
separation. The SITL's flat F15 lifts each stack straight up (sim_model's vertical climb). The wind blows toward 210°,
from the NNE against that heading, at 0, 1.5, 3 and 4.5 m/s:
- **8C** (V2's `tms8v2`, 249 g, the booster with the F15 235 g, boost CdA 0.0033 m²): the Rust flight code in the
  SITL (`tools/hitl_host.py --sitl`, built at `eede8ed`; to HEAD only the version stamp changed). Its draft config
  `launches/20261205/TMS-8/tms8.config` flies as every SITL flight does, made HITL: plan B's HITL test gains (its own
  are empty), BOOSTING passive. Five seeded runs per wind (sensor noise 0.1): 20 flights.
- **8A** (`tms8v2` at 181 g, the booster 234 g, CdA 0.0030 m²: no servo heads) and **8B** (`tms8v1_wing` at 275 g,
  the booster 222 g, CdA 0.00265 m²): `tools/passive_flight.py`, the same physics with no board. Each separates
  1.3 s past the apogee, where the SITL separates 8C, then glides with every fin at neutral, straight along its
  heading. An uncontrolled glider lands wherever its heading at the separation takes it, so each wind is flown at
  eight headings (the scenario's 30°, then every 45°): 32 flights each.
- `tms8v1_wing` is new (`tools/hitl_host.HOST_AIRFRAMES`): 8B's wing alone, 747 cm² over 396 mm, by V1's own drag
  build-up (`tools/model_analysis.glide`, no servo heads). L/D 6.8 at a lift coefficient of 0.26, best glide
  14.9 m/s, stall 8.6 m/s at 275 g; V1 with its tip fins, `tms8v1`, gives 6.9 at 13.5 m/s at the same mass.

**Read 8A and 8B as "if it trims upright".** sim_model's glide trims itself: its pitch relaxes to -6°, its airspeed to
the polar's trim. So it flies what an uncontrolled glider that trims upright at its best L/D would do. The models
trim neither that way as built ([models/TMS-8](../../../models/TMS-8/README.md)): 8A at its neutral fins trims a lift
coefficient of -0.08 at 172 mm, 8B without its tip fins -0.16 at ~162 mm. After the separation they would push over
instead of gliding; this study does not model that. Likewise the boost: in the 6-DoF every TMS-8 stack as built loops
([TMS-8-stl_v1](../TMS-8-stl_v1/README.md), [TMS-8-stl_v2](../TMS-8-stl_v2/README.md)). Here all three climb
straight.

## The result

| wind | 8A, no control: aloft, the glide's track, the miss | 8B, no control: aloft, track, miss | 8C, its flight law: aloft, track, miss, in the zone |
|---|---|---|---|
| calm | 122 s, 1,279 m, 1,231-1,327 m | 102 s, 1,380 m, 1,332-1,428 m | 72.9 s, 851 m, **63.1 m** (54.4-65.6), 0 of 5 |
| 1.5 m/s | 122 s, 1,110-1,448 m, 1,086-1,474 m | 102 s, 1,241-1,519 m, 1,217-1,544 m | 74.1 s, 844 m, **49.0 m** (45.8-52.1), 0 of 5 |
| 3 m/s | 122 s, 941-1,618 m, 917-1,643 m | 102 s, 1,102-1,658 m, 1,078-1,683 m | 73.0 s, 807 m, **16.5 m** (15.0-21.6), 5 of 5 |
| 4.5 m/s | 122 s, 772-1,787 m, 748-1,812 m | 102 s, 963-1,796 m, 939-1,822 m | 72.9 s, 768 m, **3.1 m** (0.7-5.8), 5 of 5 |

Aloft is from the ignition to the touchdown. 8A's and 8B's ranges run over the eight headings; 8C's figures are the
median over its five runs. The apogees: 8A 236 m, 8B 205 m, 8C 197 m.

- **Time: the uncontrolled gliders stay up longest.** They fly straight at their best L/D and never turn. 8A at
  181 g flies 11.3 m/s at L/D 5.4 and sinks 2.1 m/s from the highest apogee: 113 s of glide. 8B sinks 2.2 m/s
  (14.9 m/s at L/D 6.8): 93 s. 8C's 64-65 s is its heavier glider (2.5 m/s at L/D 5.4) and the endgame's turns,
  whose bank raises the sink: the same polar flown straight would glide 81 s. The wind moves no glide's time by more
  than a second.
- **Distance:** with no control each flies its air path in a line: 1.3-1.4 km in calm air, and the wind's drift
  (~0.4-0.5 km at 4.5 m/s) adds or takes along its heading: 0.8-1.8 km. 8C's 0.77-0.85 km is folded over the zone.
- **Accuracy:** with no control the touchdown is wherever the heading points, on a ring ~1.3 km around the pad
  pushed downwind. Of the 64 flights the nearest lands 0.75 km from the zone's centre (8A into a 4.5 m/s wind).
  8C lands in the zone at 3 and 4.5 m/s (10 of 10, 0.7-22 m from the centre). In calm air and at 1.5 m/s it lands
  46-66 m from the centre, outside the 40 m-deep strip. That is the endgame's orbit phase at the touchdown, the
  lottery of [TMS-8-preflight](../TMS-8-preflight/README.md), not its energy.
- **On the measured F15** the numbers are lower. The SITL's flat F15 carries 49.7 N·s, the 2026-10-03 one 41.0. On
  it the 1-D boost ([models/TMS-8](../../../models/TMS-8/README.md), the boost held vertical) puts the apogees 15-16 %
  lower: 8A 199 m, 8B 174 m, 8C 166 m. The glides shrink about as much: from the ignition to the touchdown, roughly
  8A 100 s, 8B 85 s, 8C 60 s.
- **The separation:** the SITL separates where the board sees the apogee, 1.3 s past it and ~9 m below; 8A and 8B
  separate there too. The real one is the F15-4's ejection charge: at 2026-10-03's delay, 5.8 s after the burnout, it
  fires ~2 s after the apogee ([models/TMS-8](../../../models/TMS-8/README.md), open question 12).

## The charts

![per wind: time aloft, the glide's track, the miss, the apogee](compare.svg)

`compare.svg` and `compare.html`: per wind, the time from the ignition to the touchdown, the glide's ground track,
the miss from the zone's centre (log scale; the dotted line is the zone's half depth, 20 m), and the apogee. Each
point is the median over the runs (8C) or the headings (8A, 8B), with bars from the lowest to the highest.

![the ground tracks](tracks.svg)

`tracks.svg` and `tracks.html`: the ground tracks in calm air and at 4.5 m/s. The top row shows the whole flights, the
bottom row the zone's surroundings. 8C's five runs are solid. For 8A and 8B the scenario's heading is solid and the
other seven are dotted; x marks each touchdown.

![height against time](profiles.svg)

`profiles.svg` and `profiles.html`: the height against the time in calm air.

**The usual flight charts, per instance** (8C's run 1; 8A and 8B at the scenario's heading, 30°, into the wind):
- `8A_report_w<wind>.svg`, `8B_…`, `8C_…`: `tools/flight_svg.py`'s report of each wind, the ground track over the
  pad and the zone beside the height.
- `8A_compare_wind.svg`, `8B_…`, `8C_…`: the four winds' tracks on one plan.
- `8A_report_w0.html`, `8B_…`, `8C_…`: `tools/flight_report.py`'s interactive report of the calm flight (the 3D track
  coloured by stage, |a|, the height, the airspeed, and 8C's left elevon). The records carry no attitude, so the roll
  and attitude panels stay empty.

## Data and re-run

`runs.csv` holds the 84 flights, one row each: the apogee, the separation's time and height, the touchdown, the
glide's time and ground track, the touchdown's distance from the pad, the miss, in the zone. `summary.csv` holds per
instance and wind the median, lowest and highest over the runs or headings. Both use ';'. The flights' records stay
out of git (~17 MB); this flies them again in ~25 s:

```
SITL=src/avionics/target/panda/release/sitl ~/.local/share/pipx/venvs/plotly/bin/python tools/glide_compare.py \
    -o <dir> --config launches/20261205/TMS-8/tms8.config --instance 8A=passive,tms8v2,181,234,0.0030 \
    --instance 8B=passive,tms8v1_wing,275,222 --instance 8C=sitl,tms8v2,249,235
```

This folder is that `<dir>` without its `flights/` (the records). One flight alone:
`tools/passive_flight.py --airframe tms8v2 --glider-g 181 --booster-g 234 --boost-cda 0.0030 --wind 3 --record <dir>`.
