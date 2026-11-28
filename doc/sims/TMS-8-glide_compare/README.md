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
- **8A** (`tms8v2_8a` at 181 g, the booster 234 g, CdA 0.0030 m²: no servo heads) and **8B** (`tms8v1_wing` at
  275 g, the booster 222 g, CdA 0.00265 m²): `tools/passive_flight.py`, the same physics with no board. Each separates
  1.3 s past the apogee, where the SITL separates 8C, then glides with every fin at neutral, straight along its
  heading. An uncontrolled glider lands wherever its heading at the separation takes it, so each wind is flown at
  eight headings (the scenario's 30°, then every 45°): 32 flights each.
- Two new host airframes (`tools/hitl_host.HOST_AIRFRAMES`):
  - `tms8v2_8a` is 8A's own glide if its fins were fixed where it trims: -7.9° at 172 mm, a lift coefficient of
    0.30, no servo heads ([models/TMS-8](../../../models/TMS-8/README.md), the trimmed polar by balance). L/D 5.8 at
    10.9 m/s at 181 g. 8C's polar scaled to 181 g would give it 12 s less.
  - `tms8v1_wing` is 8B's wing alone, 747 cm² over 396 mm, by V1's own drag build-up (`tools/model_analysis.glide`,
    no servo heads). L/D 6.8 at a lift coefficient of 0.26, best glide 14.9 m/s, stall 8.6 m/s at 275 g. V1 with
    its tip fins, `tms8v1`, gives 6.9 at 13.5 m/s at the same mass.
- **Every miss is scored at the touchdown:** the median GNSS fix within 0.2 s of it, against the zone. 8C's are not
  taken from the SITL's LANDED line, which scores DONE, 1.7-2.4 s later, while the simulator slides the landed glider
  with the wind (6-9 m at 3-4.5 m/s).

**Read 8A and 8B as "if it trims upright".** sim_model's glide trims itself: its pitch relaxes to -6°, its airspeed to
the polar's trim. So it flies what an uncontrolled glider that trims upright would do, held at its best L/D. The models
trim neither that way as built ([models/TMS-8](../../../models/TMS-8/README.md)): 8A at its neutral fins trims a lift
coefficient of -0.08 at 172 mm, 8B without its tip fins -0.16 at ~162 mm. After the separation they would push over
instead of gliding; this study does not model that. Likewise the boost: in the 6-DoF every TMS-8 stack as built loops
([TMS-8-stl_v1](../TMS-8-stl_v1/README.md), [TMS-8-stl_v2](../TMS-8-stl_v2/README.md)). Here all three climb
straight.

**Why the charts look like TMS-7's.** The simulator flies every airframe as the same generic glider: a glide that
trims itself, and the vertical boost. The airframe gives it only its L/D, its trim and stall speeds, and its boost
drag. Every airframe also flies the same flight law, gains and endgame. So 8C's tracks and heights have TMS-7's shape,
and only the numbers move. In the same simulator's ten-scenario matrix 8C has 197 m of apogee against TMS-7's
273-324 m, 75 s to DONE against 97-112 s, a median miss of 63 m against 42-89 m
([models/TMS-8](../../../models/TMS-8/README.md#the-sitl-tms-7-against-v2)). What sets TMS-8 apart, the boost's
stability and the trim, comes from the models, not from these charts. The taster's flights below test the board and
its firmware, not the airframe.

## The result

| wind | 8A, no control: aloft, the glide's track, the miss | 8B, no control: aloft, track, miss | 8C, its flight law: aloft, track, miss, in the zone |
|---|---|---|---|
| calm | 134 s, 1,364 m, 1,316-1,412 m | 102 s, 1,380 m, 1,332-1,428 m | 72.9 s, 851 m, **64.5 m** (55.5-66.6), 0 of 5 |
| 1.5 m/s | 134 s, 1,176-1,552 m, 1,152-1,577 m | 102 s, 1,241-1,519 m, 1,217-1,544 m | 74.1 s, 844 m, **52.9 m** (49.7-56.1), 0 of 5 |
| 3 m/s | 134 s, 988-1,739 m, 965-1,764 m | 102 s, 1,102-1,658 m, 1,078-1,683 m | 73.0 s, 807 m, **23.5 m** (21.3-27.9), 3 of 5 |
| 4.5 m/s | 134 s, 801-1,927 m, 777-1,952 m | 102 s, 963-1,796 m, 939-1,822 m | 72.9 s, 768 m, **6.6 m** (4.1-10.6), 5 of 5 |

Aloft is from the ignition to the touchdown. 8A's and 8B's ranges run over the eight headings; 8C's figures are the
median over its five runs. The apogees: 8A 236 m, 8B 205 m, 8C 197 m.

- **Time: the uncontrolled gliders stay up longest.** They fly straight at their best L/D and never turn.
  - 8A flies 10.9 m/s at L/D 5.8 and sinks 1.9 m/s, from the highest apogee: 125 s of glide.
  - 8B sinks 2.2 m/s (14.9 m/s at L/D 6.8): 93 s.
  - 8C glides 64-65 s. Its glider is heavier (2.5 m/s at L/D 5.4), but most of the gap is the simulator's off-trim
    pitch sink, which the 0.1 sensor noise drives through the pitch loop. With no noise the calm flight glides 75 s,
    and the same polar flown straight 81 s, so the endgame's turns cost ~6 s.
  - The wind moves 8A's and 8B's glides not at all, and 8C's by about a second in the median.
- **Distance:** with no control each flies its air path in a line: 1.4 km in calm air. The wind's drift (0.4-0.6 km
  at 4.5 m/s) adds or takes along its heading: 0.8-1.9 km. 8C's 0.77-0.85 km is folded over the zone.
- **Accuracy:**
  - **With no control** the touchdown is wherever the heading points, on a ring ~1.4 km around the pad pushed
    downwind. Of the 64 flights the nearest lands 0.78 km from the zone's centre (8A into a 4.5 m/s wind).
  - **8C lands in the zone in 8 of 10 flights at 3 and 4.5 m/s:** at 4.5 m/s all five, 4-11 m from the centre; at
    3 m/s three, 21-24 m, and the other two at 25-28 m just outside.
  - **In calm air and at 1.5 m/s** it lands 50-67 m from the centre, outside the 40 m-deep strip. That is the
    endgame's orbit phase at the touchdown, the lottery of [TMS-8-preflight](../TMS-8-preflight/README.md), not its
    energy.
- **On the measured F15** the numbers are lower. The SITL's flat F15 carries 49.7 N·s, the 2026-10-03 one 41.0. On
  it the 1-D boost ([models/TMS-8](../../../models/TMS-8/README.md), the boost held vertical) puts the apogees 15-16 %
  lower: 8A 199 m, 8B 174 m, 8C 166 m. The glides shrink about as much: from the ignition to the touchdown, roughly
  8A 110 s, 8B 85 s, 8C 60 s.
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
  coloured by stage, |a|, the height, and 8C's three fins as commanded). A SITL record carries none of a board's own
  streams: no attitude, gyro, power, memory, temperature or load. Those come from a board's HITL flight below.

## On the taster (HITL): 8C's flight law on a board

The SITL has no board, so the four winds flew again on the taster (2026-11-27), with its servos moving on its INA226
rail: two SG90 elevons and an MG90S yaw, where 8C carries three MG90S.
- **The rig:** the Rust firmware `avionics-2026.11.27.326fb848fc8f`, in real time over the sim-link, with the physics
  on the host (`tools/hitl_collect_host.sh`, `tools/hitl_host.py`).
- **The same scenario and airframe** as 8C's SITL flights: `tms8v2` at 249 g, the booster with the F15 235 g, sensor
  noise 0.1.
- **The taster's own bench config made HITL**, not 8C's draft: plan B's HITL gains, as every SITL flight flies.

One flight per wind, each scored at its touchdown as the SITL's are (from the board's own recorded GNSS and baro):

| wind | the taster: miss, in the zone | the SITL, 5 seeds: miss (range), in the zone | touchdown after ignition: the taster, the SITL |
|---|---|---|---|
| calm | 66.0 m, no | 64.5 m (55.5-66.6), 0 of 5 | 72.9 s, 72.8-73.8 s |
| 1.5 m/s | 56.5 m, no | 52.9 m (49.7-56.1), 0 of 5 | 73.1 s, 73.5-74.8 s |
| 3 m/s | 21.5 m, **yes** | 23.5 m (21.3-27.9), 3 of 5 | 73.0 s, 72.7-73.4 s |
| 4.5 m/s | 1.7 m, **yes** | 6.6 m (4.1-10.6), 5 of 5 | 73.5 s, 72.4-73.2 s |

**The board flies what the SITL predicts:** each landing inside the SITL's range or within 2.5 m of it, the touchdown
within 0.4 s of its range.

**The board itself** (calm, 1.5, 3, 4.5 m/s):

| | |
|---|---|
| the control tick (100 Hz): its longest work, its worst lateness, overruns | 508, 618, 525, 485 µs; 3, 10, 8, 7 µs; 0 |
| the sim-link's frames answered | all (3,902-3,986 a flight) |
| mean load, core 0 and core 1 | 34-38 %, 2 % |
| the heap's low point; internal RAM's | 23.0-23.1 MB; 102 KB |
| the board's temperature, highest | 36.3 °C |
| the servo rail (INA226): energy, moves, degrees | 56.3, 52.0, 54.2, 57.6 J; 3,161-3,382 moves over 17,000-18,100° |

- **8C's servos would draw more:** the taster flies SG90 elevons, at ~3.0-3.2 J per 1,000°. An MG90S takes 1.46x
  an SG90's energy per move, about +45 % of the rail's energy with three
  ([TMS-7-mg90s_yaw](../TMS-7-mg90s_yaw/README.md)): ~75-85 J a flight.
- **The first try reset the board mid-flight.**
  - **The cause:** on the taster's shared USB supply (its servo rail at 4.6-4.8 V) the servos' draw cut the board's
    power. Each flight reset 1-3 times, `reset_cause power-on`.
  - **The warm start recovered every reset**, back to gliding, or to boosting when the reset came in the climb.
    But the flight's data then split across sessions, and the 4.5 m/s run came back after its apogee and glided from
    19 m.
  - **The four flights above ran clean** with TMS-8C, on the same USB, switched off: every frame answered, and after
    each run the board's boot was the flight's plus one.

**The charts:**
- `8C_hitl_report_w<wind>.html`: `tools/flight_report.py`'s interactive report of each flight. The 3D track by stage,
  |a|, the height, the speed and the attitude; the three fins as commanded; the board's health (load, temperature,
  memory, rescues, interrupts) and the servo rail's power; the gyro, the airspeed (the pitot, the governor's estimate,
  GNSS), the control's authority.
- `8C_hitl_report_w<wind>.svg`: the ground track over the pad and the zone, beside the height and the roll.
- `8C_hitl_compare_wind.svg`: the four winds' tracks on one plan.

**Re-run** with the hub up, the taster on the panda net, its card in (a board without a card: `RING=1` pulls each run
from its flash ring):

```
for w in 0 1.5 3 4.5; do PORT=/dev/ttyACM1 HOST_FLAGS="--airframe tms8v2 --booster-g 235" \
    tools/hitl_collect_host.sh taster 192.168.102.152 F15 w$w 0.1 $w 210 False <dir> 249; done
```

Then `tools/flight_report.py <dir>/w<wind>/flight` and `tools/flight_svg.py` draw the charts.

## Data and re-run

`runs.csv` holds the 84 flights, one row each: the apogee, the separation's time and height, the touchdown, the
glide's time and ground track, the touchdown's distance from the pad, the miss, in the zone. `summary.csv` holds per
instance and wind the median, lowest and highest over the runs or headings. Both use ';'. The flights' records stay
out of git (~19 MB); this flies them again in ~25 s:

```
SITL=src/avionics/target/panda/release/sitl ~/.local/share/pipx/venvs/plotly/bin/python tools/glide_compare.py \
    -o <dir> --config launches/20261205/TMS-8/tms8.config --instance 8A=passive,tms8v2_8a,181,234 \
    --instance 8B=passive,tms8v1_wing,275,222 --instance 8C=sitl,tms8v2,249,235
```

This folder is that `<dir>` without its `flights/` (the records). One flight alone:
`tools/passive_flight.py --airframe tms8v2_8a --glider-g 181 --booster-g 234 --wind 3 --record <dir>`.
