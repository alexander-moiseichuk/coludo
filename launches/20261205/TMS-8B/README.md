# TMS-8B — 2026-12-05: looped off the rod as 8A did, into the ground in 2.9 s

TMS-8B flew the V1 glider ([models/TMS-8/v1](../../../models/TMS-8/v1/README.md)) without its tip fins, its yaw fin
kept, on a passive booster: no control, TMS-7C's v0.1 board on plan B (MicroPython) logging every sensor to the
Luckfox ([the launch](../README.md), [the board's config](#the-boards-config)). It flew from the same pad and rod as
TMS-8A.

| | |
|---|---|
| glider | ~275 g, V1 without its tip fins |
| booster | 123 g without the motor |
| motor | F15-4 (98.8 g loaded; 8A flew an F15-2) |
| liftoff | ~496 g |
| rod | 8A's; ~6° from vertical |
| wind | calm, under 5 m/s, gusts to 10 m/s in short bursts; the stack turned on the rod in them (the operator) |

## The flight: three and a half turns, 2.9 s

<p align="center">
  <img src="plots/tumble.svg" width="900" alt="TMS-8B's flight against time from ignition: the nose's angle from vertical swings between about 27 and 165 degrees four times from 0.55 s on; the height peaks at 7.5 m (inertial) at 1.1 s while the bay baro jumps to 17 m at 0.5 s; the speed peaks at 16 m/s; the turn rates reach 1000 degrees per second; the impact at 2.87 s">
</p>

- **On the rod:** the stack rolled from the moment the thrust came on: +124°/s and 13° by 0.20 s, 23° by 0.33 s,
  then back to -108°/s at 0.43 s. At 0.20-0.24 s, 0.4-0.6 m up the rod, it began to turn across it (the rate across
  the rod from 1-5 to 16-31°/s). Those 45 ms are a hole in every fast stream: plan B's 30 ms garbage collection at
  the launch detection (BOOSTING at 0.237 s).
- **Free of the rod at 0.31-0.33 s, ~11 m/s**, as the lugs cleared it (the side load jumps from 0.3 to 1.2 g); 1.5 m of
  travel at 0.34 s, 11.9 m/s. Over at once: the nose 10° from vertical at 0.37 s, 30° at 0.45 s, **horizontal at
  0.55 s**, 4.4 m up at 14 m/s. The side load at the board peaked at 7.3 g at 0.54 s.
- **It went over toward its dorsal side,** the side the wing lifts to, about the span axis: the pitch plane the models
  said would diverge.
- **3.5 turns under thrust:** the nose went below horizontal at 0.55, 0.97, 1.66 and 2.51 s, turning 992°/s at the
  peak (0.61 s) and 613°/s on average from the first horizontal to the impact. It turned in one plane, tilted ~20°
  from vertical, while the body rolled under it at 300-600°/s. The centre of mass flew one arc, not loops.
- **Highest 7.4 m** by the strapdown at 1.13 s, 5 m from the pad. The bay baros read 17 m at 0.49 s: their bay's
  pressure, not the height ([below](#the-instruments)). Fastest 15.9 m/s at 0.48 s.
- **Burnout at 2.72 s:** the axial force at the centre of mass (the board's reading less the turns' pull on it,
  0.115 m ahead) holds the F15's 3.3 g to 2.69 s and is gone by 2.77 s, as TMS-7's F15 burnt out at 2.68 s on
  2026-10-03.
- **Nose first into the ground at 2.86 s,** 0.14 s after the burnout: 12-13 m/s on a path 42° down, the nose 150-156°
  from vertical, ~12 m from the pad. Three more hits as it tumbled on: 3.01 s (41.5 g on the ADXL375), 3.31 s and
  3.65 s. At rest from 4.24 s.
- **The ejection charge did not push the glider off.** At 6.25 s, 3.5 s after the burnout, the wreck shook for
  0.35 s: at most 0.33 g and 29°/s, then lay 0.5° from how it had. By its time it is likely the F15-4's charge (8A's
  F15-2 kicked its glider with 12.4 g). The separation switch stayed closed and no pressure step reached the glider: the
  charge may have vented into a booster crushed by the impact.
- **The separation switch opened in the loops:** at 0.58 s, while the turn's pull at the board cancelled the thrust
  (0.57-0.62 s) and unloaded the glider's seat, again 1.04-1.36 s under 2.2 g of compression, and at the
  impacts (2.93-3.01 s). The glider stayed on the booster. Plan B took the first opening for the separation and went
  to GLIDING at 0.58 s, under thrust.
- Picked up at ~64 s; the recorder ran on to 71 s.

![the launch](plots/launch.svg)

**8B and 8A did the same thing:**

| | TMS-8B (V1, -1.35 cal) | TMS-8A (V2, -2.89 cal) |
|---|---|---|
| 1.5 m of travel | 0.34 s, 11.9 m/s | 0.32 s, 12.7 m/s |
| horizontal | **0.55 s**, 4.4 m up | **0.51 s**, 4.4 m up |
| below horizontal | 4 times | 5 times |
| turn rate, peak / mean | 992 / 613°/s | 1,197 / 713°/s |
| highest (strapdown) | 7.4 m | 8.0 m |
| into the ground | 2.86 s, nose first, 12-13 m/s, ~12 m out | 2.98 s, 6.3 m/s, 16 m out |
| ejection | a 0.33 g shudder at 6.25 s (F15-4) | a 12.4 g kick at 4.85 s (F15-2) |

The impact's g are lower bounds on 8B: its three accelerometers were read at ~80 Hz, against 8A's 800 Hz logger.

## Against the model

The models said V1's stack loops off the rod ([models/TMS-8/v1](../../../models/TMS-8/v1/README.md)): in the wing's
plane its margin is -1.35 cal without the tip fins. **It did, as predicted, but much faster.** Times are from ignition
as the flight takes it (where the boost's |a| leaves 1.1 g), ~0.04 s after the model's own zero:

| `tms8b` without its tip fins | the nose horizontal | below horizontal | highest |
|---|---|---|---|
| calm air | 1.05 s | 2 times | 16 m |
| 3-6 m/s across the wing | 0.73-0.87 s | 2-3 | 10-14 m |
| 8-10 m/s across the wing | 0.67-0.72 s | 2 | 7.6-10 m |
| **flown, 2026-12-05** | **0.55 s** | **4** | **7.4 m** |

The gusts the operator saw do not explain it: even at 8-10 m/s on its back or its belly, the model's 8B turns over
0.12-0.17 s late and tumbles at a third of the measured rate. 8A, flown the same day from the same rod, fits its own
model in those gusts ([TMS-8A](../TMS-8A/README.md#against-the-model)). **V1's model is too mild:**
- The measured pitching moment against the measured side force puts the normal force 100-130 mm ahead of the centre of
  mass: -2.4 to -3.1 calibers of the 42 mm booster, where the model has -1.35 (57 mm). That is the moment fitted over
  0.355-0.45 s at the model's pitch inertia; the inertia and the centre of mass were never measured.
- The 6-DoF reproduces the flight only near -4 cal (-3.5 to -4.5) with 3-4.5 m/s on the belly: horizontal at 0.55-0.58
  s, the top at 7.3-7.6 m. Or, in calm air, with the camber's zero-angle moment 30-50 times the model's (horizontal at
  0.58-0.63 s), the equivalent of ~16° of wing incidence: not plausible.
- V1's profile credits none of the ~0.65 cal the wing's downwash costs the booster fins (V2's analysis does), and its
  inertia and centre of mass are estimates.

**What started it** cannot be separated in this data:
- a gust on the belly at the release: if wind seeded it, it blew toward ~250° magnetic, from about ENE (the operator's
  wind direction would test it);
- the wing's camber: each stack went toward its own camber's side, 8B dorsal and 8A, by its logger's axes, ventral
  (inferred);
- the rod: the stack left it already turning across it at ~80°/s, which the model's rigid rod never does.

Neither the roll nor the rod's length or lean is the cause. The roll began with the thrust, while the dynamic pressure
was under 12 Pa, and reversed after the rod; the departure is a pitch about the span. In the model the rod's length
(1.0-2.0 m) moves the departure by at most 0.03 s, and the rod leaned 100-110° away from where the stack went.

**For TMS-9:** the boost must be positively stable, with margin enough for a model that was ~2-3 times too mild on
V1. Before trusting the 6-DoF on TMS-9's CAD: fit it to both flights (margin, zero-angle moment, wind), measure the
stack's centre of mass and pitch inertia, and swing-test it.

## The instruments

- **The pitot reads the bay.** On the rod the SDP810 read 1.5-1.8 times the strapdown's dynamic pressure (96 Pa against
  57 at 0.30 s), 377 Pa at 0.53 s (2.9 times), and 0.8-1.0 times only in the final dive. The two bay baros read
  16.6-17.0 m at 0.49 s against 3.6 m: the bay's pressure 150-155 Pa below the air outside. From 0.38 s on, that
  depression accounts for the pitot's excess (52 against 32 Pa at 0.38 s, 158 against 150-155 Pa at 0.49 s): the
  SDP810's low side is open to the bay, which the flow outside sucks down. On the rod it does not: 25-40 Pa of excess
  against at most 8 Pa of depression, which the operator's gusts may explain (open). TMS-9B's SDP810 needs a static
  port.
- **The impacts were sampled, not measured:** the LSM6DSO32 read 21.2 g, the BMI323 12.6 g and the ADXL375 18.5 g at
  the first contact, the ADXL375 41.5 g at the second, against at most 1.1 g one sample before. Nothing clipped.
- **~6 % of the rows were lost on the UART** (LSM6DSO32 5.9 %, BMI323 7.6 %), as in the whole session; the board's ring
  peaked at 15 of 256 cells and dropped none. The Luckfox filmed the flight too (the operator keeps the video) and
  still kept every stream to 71 s after ignition: video and logging together kept up. The board kept its power
  through the crash; TMS-7C's lost everything after 1.3 s on 2026-10-03, when its crash cut the power with the writes
  still in the page cache ([that analysis](../../20261003/TMS-7C/README.md#why-the-recording-stops-at-131-s)).
- **The GNSS never had a fix:** GGA quality 0 in the whole session, one satellite in view at 16 dB-Hz before the
  launch. The ATGM336H gives way to a NEO-6MV2 on TMS-9B ([doc/plan.md](../../../doc/plan.md)).
- **The magnetometer** gives the directions after a refit against the strapdown's attitude (±10°; its 2026-11-28
  calibration had drifted): on the pad the dorsal side faced ~270° magnetic and the rod leaned toward ~147°; the stack
  went over toward ~250-258°, and the wreck lies ~12 m out toward ~260°.
- **Plan B's stage machine:** BOOSTING right (0.237 s); GLIDING wrong, at the switch's first opening, under thrust
  with the glider attached (with control on, the glide law would have flown the stack); LANDING right by accident
  (2.19 s, "agl 3.3 m" from the ICP-10111's elevation, which carried a +1.4 m zero; no laser reading); DONE right
  (6.88 s).
- **Plan B drops a quiet stream's rows** (`src/glider/recorder.py`, `Telemetry.push`): it decimates while
  `ticks_diff(now, last) < window`, and `ticks_diff` turns negative once a stream has been silent for 537-1074 s
  (`ticks_us` wraps at 2^30 us). 8B's separation stream last wrote at the nesting on the pad, 690 s before the launch,
  so its in-flight rows were all dropped, and the stage stream's too; the board log kept both. The fix is to decimate
  only when `0 <= ticks_diff < window`. Plan B is frozen: the operator's call for TMS-9B.

**For TMS-9B** (plan B, so each change is the operator's call):
- the NEO-6MV2: the component's `driver` set to `neo6mv2` and `hz` 5 at most; the board must talk to it (it sets the
  airborne dynamic model); a fix on the pad before the launch;
- the SDP810 + laser module with a static port for the SDP810's low side, and a still-air tare on the pad;
- plan B's separation taken only after the measured burnout and held open ≥0.5 s; the stage streams' wrap fixed; the
  pre-flight garbage collection before the launch dwell, not at the decision (it cost the departure's first 45 ms);
- the 800 Hz nose logger flown as well, the BMM350 calibrated on all three axes in the airframe, and the stack's
  centre of mass and pitch inertia measured.

## Data

- `recorder/`: the original lines of session 000156 from 30 s before ignition to the end (71.2 s), plus the session's
  `board.log` ([`tools/recorder_flight.py`](../../../tools/recorder_flight.py)). Ignition is at uptime 775.456735 s,
  2026-12-05 18:32:50.888 UTC (the session's anchor dates it).
- `flight/`: the same rows parsed and named, `t_s` from ignition, ';' like the device. Units as recorded: the gyros
  in centi-deg/s, the SDP810's `dynamic_pressure` in centi-Pa.
- `plots/`: `tumble.svg` and `tumble.html` (`src/logger/tumble.py`), `launch.svg` and `flight.html`
  (`tools/recorder_flight_plots.py`, the first 4.5 s, with the stages and the switch's open spells from the board log).
- The Luckfox's whole dump (2150 files, six sessions, 2026-11-26 to 12-05) is kept off-repo; the Luckfox was cleaned
  on 2026-12-06. Its video of the flight is the operator's, kept apart.

To reproduce it:

    python3 tools/recorder_flight.py <dump>/recordings --session 000156 -o launches/20261205/TMS-8B
    python3 src/logger/tumble.py launches/20261205/TMS-8B/flight
    ~/.local/share/pipx/venvs/plotly/bin/python src/logger/tumble.py launches/20261205/TMS-8B/flight \
        -o launches/20261205/TMS-8B/plots
    ~/.local/share/pipx/venvs/plotly/bin/python tools/recorder_flight_plots.py launches/20261205/TMS-8B --end 4.5

`tumble.py` prints the rod's thrust axis at 4.8°: the specific force's direction on the rod, which the rod's reaction
to gravity bends ~1° toward vertical. Its strapdown at plan B's ~85 Hz holds: TMS-8A's 800 Hz record thinned to that
rate gives back 8A's numbers within 10 ms. The numbers above were recomputed from the data by four independent
analyses (the kinematics on both IMUs, the departure, the 6-DoF, the instruments) and a judge, on 2026-12-06.

**Open, for the operator:** the wind's direction; the rod's length above the deflector, its diameter and stiffness;
the wreck (was the glider still seated, the motor's charge spent, where did they lie); the pitot's geometry (the
tip, the tubes, where its low side and the bay's vents open); whether the stack's centre of mass and pitch inertia
can be measured.

## The board's config

`tms8b.config` is TMS-8B's board config: TMS-7C's electronics (the v0.1 board, plan B MicroPython, firmware
`2026.10.13.9d6f27f1c7e7`), renamed TMS-8B on 2026-11-26 (the operator; [the launch](../README.md)). It flies as
TMS-7C did: telemetry only, the servos and control off, no decimation, the Luckfox camera.

**The attitude module is the SEN0697** (BMI323 0x69, BMM350 0x15, BMP581 0x47, on i2c:0). The board still ran TMS-7C's
config of 2026-08-28 ([20261003](../../20261003/TMS-7C/tms7c.config)), written before the SEN0697 replaced the
SEN0253 on 2026-10-05. It expected the SEN0253's BNO055 and BMP280, which the operator's `probe` of 2026-11-26 found
absent, and it had no SEN0697 entries, so the module went unused.

**Generated, not hand-kept:** `python3 tools/make_telemetry_config.py --launch 20261205 --board TMS-8B`. That is
config_default 20261005 (the SEN0697 primary, the SEN0253 off), a declared v0.1 (no `layout` key), and 7C's absent
parts off: the INA226, and the VL53L1X entry config_default carries since 2026-10-02. Against 7C's config only these
change:
- the id, the name and the `version` (20260828 to 20261005);
- the SEN0697's three entries, a `laser_agl_l1x` entry (off; 7C's config has none), the SEN0253's two off, and the
  priorities behind the SEN0697 (the ADXL375 behind the BMI323 on `accel`);
- config_default's `accel_int1` (GPIO 4, the ADXL375's INT1, before `adxl375_int`) and the sequencer's
  `land_timeout_ms`.

**Installed 2026-11-26** over CC: `tools/cc.py TMS-7C set-config board @launches/20261205/TMS-8B/tms8b.config`, then
`reboot`. The board joined as `TMS-8B`, config id `4324d86b1f8d`, `config_source` active, layout v0.1 (declared).
- `probe`: all 21 devices pass, the BMI323, BMM350 and BMP581 among them.
- At rest: the BMI323's gravity agrees with the LSM6DSO32's to 1.8°. The BMP581 reads 162 Pa above the ICP-10111
  (101630 against 101468 Pa), while their elevations from the ground zero agree (-0.43 and -0.57 m).

**Power on the day (the operator, 2026-11-26):** 8B's 800 mAh battery runs it for ~30 min with its camera recording
non-stop; past 40 min is risky. Power it up late on the pad, and keep the time from power-up to launch inside 30 min.

**Open:**
- **Calibrations:** the BMM350 needs a slow, level full circle in the airframe, then `calibrate mag_bmm350`; the pitot
  tare is for the pad, in still air.
- **Plan B's attitude frame:** plan B has no `axes` key and computes in the aerospace frame (x forward, y right, z
  down) on the parts' raw axes (the Rust port's `crates/control/src/attitude.rs` sets out both frames). On 8B the
  LSM6DSO32 and the BMI323 read +1 g on z at rest: z up.
  - **The magnetometer reads the right way.** On the SEN0697 the BMM350's z is opposite the BMI323's (on TMS-7F the
    BMI323 read x left and y aft, the BMM350 y right and z down; [TMS-8](../TMS-8/README.md)). So 8B's BMM350 is z
    down, plan B's own frame, and `atan2(-y, x)` turns clockwise. A turn of the module about the vertical is the
    constant the offset learnt from the GNSS track absorbs.
  - **The gyro heading runs backwards.** Plan B integrates the yaw from +gz, which a z-up part reads positive in a
    LEFT turn. Until a GNSS track above 5 m/s teaches the magnetometer's offset, `attitude`'s heading is that gyro
    alone, so on the ground it falls as the nose turns right. Its pitch likely reads nose-down positive too, if the
    LSM6DSO32's x points forward.
  - **For the data:** the rates and the magnetometer are logged at full rate (`mag_bmm350`: once calibrated, x and y
    re-centred and scaled to ±1000, z raw), so the flight's attitude is recomputed from them, not taken from
    `attitude`.
  - **The check:** after the calibration, in a slow level turn, `atan2(-y, x)` of `mag_bmm350`'s counts must rise as
    the nose turns right. `attitude`'s heading on the bench tests the gyro, not the magnetometer.
