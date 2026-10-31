# TMS-8 — the attitude filter flies alone: the boost and the glide on the board's own attitude

**What it asks.** TMS-8 has no BNO055: its attitude is the board's complementary filter alone, and the lean boost law
(BC5, law A) steers on it. Until 2026-10-14 every HITL and SITL flight published the sim's own attitude at priority 0,
so the filter only mirrored it: the filter had never flown. Does it hold the boost and fly the glide, and what did the
plan B -> Rust audit's fixes change?

**How it was flown.** `tools/hitl_host.py --no-attitude`: the sim publishes no attitude, and its sensors read as a real
airframe's (the 1 g on the nose axis on the pad, the gyro's BODY rates, the separation's jump handed over as a perfect
gyro would see it, a 60 s pad on which the filter settles). TMS-8's board config, F15, 285 g glider, the vertical boost
and the 6-DoF boost (`--boost 6dof`, the stack `tms7d`), crosswind toward 90 degrees, 3 seeds a cell. The IMU noise
either the sim's `--noise 0.1` fraction (+-10 % of every sample, no bias: hostile) or `--imu-noise real` (the
LSM6DSO32 as measured at rest: white noise and a seeded constant bias per axis, gyro up to 0.6 deg/s). `--score`
scores the filter against the truth: the tilt error (degrees between the true and estimated down axis, free of the
Euler angles' degeneracy at a vertical nose) in the boost and the glide, and the glide's heading error.

## What the audit found in the filter, and what was done

| | found | fixed |
|---|---|---|
| the GNSS course | never reached the filter on a board: the heading was the gyro's from power-up | wired (`f40154c`) |
| the kinematics | plan B added the body rates to the Euler angles: a banked turn drifted the pitch, a spinning boost scrambled all three (the lean law looped at 56 m) | a quaternion (`c64fe1a`) |
| BOOSTING | the accelerometer pull read thrust and drag as gravity, snapping the estimate to nose-up | no pull in BOOSTING (`c64fe1a`) |
| the gyro bias | a real gyro's constant bias drifts the attitude through every gated turn | learned at rest in SETTING, each IMU its own (`85683e4`, `c593ca4`) |
| the turn | the pulls that fire in banked flight flatten the bank | omega x V off the accelerometer, at the pitot's airspeed (`85683e4`, `c593ca4`) |
| the HITL hand-over | the sim-link holds a sample 1 s, so the filter copied the sim's last attitude frozen for a second after it stopped | mirror only a current sample (`3d9968f`) |
| a warm start into BOOSTING | the filter published an un-anchored LEVEL guess and the lean law saturated on it | publish nothing until anchored (`c593ca4`) |

## SITL: before and after the audit's first fixes (`sitl_runs.csv`, noise 0.1)

"After" here is `c64fe1a`: the course, the quaternion, no pull in BOOSTING (not yet the bias, the centripetal or the
hand-over fix).

| boost | attitude | firmware | 0 m/s | 3 m/s | 6 m/s |
|---|---|---|---|---|---|
| vertical | the sim's | before = after | 81-92 m, 97-100 s | 50-64 m, 98-100 s | 9-20 m (3 in), 99-100 s |
| vertical | the filter | before | crashed: 215 m, 34 s | 215-264 m, 35 s | 199-213 m, 35 s |
| vertical | the filter | after | 25-80 m (1 in), 77-83 s | 36-58 m (3 in), 85-88 s | 57-168 m (2 in), 89-93 s |
| 6-DoF | the sim's | before = after | path 89-90, 89-91 m, 69 s | path 85-86, 75-87 m | 1 loop of 3 |
| 6-DoF | the filter | before | path 79-88, 84-146 m, 22-24 s | path 82-84, 24 s | 2 loops of 3, 8-18 s |
| 6-DoF | the filter | after | **path 89-90**, 8-76 m (2 in) | **path 86**, 47-72 m (1 in) | **no loop** (path 56-57), 25 s (the hand-over freeze) |

- On the sim's attitude the fixes change nothing (identical flights): the law was right; its attitude was not.
- Before them the filter alone crashed every flight. After, every one lands, and the lean boost holds the 6-DoF stack
  on the filter as on a perfect attitude, 6 m/s included.

## SITL: the bias and the centripetal (`sitl_filter_variants.csv`, the measured IMU)

| variant | glide tilt, RMS (median) / worst | heading RMS | vertical: miss, in the zone, aloft | 6-DoF: in the zone, loops |
|---|---|---|---|---|
| neither (`c64fe1a`'s filter) | 3.2 / 8.8 deg | 19.8 | 80 m, 2 of 9, 72 s | 2 of 9, 1 |
| the bias | 1.5 / 3.8 | 7.1 | 66 m, 2 of 9, 83 s | 4 of 9, 0 |
| **the bias + the centripetal** | **0.6 / 3.0** | 8.6 | **47 m, 5 of 9, 88 s** | 3 of 9, 0 |
| the bias + the centripetal, turn gate opened | 3.1 / 10.9 | 7.1 | 80 m, 1 of 9, 82 s | 2 of 9, 0 |
| the centripetal alone, gate opened | 3.3 / 10.6 | 8.5 | 81 m, 2 of 9, 78 s | 3 of 9, 1 |

The bias and the centripetal went in on, the turn gate kept: opened, the airspeed estimate's error costs more than the
gate does. (These ran before the review moved the correction to the pitot's measured airspeed and fixed the hand-over.)

## SITL: the firmware as shipped (`sitl_shipped.csv`, `c593ca4`)

| boost | IMU | boost tilt RMS / worst | glide tilt RMS / worst | heading RMS | miss (median), in the zone | aloft | loops |
|---|---|---|---|---|---|---|---|
| vertical | +-10 % | 0.0 / 0.1 | 0.8 / 2.3 | 11.8 | 53 m, 5 of 9 | 90 s | 0 |
| vertical | measured | 1.0 / 1.1 | 0.5 / 1.6 | 9.9 | 43 m, 6 of 9 | 89 s | 0 |
| 6-DoF | +-10 % | 1.1 / 4.0 | 0.8 / 2.1 | 20.0 | 70 m, 3 of 9 | 62 s | 0 (path >= 56) |
| 6-DoF | measured | 1.1 / 6.0 | 0.6 / 1.5 | 15.4 | 66 m, 4 of 9 | 63 s | 0 (path >= 51) |

On the filter alone TMS-8 now lands at least as well as on the sim's perfect attitude (the vertical boost 3 of 9 in
the zone there, the 6-DoF 0 of 9). The heading error is mostly the crab: the filter pulls its heading onto the GNSS
track (the navigation steers by the track), so a crosswind's crab reads as heading error against the true nose.

## The boards

`hitl_runs.csv` (`d2fad7d`, before the bias and the centripetal; the +-10 % IMU) and `hitl_runs_final.csv`
(`c593ca4`, the measured IMU, a 40 s pad).

| board | firmware | run | miss | aloft | burn: path min / most lean |
|---|---|---|---|---|---|
| taster | `d2fad7d` | the sim's attitude, vertical | 88.6 m | 99.2 s | |
| taster | `d2fad7d` | the filter, vertical | 96.9 m | 75.4 s | |
| taster | `d2fad7d` | the sim's attitude, 6-DoF | 88.1 m | 68.7 s | 86.4 / 4.8 deg |
| taster | `d2fad7d` | the filter, 6-DoF | 48.5 m | 55.2 s | **89.9 / 0.2 deg** |
| TMS-7F | `d2fad7d` | the sim's attitude, 6-DoF | 90.8 m | 69.1 s | 88.5 / 3.6 deg |
| TMS-7F | `d2fad7d` | the filter, 6-DoF | 76.6 m | 51.2 s | **89.7 / 0.4 deg** |
| taster | `c593ca4` | the sim's attitude, vertical (+-10 %) | 83.6 m | 99.8 s | |
| taster | `c593ca4` | the filter, vertical | 71.1 m | 77.7 s | |
| taster | `c593ca4` | the filter, 6-DoF | 115.0 m | 47.9 s | **89.6 / 0.6 deg** |
| TMS-7F | `c593ca4` | the sim's attitude, vertical (+-10 %) | 86.3 m | 99.4 s | |
| TMS-7F | `c593ca4` | the filter, vertical | 56.7 m | 89.9 s | |
| TMS-7F | `c593ca4` | the filter, 6-DoF | 71.3 m | 64.3 s | **89.8 / 0.3 deg** |

- **The board's filter holds the boost closer to vertical than the sim's published attitude**: the lean law chasing a
  noisy published attitude leaned 3.6-4.8 degrees; on the filter, which integrates the gyro, 0.2-0.6.
- The filter carried each filter-alone flight (`free_rows`: its free-running attitude.csv rows, all but the pad's
  settling and the separation's half second); the sim's-attitude flights mirrored it.
- The realtime glides on the filter run shorter than the SITL's (48-90 s against 63-89): one seed each, the landings
  a lottery as in every study, and realtime adds the Wi-Fi's bunched frames. The boost is the same on both boards.

## Closing: `course_shift` 7.5 (`sitl_closing.csv`, `7452e2c`)

The filter pulls its heading onto the GNSS track 2^-shift per tick. Plan B's 5 (tau 0.64 s) drives a crosswind's crab
out, so the wind triangle lost the crosswind; 10 kept it but landed worse. The operator chose 7.5 (tau 3.6 s), and the
closing matrix flew it against 5: TMS-8's config, F15, the measured IMU, 0/3/6 m/s crosswind, the vertical and the
6-DoF boost. New in it: `--pad-heading unknown`, the separation no longer hands the filter north (a real board's
heading is its power-up pose until the track pulls it), 5 seeds a cell, and the old known heading at 3 seeds.

| pad heading | boost | `course_shift` | miss (median) | in the zone | heading RMS | wind error |
|---|---|---|---|---|---|---|
| unknown | vertical | 5 / 7.5 | 55 / 58 m | 9 / 10 of 15 | 10.6 / 15.2 deg | 1.9 / 1.4 m/s |
| unknown | 6-DoF | 5 / 7.5 | 65 / 72 m | 4 / 3 of 15 | 14.2 / 17.2 | 0.8 / 0.8 |
| known | vertical | 5 / 7.5 | 42 / 45 m | 6 / 8 of 9 | 9.9 / 7.6 | 2.0 / 1.4 |
| known | 6-DoF | 5 / 7.5 | 66 / 70 m | 4 / 4 of 9 | 15.4 / 11.1 | 1.8 / 1.0 |

- Paired seed for seed and widened to 108 pairs (the review flew seeds 6-15 too), 7.5 is neutral: the median miss
  +0.6 m, in the zone 48 -> 51, and the tail shrinks (misses over 120 m 9 -> 2). At 6 m/s on the vertical boost it
  lands 11 of 15 in the zone against 5, and reads the wind to 1.2 m/s against 3.2.
- The cost is finding north: with an unknown pad heading the heading takes ~10 s after the separation (or a warm
  start) to come within 10 degrees, against ~2.3 s at 5. It costs calm air and the short 6-DoF glides at 6 m/s.
  A fast first capture (the fast pull until the heading has met the track, then 7.5) is the phase 7 fix.
- The boost is identical at both shifts (the lean law reads roll and pitch only). The 6-DoF loops at 6 m/s in 4 of
  30 seeds on the filter and 17 of 30 on the sim's perfect attitude, on the shipped `c593ca4` as well: the
  placeholder stack's edge (the lean law needs 1.0 calibre at 6 m/s, tms7d has 0.84), 0 loops at 4-5 m/s or on a
  1.5 m rail. A phase 7 envelope requirement, not a port defect.
- The course-5, known-heading rows reproduce `sitl_shipped.csv` exactly: the harness and the cold start are unchanged.

The boards, `7452e2c`, the measured IMU, a 40 s pad, an unknown pad heading:

| board | run | miss | aloft | burn: path min / most lean | control |
|---|---|---|---|---|---|
| taster | the filter, vertical | 33.5 m, in | 88.6 s | | 0 overruns, late at most 39 us |
| taster | the filter, 6-DoF | 84.4 m | 64.7 s | 89.6 / 0.6 deg | 0 overruns, 50 us |
| taster | the filter, a panic mid-glide | 14.5 m, in | 55.9 s | | warm start: the gyro bias kept |
| TMS-7F | the filter, vertical | 95.1 m | 94.7 s | | 0 overruns, 41 us |
| TMS-7F | the filter, 6-DoF | 83.7 m | 65.5 s | 89.7 / 0.4 deg | 0 overruns, 33 us |

Every board run reached DONE. The warm start recovered GLIDING with the pad's bias as the filter's seed (`gyro 0 bias
(-0.505, 0.174, 0.212) deg/s kept as the filter's seed`) and landed in the zone.

## The re-check after the port review (2026-10-17, `2675b39`)

The port review's fixes (the pad's launch point, the stall rule over an armed hold, the card commands' gates, the
refusal of an off-clock bus, the probe's stage look, the re-zero window at DONE, the refused fins frame) flown again
on the closing's ground.

**SITL (`sitl_review_ab.csv`):** the closing matrix's 48 cells, flown by `7452e2c` and by `2675b39` built with the
new `--profile sitl` (overflow traps on) under one harness: **48 of 48 identical**, no failure, no overflow trap. The
medians moved from `sitl_closing.csv` for both builds alike (the harness's pad heading has had its own seed since):
unknown vertical 55.1 m (8 of 15 in the zone), unknown 6-DoF 57.4 m (5 of 15), known vertical 49.1 m (5 of 9),
known 6-DoF 74.8 m (4 of 9).

**The boards (`hitl_runs_review.csv`)**, the closing's figures in brackets:

| board | run | miss | aloft | burn: path min / most lean | control |
|---|---|---|---|---|---|
| taster | the filter, vertical | 90.3 m (33.5, in) | 95.6 s (88.6) | | 0 overruns, late at most 40 us (39) |
| taster | the filter, 6-DoF | 68.1 m (84.4) | 65.0 s (64.7) | 89.6 / 0.6 deg (89.6 / 0.6) | 0 overruns, 54 us (50) |
| taster | the filter, a panic mid-glide | 169.3 m (14.5, in) | 48.8 s (55.9) | | 0 overruns, 4 us (4); warm gate: recover gliding |
| TMS-7F | the filter, vertical | 91.2 m (95.1) | 96.0 s (94.7) | | 0 overruns, 37 us (41) |
| TMS-7F | the filter, 6-DoF | 69.9 m (83.7) | 65.6 s (65.5) | 89.8 / 0.3 deg (89.7 / 0.4) | 0 overruns, 31 us (33) |

- No deviation that comes from the firmware: every run reached DONE, the boost repeats to a tenth of a degree, the
  lateness within 5 us. The landings are one seed each (the taster's vertical went 33.5 -> 90 m, 7F's 95 -> 91 m).
  The one flight-path change, the pad's launch point, acts only when the mission holds none, and every HITL run sets
  one (a warm start restores it from the crumb). The panic run's miss sits in the reboot runs' spread (14.5 m at the
  closing, 201 m on `bd01987`): the panic lands 1-6 s into the glide at random, and the rebuilt filter's first
  seconds are a phase 7 item.
- One harness fault: `--clean` ran before the sim's frames started, so the `hitl` channel sat unfed on the pad
  through every `rm`, the board counted lapses and its attitude rows paused (7F, 357 old sessions: 384 s and 38,389
  lapses; the taster 290 and 213, against 62 and 124 at the closing). Fixed in `49d07dc`: the re-flown taster
  vertical counts 28 (87.8 m, 75.4 s, 47 us). No run has a row gap over 30 ms between BOOSTING and DONE.

## The cycle after the driver day (2026-10-19/20, `2acf913`; the pause fix `24a1cc9`)

A day of driver work for proper (the bench prober) changed what runs on the boards: every driver gained an on-demand
datasheet self-test (`probe deep`), the BMP280's freshness verdict, the INA226's signed ALERT limit, the BNO055 re-armed
after a port scan, the I2C/SPI layer moved into its own crate. The flight law did not change: no diff in sequencer,
control, controller, databoard, warmstart, mission, sim_link, recorder or flash_ring since `2675b39`. Three legs, each
against the review's `2675b39`.

**Host:** 104 suites, 1880 tests, clippy clean; the golden fixtures in sync, 42 of 42.

**SITL (`sitl_cycle_ab.csv`):** the closing matrix's 48 cells, `2675b39` and `2acf913` both with the overflow traps,
under one harness: **48 of 48 identical**, no failure, no trap. The `2675b39` binary reproduces the review's recorded
`sitl_review_ab.csv` 48 of 48: the harness is deterministic.

**The boards (`hitl_runs_cycle.csv`)**, the review's figures in brackets:

| board | run | miss | aloft | burn: path min / most lean | control | lapses |
|---|---|---|---|---|---|---|
| taster | the filter, vertical | 93.0 m (90.3) | 95.3 s (95.6) | | 0 overruns, late at most 51 us (40), work 1151 us | 5883 (290): all on the pad, a 35-session clean |
| taster | the filter, 6-DoF | 78.0 m, in (68.1) | 57.2 s (65.0) | 89.9 / 0.1 deg (89.6 / 0.6) | 0 overruns, 36 us (54), work 1510 us | 187 (213) |
| taster | the filter, a panic mid-glide | 163.1 m (169.3) | 45.0 s (48.8) | | 0 overruns, 7 us (4); warm gate: recover gliding | 31 (32) |
| TMS-7F | the filter, vertical | 84.1 m (91.2) | 72.1 s (96.0) | | 0 overruns, 35 us (37) | 32 (38389) |
| TMS-7F | the filter, 6-DoF | 49.6 m, in (69.9) | 63.7 s (65.6) | 89.5 / 0.7 deg (89.8 / 0.3) | 0 overruns, 38 us (31) | 39 (75) |

- No deviation that comes from the firmware: every run reached DONE, every fins frame answered (the panic run 3818 of
  3819, the panic's own), no attitude row gap over 30 ms between BOOSTING and DONE, the lateness and the work in the
  review's band. The landings are one seed each.
- The taster's vertical lapses are the harness: since `49d07dc` the pad's frames flow before `--clean`, and while the
  card's `rm` of 35 old sessions ran the board took no frames for 59 s in 43 stalls (1794 frames unanswered; the same
  run's saver card errors, skipped UART lines and extra flight-core allocations go with it). The review's long clean
  (7F, 357 sessions) ran with no frames at all, so the lapse figures do not compare across the two harnesses.

**Real sensors (`soak_cycle_rates.csv`), new in this cycle.** HITL masks every part whose driver changed (the sim
replaces the IMUs, the barometers, the magnetometer, the GNSS, the pitot and the laser), so each board also ran
unmasked on its own config in SETTING: 60 s to settle, then 600 s, once on `2acf913` and once on `2675b39`, each part's
stream off the card, its `inspect` before and after, the console throughout.

- **Every part is the same on both firmwares**: rows and rate within 0.01 Hz, no gap over three periods, every line's
  CRC good, the values plausible and equal (the barometers moved 20 Pa together between the sessions: the room).
- **The BMP280's 518 "no new conversion -- stale" warnings in ten minutes are gone, and they were false**: an offline
  replay of the old rule predicts 528 episodes on `2675b39` (516 of the 518 lines matched) and 561 on `2acf913`, so the
  part behaves the same; `2acf913` reads CTRL_MEAS, finds the part converting, and keeps it healthy (on `2675b39` it
  went unhealthy for ~9.6 s in all, 1.6 % of the soak). The stream is the same (~54 Hz of fresh rows of ~83 Hz of
  conversions: the IIR filter repeats still bytes). Left uncovered: a part frozen while CTRL_MEAS still reads normal.
- **The taster's i2c0 background**: single NACKs on the SEN0697 parts, 12 in ten minutes on `2acf913` against 8 on
  `2675b39` (8.9e-5 and 5.9e-5 per read; not significant), none on the SEN0253's parts on the same bus and none on
  7F at all. Some are the bus's 50 ms transfer timeout, stalling the whole owner once (the BMI323's lapses, 12 against
  4, are exactly those stalls).
- The image grew 37.7 KB (the self-tests): one more 64 KB page of code in PSRAM, `mem_free` ~40 KB lower; the internal
  and DMA RAM unchanged.

**Found and fixed: a pre-flight `probe deep` read as overruns in the flight.** On 7F one `probe deep all` took the
control figures from 0 overruns, a 432 us worst tick and 13 us lateness to **64 overruns, a 651 ms tick, 1.4 ms and
one over budget**: the LSM6DSO32's self-test holds the control thread ~0.6 s, and those figures run from boot, never
reset. Since `24a1cc9` the deep probe pauses them: the held-back ticks count as `control`'s `paused` (62 on 7F), the
worst tick stays 484 us, the lateness 12 us, the lapses unchanged.

- Harness notes: the soak's first pull of 7F's `2675b39` attitude stream got the board's own `503 busy` (the saver held
  the file); pulled again with retries it is 50 Hz with no gap, as on `2acf913`. Its last ~2 s appear twice: the A/B's
  reflash cut the session and the next boot's saver re-filed the unsaved tail (identical rows; dedupe by uptime).
- Not covered (the cycle's critic): a `probe deep` followed by a flight; the TMS-8 laser's XSHUT test (neither bench
  config wires it, only proper ran it); real sensors armed beside the camera and video writes; the I2C wedge cure,
  general call and bustune on the moved bus layer; real u-blox frames through the GNSS decoder's new fields.

## The cycle after the dependency refresh (2026-10-31, `3077449`)

What changed: 29 Cargo crates and `esp_h264` 1.5.0, on the same ESP-IDF v5.5.5 (v5.5.6 was tried and reverted: it, 6.0.3
and 6.1 refuse the CSI colour conversion below P4 v3.0, so the camera dies on our v1.x boards). No flight code changed.
Both boards on the final image, configs unchanged (taster `8d6d8c7a2a17`, 7F `ce1ae8e6a156`).

- **Host**: 104 suites, 1880 tests, clippy clean, golden 42/42.
- **SITL A/B** against `2acf913` (`sitl_1031_ab.csv`): 48 of 48 cells identical, 96 rows, no failures.
- **Five board HITL runs** (`hitl_runs_1031.csv`, same flags as the 10-19 cycle but without `--clean`): 0 overruns, late
  at most 71 us, work at most 1.31 ms, nothing lost on the ring or the logs, video 0 dropped and 0 errors. Flight-core
  allocations 142..251 against 142..923. The boards' own runs were not repeated on the old image, so this is a
  comparison with the 10-19 table, not an A/B; the misses move as far as single scenarios always do (see the preflight
  note: one scenario is good to ~30 m at best). The taster's 6-DoF landed 119.5 m off on this run, and 58.9 m on the
  v5.5.6 image earlier the same night, with the same seed. The 7F's vertical took the apogee path this time (2.8 m), against the
  burnout timeout on 10-19.
- **Real-sensor soak**, ten minutes on both boards (`soak_1031_rates.csv`): every stream's rate within 0.04 Hz of the
  10-20 table, apart from the taster's BMP280 (54.4 against 53.8, its usual uneven grid). Worst gaps unchanged in kind,
  no stream ran backwards.
- **The taster's i2c0 background**: 10 NACKs in ten minutes, against 12 and 8 before. The one
  `baro_bmp581 :: no new conversion -- stale` line came 11 ms after an `imu_bmi323` NACK on that bus, so it is that
  same background and not a new fault.

## Caveats

- The sim's separation jumps the attitude (sim_model begin_glide); `--no-attitude` hands the filter the truth for
  0.5 s there, a perfect gyro through the separation, turned since the closing matrix by an unknown pad azimuth
  (`--pad-heading`). A real separation's error is the gyro's over its pitch-over. The closing matrix drew that
  azimuth from the seed's first number, the one the sim's x gyro bias draws too (seeds 3 and 4 got nearly the same
  heading); since then it has a seed of its own.
- Two sim issues found by the closing review, both outside the firmware: the sim's magnetometer is mirrored against
  the Rust filter's frame (the magnetic fallback is not exercised in simulation), and the vertical sim clamps the
  coast's specific force at 0 g, so with a positive accelerometer bias the thrust gate holds the apogee to the 12 s
  burnout timeout (about a third of the seeds: their vertical misses are pessimistic).
- The measured IMU model is the parts at rest: the boost's vibration and the gyro's scale error are not in it.
- A warm start carries the learned gyro biases since 2026-10-14 (the crumb's `gyro_bias`, frozen at BOOSTING entry);
  before, the rebuilt filter flew the raw gyro for the rest of the flight. No run here has a warm start.
- 3 seeds a SITL cell, 1 a board run; the aerodynamics are BC1's fit and the sim's glide model (sink charged off trim).

## Files

- `sitl_runs.csv`: the before/after matrix (build, attitude, boost, wind, seed, path minimum, loop, miss, zone, aloft).
- `sitl_filter_variants.csv`: the bias and centripetal variants, with the attitude scores.
- `sitl_shipped.csv`: the shipped firmware on both IMU models, with the attitude scores.
- `hitl_runs.csv`, `hitl_runs_final.csv`: the board flights, with the filter's free-running rows.
- `sitl_closing.csv`: the closing matrix, `course_shift` 5 against 7.5, the pad heading unknown and known.
- `hitl_runs_closing.csv`: the closing board runs on `7452e2c` beside the earlier ones, with the control timing.
- `sitl_review_ab.csv`: the closing matrix flown by `7452e2c` and by `2675b39` with the overflow traps on.
- `hitl_runs_review.csv`: the board runs on `2675b39`, and the taster's vertical again on the pad-fed harness.
- `sitl_cycle_ab.csv`: the closing matrix flown by `2675b39` and `2acf913`, both with the overflow traps (10-19).
- `hitl_runs_cycle.csv`: the board runs on `2acf913` (10-19).
- `sitl_1031_ab.csv`, `hitl_runs_1031.csv`, `soak_1031_rates.csv`: the cycle after the dependency refresh (10-31).
- `soak_cycle_rates.csv`: the real-sensor soak, each part's stream on both boards and both firmwares: rows, span,
  rate, median and longest gap, gaps over three periods, backward steps (10-19).
