# TMS-8A — 2026-12-05: looped off the rail, into the ground in 3 s

TMS-8A flew the V2 glider with its three fins fixed at neutral and no board: a passive stack whose boost stood for
TMS-8C's ([the launch](../README.md), [models/TMS-8](../../../models/TMS-8/README.md)). It carried the nose logger in
the glider: the ESP32-C6 with the SEN0697, the Rust logger at 800 Hz ([`src/logger`](../../../src/logger/README.md)).

| | |
|---|---|
| glider | 180.8 g, V2, the fins at neutral |
| booster | 135 g without the motor |
| motor | F15 (98.8 g loaded) |
| liftoff | 414.6 g |
| rail | 1.5 m; the thrust axis 7.4° from vertical on the pad |

## The flight: five loops under thrust, 3 s

<p align="center">
  <img src="plots/tumble.svg" width="900" alt="TMS-8A's flight against time from ignition: the nose's angle from vertical swings from near 0 to near 180 degrees five times between 0.5 and 3 s; the height peaks at 8 m (inertial) to 11 m (baro) and returns to the ground at 3 s; the turn rates reach 1200 degrees per second; a last spike at 4.85 s on the ground">
</p>

- **Off the rail at 0.32 s, 12.7 m/s** (1.5 m of travel), and over at once: the nose 10° from vertical at 0.35 s,
  30° at 0.43 s, **horizontal at 0.51 s**, 4.4 m up at 15 m/s.
- **About five loops:** the nose went below horizontal at 0.51, 0.94, 1.48, 2.09 and 2.65 s, turning 713°/s on
  average from the first horizontal to the impact, 1,197°/s at the peak (0.57 s). The first two, to ~1.3 s, turned
  about one axis, the logger's x; after them the stack also rolled, -200 to -500°/s about its own axis, and the
  turn's axis wandered.
- **The motor pushed all through the loops:** the logger's axial reading holds -2 to -3 g from 1 to 2.3 s, the
  F15's 13-15 N plateau on 0.4 kg. The loops' centripetal pull at the logger, ahead of the stack's centre of mass,
  hides the burnout (~2.5 s).
- **Highest 8.0 m** by the strapdown at 1.13 s, 10.8 m by the baro at 1.84 s (the baro inside a turning glider reads
  its flow as well). Fastest 17.6 m/s, at 0.46 s, as it went over.
- **The impact at 2.98 s:** 24.6 g at 6 m/s, 16 m from the pad by the strapdown, the motor just out.
- **On the ground at 4.85 s:** a 12.4 g kick along the stack's axis toward the nose, ~20 ms long, with a +9 Pa step
  inside the glider. By its look this is the ejection charge pushing the glider off the booster, ~2.3 s after the
  burn. On 2026-10-03 TMS-7's F15-4 ejected 5.8 s after its burnout, and an F15-4's nominal delay is 4 s.
  **Open:** which motor and delay flew.
- At rest from 5.07 s; the logger completed the flight 10 s later, as designed.

**The loops' plane:** the logger came to rest with its z axis up. If the glider lay flat, its x axis is the span, and
the first two loops were in pitch, the plane the wing's lift acts in. That is the models' mechanism: in the boost the
wing ahead of the stack's centre of mass acts as a canard.

## Against the model

Every model of the V2 stacks said they loop off the rail ([doc/sims/TMS-8-stl_v2](../../../doc/sims/TMS-8-stl_v2/README.md)).
For 8A as built (`tms8a_v2_neutral`, -2.89 cal) the 6-DoF has:

| | the nose horizontal | highest |
|---|---|---|
| the model, calm air | 0.81 s | 19.6 m |
| the model, 3-6 m/s of wind | 0.55-0.73 s | |
| **flown, 2026-12-05** | **0.51 s** | **8-11 m** |

The loop came as predicted. The real stack turned over sooner, and stayed lower, than in any wind the model flew. If
the day was calm, the model's instability is too mild: a margin below its -2.89 cal, or less pitch damping or inertia
than it takes. The wind on the day would settle it.

## Data

- `logger/`: the last two files of the logger's boot 27, as `src/logger/pull.py` wrote them (CLG3), from -10.4 s to
  14.1 s. Beside them is `events.txt`, with the logger's launch at sensor tick 3,908,830 ms (67 ms after ignition)
  and its completion at 3,923,817 ms. Not kept here: boot 27's first 22 files (the hour before, on the pad) and
  boot 28 (a power-up after the recovery).
- `flight.csv`: `flight.py`'s cut, t = 0 at ignition, from -5 s to 2 s past the rest.
- `plots/tumble.svg`, `plots/tumble.html`: `tumble.py`'s figure.

To reproduce it (flight.py measures a flight by its ejection and its descent, and here it stops with a pointer to
tumble.py):

    python3 src/logger/flight.py launches/20261205/TMS-8A/logger/*.bin -o launches/20261205/TMS-8A/flight.csv \
        --before 5 --after 2
    python3 src/logger/tumble.py launches/20261205/TMS-8A/flight.csv
    ~/.local/share/pipx/venvs/plotly/bin/python src/logger/tumble.py launches/20261205/TMS-8A/flight.csv \
        -o launches/20261205/TMS-8A/plots

**The logger worked as designed:**
- It flagged the launch, protected the flight's 57 sectors and completed the flight 10 s into the rest.
- It was read out over the direct USB port in 52 s on 2026-12-06, every segment whole on the first try.
- Its flash still holds the flight until `clean confirm`.
