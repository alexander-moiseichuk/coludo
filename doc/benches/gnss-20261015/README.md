# GNSS bench 2026-10-15: the Rust stack's first outdoor fix, and the NEO-M8N

The [10-04 bench](../gnss-20261004/README.md) ran the modules on a separate checker. This round ran them on
**TMS-7F with the Rust avionics**, the flight path end to end: the driver, the databoard, the recorder. Two
questions: does the board get a real fix (the 10-03 launch day had none), and is the NEO-M8N (TMS-8's GNSS)
better than the NEO-6M it replaces?

## Setup

* **TMS-7F** on the Rust firmware, its GNSS on `uart:2` (9600 baud power-on rate, rx 23, tx 22), 5 Hz.
* **NEO-6M**: driver `neo6mv2`, NMEA, 5 Hz RMC and 1 Hz GGA (the flight init).
* **NEO-M8N**: driver `neom8n`, UBX: the port raised to 38400, NAV-PVT every solution, NAV-SAT every 10 s
  (doc/specs/avionics-port.md, M16).
* The data is the board's own recording on its card: `gnss_gga.csv` (fix quality, satellites, HDOP, altitude),
  `gnss_sky.csv` (in view, used, the four best C/N0, every ~10 s) and `recorder.log` (the bring-up).
* **Two places, not one.** Both outdoors, but the NEO-M8N runs sat at another spot (the Wi-Fi link held there; at
  the NEO-6M's it dropped), likely partly blocked: HDOP ~4 with a fix. Their numbers are not like for like (see
  [Caveats](#caveats)).

## Results

| session | receiver | antenna | place | time logged | in view (most) | used (most) | best C/N0 | top-4 mean (best) | first fix (uptime) | HDOP (median) |
|---|---|---|---|---|---|---|---|---|---|---|
| 000541 | NEO-6M | BT-580 | outdoors, 1st spot | 1470 s | 15 | 8 | 44 | 42.0 | 360 s, carried out some time after boot | **1.61** |
| 000544-547 | NEO-M8N #1 | BT-580 | bench | — | — | — | — | — | **never: safe boot** | — |
| 000553 | NEO-M8N #2 | BT-580, u.FL not fully seated | outdoors, 2nd spot | 380 s | 16 | **0** | 42 | 36.8 | none | — |
| 000554 | NEO-M8N #2 | the module's own | outdoors, 2nd spot | 582 s | 24 | **0** | 44 | 38.2 | none | — |
| 000555 | NEO-M8N #2 | BT-580, re-seated | outdoors, 2nd spot | 200 s | 20 | 7 | 44 | 41.8 | **115 s** | 4.16 |
| 000556 | NEO-M8N #2 | 5x15 mm chip, ~3 g | outdoors, 2nd spot | 400 s | 17 | **0** | 35 | **27.5** | none | — |

C/N0 in dB-Hz; "top-4 mean (best)" is the best mean of the four strongest satellites over the run. The table is
[`summary.csv`](summary.csv).

## What it found

1. **The Rust stack fixes outdoors.** The NEO-6M got a 3D fix with 4-8 satellites, HDOP 1.6, SBAS-corrected
   (quality 2), its strongest satellite at 36-44 dB-Hz: the first fix of the board's own flight path. Its time to
   first fix is not a measurement here: the board was carried out some time after it booted.
2. **A NEO-M8N can boot into SAFE BOOT and never navigate.** The first M8N answered MON-VER (ROM 2.01 only,
   protocol 15) and acknowledged every configuration frame, yet never sent a solution, nor NMEA at power-up. Its
   MON-HW said `safe boot ON` (the bring-up polls it since `a5ee522`): it runs from ROM and does not navigate (its
   SAFEBOOT_N pin low at power-up, or no valid flash firmware). Swapped. The second M8N (`ADR 4.11` flash
   firmware, protocol 19.10, GPS, GLONASS, Galileo, BeiDou, `safe boot off`, `antenna ok`) took the UBX
   configuration at 38400 and navigates; it found the module at 9600 by listening after a real power cycle, the
   M16 cold path.
3. **A loose u.FL costs a whole antenna class.** The first BT-580 run read 6-8 dB lower than the second (the run's
   median of the four best; 5 dB at the best moment), with the same module and antenna; the operator had felt the
   plug was not seated. Press it until it clicks.
4. **A new module's first fix is slow.** The M8N's first two outdoor runs (16 and 24 satellites in view, up to 44
   dB-Hz) used none in 6 and 10 minutes; after them, re-seated, it fixed 115 s after boot. A factory-cold module has
   no time or almanac; the fixes after the first come faster (an Adafruit GPS can take up to 40 minutes the first
   time, the operator notes).
5. **The 5x15 mm chip antenna (~3 g) was 9-14 dB weaker here** (best satellite 35 against 44, top-4 27.5 against
   41.8 for the BT-580) and never fixed. On the 10-04 bench, under open sky, a 15x5 mm antenna read 42-43.5 dB-Hz
   and fixed both modules in 37.5 s from cold; but the BT-580 lost little to this spot (41.8 here, 42.0-45.0 then),
   so the spot alone does not explain the chip's gap.
6. **`inspect gnss` showed a 3D fix with no altitude.** The board had them (all 403 of the NEO-6M's fix rows carry
   an altitude); inspect read the GNSS against the barometers' 200 ms window, which a 1 Hz GGA meets a fifth of the
   time. Fixed (`774c8e0`): each GNSS reading within the GNSS's own timeout.
7. **The GNSS elevation backup is coarse.** The NEO-6M's ground latched on its first altitude, a 4-satellite HDOP
   4.5 fix, and the still board then wandered 16 -> 28 -> 1 m over 7 minutes (30 s medians; single readings spread
   wider): as a backup elevation it read +10 to -17 m. On the phase 7 list: latch the ground only on a good fix,
   and never land on it alone.

**The operator's choice for TMS-8:** the NEO-M8N with the **BT-580** antenna, lighter than the module's own and as
strong (launches/20261205/TMS-8/README.md). The taster runs a NEO-6M again, for diversity.

## Caveats

* The two receivers sat at two spots, and the M8N's fix was 103 s old against the NEO-6M's 402 s (the NEO-6M's
  first minute read HDOP ~3): the HDOP (1.6 against ~4.2) and the altitude spread compare the places and the fixes'
  age as much as the receivers.
* The M8N's fix came after ~16 minutes of earlier outdoor runs on the same module (and its first power-up, 000550,
  indoors before them): a warm-ish start, against the NEO-6M's cold one.
* One run each, and the antenna swaps power-cycled the board between them.

## Next

The open-sky run that decides the numbers for TMS-8: the M8N with the BT-580 (the u.FL clicked in), ~10 minutes
still where the NEO-6M sat, from a cold power-up: the time to first fix, the satellites, the HDOP and the altitude
spread. And the 5x15 mm chip under the same sky, since 3 g is worth keeping if it fixes there.

## Files

* [`summary.csv`](summary.csv): the table, ';'-separated, one row per run.
* The sessions stay on 7F's card and local: their `gnss.csv` holds the position at metre precision (the bench is at
  the operator's home), so no raw file is published. This README and `summary.csv` carry no position.
