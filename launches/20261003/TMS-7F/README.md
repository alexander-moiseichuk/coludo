# TMS-7F — the first v1.1 airframe

Main board **v1.1**: the SEN0697 replaces the SEN0253, so this is the first airframe where the board
fuses its own attitude and carries a magnetometer. Built 2026-09-20 with the last LSM6DSO32 in stock
and the VL53L1X laser moved across from the taster; since 2026-10-11 it carries a VL53L4CX instead.

It did not fly on 2026-10-03: it was not assembled in time. It now runs the Rust avionics
([`doc/specs/avionics-port.md`](../../../doc/specs/avionics-port.md)), so the plan B bring-up below is history.
`tms7f.config` changed after the launch day: since 2026-10-05 its GNSS entry is a NEO-6M (`neo6mv2`) at 5 Hz.

| | |
|---|---|
| board | **main board v1.1** — detected at boot, no config edit |
| attitude | **SEN0697** = BMI323 `0x69` + BMP581 `0x47` + **BMM350 `0x15`** |
| 6-DoF | LSM6DSO32 on `spi:1` — still the primary `accel`; the BMI323 is the SECOND gyro source |
| laser | **VL53L4CX** (`0x29`) since 2026-10-11 (4 spots, 4–6 m); the `tms7f.config` here still enables the VL53L1X entry it flew the bench with. The Rust driver runs it in the L4CD ULD mode: ~0.6 m measured on 7F; the full range needs ST's VL53LX driver |
| config | [`tms7f.config`](tms7f.config) — passive (`flight` off), `fins.concurrency` **1** |
| status | **did not fly 2026-10-03** (not assembled in time); **booted on the bench 2026-09-20** — clean boot, `degraded` shows `needs-calibration` alone; the BMM350 calibration and a servo check on a known supply are outstanding (below) |

## What v1.1 changes

`layout` recognises the board at boot and applies all of it — nothing is hand-edited per board:

* `imu_bmi323`, `mag_bmm350`, `baro_bmp581` **enabled**; `imu_bno055`, `baro_bmp280`, `accel_adxl375`
  **disabled**. One firmware, three revisions.
* Bus map as v1.0: ICP-10111, pitot and both laser entries on `i2c:1` at 100 kHz, INA226 on `i2c:0`.

Redundancy moves in both directions, and it is the real difference between this airframe and 7E:

| channel | v1.0 | **v1.1** |
|---|---|---|
| `attitude` | BNO055 p0 + the board's filter p1 | **the filter ALONE — no p0 provider** |
| `rate` | 1 source | **2** (LSM6DSO32 + BMI323) |
| `mag` | none | **BMM350** |

**`attitude` is single-source here.** If the complementary filter misbehaves there is nothing behind
it, where a v1.0 board still had the BNO055. No round has yet flown the filter as the sole attitude
source with a healthy GNSS — see the open item in
[TMS-7-board_v1.1_sen0697](../../../doc/sims/TMS-7-board_v1.1_sen0697/).

## The two AGL thresholds are deliberately NOT what the defaults say

Both are set from what the fitted laser actually does, not from its spec sheet.

**`land_agl_m` stays at 5.0** — the default, kept on purpose. The measured VL53L1X ceiling is **2.07 m
indoors** (ambient 26, pale targets, no sun), which is the lucky case rather than the safe one. This
threshold gates BOTH sources — laser first, barometric elevation as fallback — so lowering it to a
laser-reachable 2 m would also drop the BARO trigger to 2 m, and baro is what will actually fire. That
trades a reliable path for a lucky one: same precision, ~1 s less of LANDING stage at a 2–3 m/s sink.

**`final_approach_agl` is 0 — OFF.** That gate has NO fallback (`agl_source is not None`), so the
laser's acquisition range is the de facto threshold: with a part that acquires below ~2 m, configuring
4 m or 8 m gives identical behaviour, namely engaging ~0.5–0.7 s before touchdown. What it does on
engaging is track the strip centreline with `land_bank_gain` 3.0 up to `land_bank_limit` 45°. A
guidance mode that switches on that late and commands bank is worse than one that never switches.

So **the laser contributes to no control decision on this airframe.** It still records AGL telemetry
for the last metre or two, which is worth having for post-flight analysis of the flare.

Revisit both when the VL53L4CX arrives AND has been measured against open ground in sunlight — not
before. If the laser is to matter, the change that buys it is giving the final-approach gate the same
elevation fallback the landing trigger has; that alters flight behaviour and wants a HITL round.

## Bring-up sequence (the one that worked for 7E)

```
tools/deploy.sh
mpremote connect $PORT run src/glider/test/diag_devices.py     # 21+ devices, fin probe moves fins
(cd src/glider/test && make test)                              # expect 63/63; subshell keeps the repo root
mpremote connect $PORT cp launches/20261003/TMS-7F/tms7f.config :board.config && mpremote reset
```

### The BMI323 runs on its interrupt (GPIO4, wired 2026-09-23)

`int_pin` is `accel_int1` (GPIO4) for `imu_bmi323`. The SEN0697 was first wired on the BNO055's pattern
-- power and I²C only -- and ran POLLED at `period_ms` 10; GPIO4 was hand-wired to the BMI323's INT1 on
2026-09-23. Verified live over CC after the config change: `interrupt_silent: False` and `irq_runs` 1-2 on
every sample (0 would be the timeout fallback). Polling was never a degraded mode -- the interrupt buys
CPU headroom and tighter sample timing -- so if the wire ever fails, the driver says `INT1 silent` and
falls back to polling by itself.

### GNSS module replaced (2026-09-23)

The first ATGM336H went silent: its TX (U2 pin 3, GPIO23) measured **shorted to GND** -- the line sat low
even against the ESP32's pull-up, so no NMEA reached the driver at any baud, and a power cycle did not
help. The module was dead; a replacement on flying wires passed `probe gnss` at once (NMEA flowing, HDOP
reported), and again once soldered to the pads (`verify`: every device up, only the unplugged servos failing).

Then, unique to this airframe: **calibrate the BMM350** over CC (`calibrate mag_bmm350`) — power-cycle it
in the clear first and keep it level from boot (the evidence is every sample since boot), then a LEVEL
full circle, twice round. The code is written and tested but has never met a real magnetic field; it refuses
a partial turn on purpose. `fins.concurrency` is 1, which does NOT stagger the boot centring (it gates
`servo.move()` only). `tms7f.config` enables all three servos, as the flight needs them holding the fins
neutral -- so do not boot this config on a current-limited bench supply until the servos have drawn
current on a known one; for bench work there, disable them in a bench copy of the config.
