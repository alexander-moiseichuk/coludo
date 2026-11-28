# TMS-8B — the 2026-12-05 launch's board config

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
