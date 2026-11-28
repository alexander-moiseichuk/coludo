//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The nose logger's logic (doc/specs/logger.md), everything that needs no hardware, so the host tests run it: the
//! firmware (src/avionics/logger, an ESP32-C6 + SEN0697) only moves bytes between the sensors, the flash, the console
//! and the radio.
//!
//! - [`codec`]: one frame as a tagged, delta-coded record, and back;
//! - [`sector`]: the 4 KiB sector's header (with its keyframe) and its CRC-checked chunks;
//! - [`store`]: the `log` partition as a log of sectors over flash_ring's NOR [`flash_ring::Flash`]: the scan, the
//!   writer, the eraser's reserve, and the flights it never erases;
//! - [`activity`]: what is going on (still or moving, the 160 ms pre-roll, the launch, the flight complete);
//! - [`position`]: the strapdown from the pad to the ejection, the barometric apogee and the descent;
//! - [`pipeline`]: [`pipeline::Logger`], which runs every frame through those and stores what is worth it;
//! - [`export`]: a sector as the old CLG3 records in text, the rows `src/logger/pull.py` turns back into `.bin`;
//! - [`page`]: the beacon's page.

pub mod activity;
pub mod codec;
pub mod export;
pub mod page;
pub mod pipeline;
pub mod position;
pub mod sector;
pub mod store;

/// The BMI323's frame period at 800 Hz, microseconds: the logger's clock (frame `n` of a boot is `n` periods after
/// its frame 0). Why 800 Hz: doc/specs/logger.md "Rates".
pub const PERIOD_US: u32 = 1250;

/// Accel counts per g at +-16 g.
pub const COUNTS_PER_G: f32 = 2048.0;

/// Gyro counts per degree per second at +-2000 dps.
pub const COUNTS_PER_DPS: f32 = 16.384;

/// BMP581 pressure counts per pascal.
pub const PRESSURE_COUNTS_PER_PASCAL: f32 = 64.0;

/// BMP581 temperature counts per degree Celsius (24-bit two's complement).
pub const TEMPERATURE_COUNTS_PER_DEGREE: f32 = 65536.0;

/// Standard gravity, m/s^2 (flight.py's and decode.py's).
pub const GRAVITY: f32 = 9.806_65;

/// One BMI323 FIFO frame, raw counts: accel x, y, z, then gyro x, y, z (the part's own axes, as the old logger kept
/// them: the host's tools take the mounting from the data).
pub type Imu = [i16; 6];

/// One frame as the logger handles it: its index on the boot's sensor clock, the IMU's counts, and the barometer's
/// pressure and temperature as they stood at that frame (raw BMP581 counts; 0 = no reading yet).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Sample {
    /// The frame's index: frame 1 is the boot's first.
    pub frame: u32,
    /// The IMU's counts.
    pub imu: Imu,
    /// The pressure, raw (x64 Pa), the newest at this frame.
    pub pressure: i32,
    /// The temperature, raw (x65536 C, 24-bit two's complement as the part sends it), the newest at this frame.
    pub temperature: i32,
}

/// The temperature in degrees Celsius from its raw 24-bit two's complement counts.
pub fn celsius(raw: i32) -> f32 {
    let signed = if raw & 0x80_0000 != 0 { raw - (1 << 24) } else { raw };
    signed as f32 / TEMPERATURE_COUNTS_PER_DEGREE
}

/// The height in metres of `pascal` above `reference` (decode.py's `altitude`): hypsometric with the mean of the two
/// measured temperatures, since a hot pad reads ~5 % low on the standard atmosphere's 15 C.
pub fn altitude(pascal: f32, reference: f32, celsius: f32, reference_celsius: f32) -> f32 {
    /// Dry air's gas constant, J/(kg K).
    const R_AIR: f32 = 287.05;
    let kelvin = (celsius + reference_celsius) / 2.0 + 273.15;
    R_AIR * kelvin / GRAVITY * (reference / pascal).ln()
}

#[cfg(test)]
mod tests {
    use super::{altitude, celsius};

    #[test]
    fn temperatures_read_as_decode_py_reads_them() {
        assert_eq!(celsius(0x18_0000), 24.0);
        assert_eq!(celsius(0xFF_0000), -1.0);
        // negative: a raw zero is zero degrees, not "no reading" (pressure 0 is the no-reading marker)
        assert_eq!(celsius(0), 0.0);
    }

    #[test]
    fn heights_follow_the_hypsometric_rule() {
        // 101325 -> 100125 Pa at 15 C is ~101 m
        let height = altitude(100_125.0, 101_325.0, 15.0, 15.0);
        assert!((height - 100.6).abs() < 0.5, "{height}");
        assert_eq!(altitude(101_325.0, 101_325.0, 15.0, 15.0), 0.0);
        // negative: below the reference is negative
        assert!(altitude(102_000.0, 101_325.0, 15.0, 15.0) < 0.0);
    }
}
