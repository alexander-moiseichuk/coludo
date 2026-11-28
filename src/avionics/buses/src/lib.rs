//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The bus layer the flight firmware and proper share (doc/specs/proper.md "Software"), so a part meets the same rules
//! on the bench as in flight: the I2C ports on IDF's `i2c_master` driver with plan B's wedge rule and the drivers'
//! error mapping, and SPI2 on `spi_master` with plan B's first-use discard. ESP-IDF only: a workspace member outside
//! `default-members`, built as the firmware's and proper's dependency on their targets.

pub mod i2c;
pub mod spi;
