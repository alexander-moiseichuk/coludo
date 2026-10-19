//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The buses the parts hang off (doc/specs/avionics-port.md M5): the I2C ports, each created by its owner thread on
//! core 1 (crate::owner in the binary), and SPI2, the IMU bus (M6's control thread owns it).

pub mod spi;

/// The I2C ports: the bus layer shared with proper (src/avionics/buses), and port 0's bus published for the camera.
pub mod i2c {
    use std::sync::atomic::{AtomicUsize, Ordering};

    pub use ::buses::i2c::*;
    use esp_idf_svc::sys;

    /// Port 0's bus handle once its owner created it, as a plain number so it can live in a static (0 = not yet).
    static PORT0: AtomicUsize = AtomicUsize::new(0);

    /// Publishes port 0's bus for the camera's SCCB (crate::owner, right after the port is created).
    pub fn publish_port0(bus: sys::i2c_master_bus_handle_t) {
        PORT0.store(bus as usize, Ordering::Release);
    }

    /// Port 0's master bus, for the camera's SCCB (crate::video): created by port 0's owner at boot, never here.
    ///
    /// Errors: the owner has not created it (yet).
    pub fn port0() -> anyhow::Result<sys::i2c_master_bus_handle_t> {
        match PORT0.load(Ordering::Acquire) {
            0 => anyhow::bail!("i2c port 0 is not created: its owner thread has not run"),
            handle => Ok(handle as sys::i2c_master_bus_handle_t),
        }
    }
}
