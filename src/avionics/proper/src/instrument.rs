//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The instrument bus (doc/specs/proper.md "Buses"): the C6's low-power I2C on its fixed pads, MTCK (GPIO6, SDA) and
//! MTDO (GPIO7, SCL), at 400 kHz. It carries proper's own display (0x3C) and INA226 (0x40), never a part. On IDF's
//! `i2c_master` driver, as the flight firmware's buses are (the legacy driver linked beside it aborts at boot), clocked
//! from XTAL_D2: an exact 20 MHz, where the LP domain's default RC clock is uncalibrated.
//!
//! Each part gets its own [`Device`], an `embedded_hal::i2c::I2c` with the shapes the INA226 driver and the SH1107
//! use (a write, a read, a write then a read), owned by the thread that talks to it. The test buses (P4 on) take the
//! flight firmware's bus layer instead, with its wedge rule.

use embedded_hal::i2c::{ErrorKind, ErrorType, NoAcknowledgeSource, Operation};
use esp_idf_svc::sys;

/// The SDA pad: MTCK.
const SDA: i32 = 6;

/// The SCL pad: MTDO.
const SCL: i32 = 7;

/// The clock, Hz.
const CLOCK_HZ: u32 = 400_000;

/// A transfer's timeout, ms.
const TIMEOUT_MS: i32 = 50;

/// An instrument-bus transfer that failed: IDF's answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BusError(pub sys::esp_err_t);

impl core::fmt::Display for BusError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self.0 {
            sys::ESP_ERR_INVALID_STATE => formatter.write_str("not acknowledged"),
            sys::ESP_ERR_TIMEOUT => formatter.write_str("timed out"),
            code => write!(formatter, "driver error {code:#x}"),
        }
    }
}

impl embedded_hal::i2c::Error for BusError {
    fn kind(&self) -> ErrorKind {
        if self.0 == sys::ESP_ERR_INVALID_STATE {
            ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown)
        } else {
            ErrorKind::Other
        }
    }
}

/// The instrument bus.
pub struct Instrument {
    /// The LP I2C bus.
    bus: sys::i2c_master_bus_handle_t,
}

impl Instrument {
    /// Creates the bus on the LP I2C controller.
    ///
    /// Errors: the driver refused it (the pads taken, no memory).
    pub fn create() -> anyhow::Result<Instrument> {
        let mut config = sys::i2c_master_bus_config_t {
            i2c_port: sys::i2c_port_t_LP_I2C_NUM_0 as sys::i2c_port_num_t,
            sda_io_num: SDA,
            scl_io_num: SCL,
            glitch_ignore_cnt: 7,
            ..Default::default()
        };
        config.__bindgen_anon_1.lp_source_clk = sys::soc_periph_lp_i2c_clk_src_t_LP_I2C_SCLK_XTAL_D2;
        // the modules carry their own pull-ups; the pads' add to them
        config.flags.set_enable_internal_pullup(1);
        let mut bus: sys::i2c_master_bus_handle_t = core::ptr::null_mut();
        // SAFETY: a filled config and a live output; the bus lives for the program.
        sys::esp!(unsafe { sys::i2c_new_master_bus(&config, &mut bus) })?;
        Ok(Instrument { bus })
    }

    /// The part at `address` on the bus, for one thread: the driver takes its bus lock per transfer, so the display
    /// (the UI loop) and the INA226 (the power thread) share the bus with no lock of ours.
    ///
    /// Errors: the driver refused the handle.
    pub fn device(&self, address: u8) -> anyhow::Result<Device> {
        let config = sys::i2c_device_config_t {
            dev_addr_length: sys::i2c_addr_bit_len_t_I2C_ADDR_BIT_LEN_7,
            device_address: u16::from(address),
            scl_speed_hz: CLOCK_HZ,
            ..Default::default()
        };
        let mut handle: sys::i2c_master_dev_handle_t = core::ptr::null_mut();
        // SAFETY: a filled config and a live output on the program's bus; the handle lives for the program.
        sys::esp!(unsafe { sys::i2c_master_bus_add_device(self.bus, &config, &mut handle) })?;
        Ok(Device { address, handle })
    }
}

/// One part on the instrument bus.
pub struct Device {
    /// Its address.
    address: u8,
    /// Its driver handle.
    handle: sys::i2c_master_dev_handle_t,
}

// SAFETY: IDF's handle is usable from any task; one thread owns each device.
unsafe impl Send for Device {}

impl ErrorType for Device {
    type Error = BusError;
}

impl embedded_hal::i2c::I2c for Device {
    /// A write, a read, or a write then a read to this device's address; any other shape or address answers
    /// `ESP_ERR_NOT_SUPPORTED`.
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), BusError> {
        if address != self.address {
            return Err(BusError(sys::ESP_ERR_NOT_SUPPORTED));
        }
        let device = self.handle;
        let code = match operations {
            // SAFETY (each): a live handle and buffers valid for the call.
            [Operation::Write(bytes)] => unsafe {
                sys::i2c_master_transmit(device, bytes.as_ptr(), bytes.len(), TIMEOUT_MS)
            },
            [Operation::Read(bytes)] => unsafe {
                sys::i2c_master_receive(device, bytes.as_mut_ptr(), bytes.len(), TIMEOUT_MS)
            },
            [Operation::Write(written), Operation::Read(read)] => unsafe {
                sys::i2c_master_transmit_receive(
                    device,
                    written.as_ptr(),
                    written.len(),
                    read.as_mut_ptr(),
                    read.len(),
                    TIMEOUT_MS,
                )
            },
            _ => sys::ESP_ERR_NOT_SUPPORTED,
        };
        if code == sys::ESP_OK {
            Ok(())
        } else {
            Err(BusError(code))
        }
    }
}
