//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The INA3221 three-channel shunt and bus voltage monitor: Coludo 2.0's servo currents, one channel a fin servo
//! (doc/plan.md "Coludo 2.0 board"), where the INA226 stays on the single rail that needs fine steps. New in the port
//! (plan B has none); proper validates it before it is soldered (doc/specs/proper.md). Register facts from TI's
//! datasheet (SBOS576) and the Linux hwmon driver (drivers/hwmon/ina3221.c).
//!
//! UNLIKE THE INA226 there is no calibration and no current register: each channel reports its SHUNT VOLTAGE
//! (12 bits and a sign in bits 15:3, 40 uV a step, +/-163.8 mV) and its BUS VOLTAGE (the same layout, 8 mV a step), so
//! a current is the shunt voltage over the shunt: uV / mOhm is mA. On the common module's 0.1 Ohm shunts that is
//! 0.4 mA a step and 1.64 A full scale, room for an MG90S's 0.79 A peak.
//!
//! INTEGER units, as the INA226's: uV, mV and mA, no float. The register pointer does not auto-increment (as on the
//! INA226), so every register is its own pointer write and two-byte read.
//!
//! The re-arm writes [`CONFIGURATION`] again: a general call returns the part to its reset configuration (one
//! sample a conversion, where the fleet averages four).

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::InputPin;
use embedded_hal::i2c::I2c;

use crate::device::{Device, Fault};

/// The default I2C address (A0 to GND; to VS 0x41, to SDA 0x42, to SCL 0x43).
pub const ADDRESS: u8 = 0x40;

/// Configuration register.
pub const REGISTER_CONFIGURATION: u8 = 0x00;

/// Channel 1's shunt voltage register; channel n's is `0x01 + 2 (n - 1)`, its bus voltage the next.
pub const REGISTER_SHUNT_VOLTAGE: u8 = 0x01;

/// Channel 1's critical alert limit (the shunt voltage's format); channel n's is `0x07 + 2 (n - 1)`.
pub const REGISTER_CRITICAL_LIMIT: u8 = 0x07;

/// Mask/Enable register: the alert flags (reading it clears them) and the latch enables.
pub const REGISTER_MASK_ENABLE: u8 = 0x0F;

/// Manufacturer id register.
pub const REGISTER_MANUFACTURER_ID: u8 = 0xFE;

/// Die id register.
pub const REGISTER_DIE_ID: u8 = 0xFF;

/// What the manufacturer id reads: "TI" in ASCII.
pub const MANUFACTURER_ID: u16 = 0x5449;

/// The INA3221's die id (the INA226's is 0x2260: the two share 0x40 and the manufacturer id).
pub const DIE_ID: u16 = 0x3220;

/// The configuration: all three channels, four samples averaged, 1.1 ms shunt and bus conversions, continuous shunt
/// and bus -- the INA226's 0x4327 a channel (~26 ms for the three). Reset is 0x7127, one sample.
pub const CONFIGURATION: u16 = 0x7327;

/// The critical limit's reset value: the top, +163.8 mV.
pub const CRITICAL_LIMIT_TOP: u16 = 0x7FF8;

/// The critical limit's bottom, -163.84 mV: any shunt voltage exceeds it.
const CRITICAL_LIMIT_BOTTOM: u16 = 0x8000;

/// The CRITICAL line test's wait for the forcing limit to be compared, ms: two of [`CONFIGURATION`]'s ~26 ms cycles.
const CRITICAL_SETTLE_MS: u32 = 60;

/// The channels.
pub const CHANNELS: usize = 3;

/// A shunt voltage step, uV.
const SHUNT_UV: i32 = 40;

/// A bus voltage step, mV.
const BUS_MV: i32 = 8;

/// The shunt on the common module, milliohms (0.1 Ohm, R100).
pub const DEFAULT_SHUNT_MOHMS: i32 = 100;

/// One channel's reading.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Channel {
    /// The bus voltage (IN- to GND), mV.
    pub bus_mv: i32,
    /// The shunt voltage (IN+ to IN-), uV; signed.
    pub shunt_uv: i32,
    /// The current, mA: the shunt voltage over the shunt, floored; signed.
    pub current_ma: i32,
}

/// A register's 12 bits and sign, in bits 15:3, as steps.
fn steps(word: u16) -> i32 {
    i32::from((word as i16) >> 3)
}

/// What the register self-test read ([`Ina3221::self_test`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SelfTest {
    /// The manufacturer id.
    pub manufacturer: u16,
    /// The die id.
    pub die: u16,
    /// The configuration as read back.
    pub configuration: u16,
}

impl SelfTest {
    /// What failed, in a few words; empty for a pass.
    pub fn failures(&self) -> Vec<String> {
        let mut failures = Vec::new();
        if self.manufacturer != MANUFACTURER_ID {
            failures.push(format!("maker {:04x}, not ti", self.manufacturer));
        }
        if self.die != DIE_ID {
            failures.push(format!("die {:04x}", self.die));
        }
        if self.configuration != CONFIGURATION {
            failures.push(format!("config reads {:04x}", self.configuration));
        }
        failures
    }
}

/// What the CRITICAL line showed ([`Ina3221::critical_test`]), true for high: idle, forced, released.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CriticalTest {
    /// The line with every limit at its top (high: open drain, idle).
    pub idle: bool,
    /// With channel 1's limit at its bottom (low).
    pub forced: bool,
    /// Its limit at the top again (high).
    pub released: bool,
}

impl CriticalTest {
    /// What failed, in a few words; empty for a pass.
    pub fn failures(&self) -> Vec<String> {
        if !self.idle {
            vec!["critical stuck low".to_string()]
        } else if self.forced {
            vec!["critical never low (wired?)".to_string()]
        } else if !self.released {
            vec!["critical stays low".to_string()]
        } else {
            Vec::new()
        }
    }
}

/// One INA3221 on a bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ina3221 {
    /// The I2C address.
    address: u8,
    /// The shunt on every channel, milliohms.
    shunt_mohms: i32,
}

impl Ina3221 {
    /// A driver for the part at `address` with `shunt_mohms` on every channel; nothing is written until setup.
    pub fn new(address: u8, shunt_mohms: i32) -> Ina3221 {
        Ina3221 { address, shunt_mohms }
    }

    /// The I2C address.
    pub fn address(&self) -> u8 {
        self.address
    }

    /// Read one register's 16 bits: a pointer write, then two bytes, big-endian.
    fn register<Bus: I2c>(&self, bus: &mut Bus, register: u8) -> Result<u16, Fault<Bus::Error>> {
        let mut word = [0u8; 2];
        bus.write_read(self.address, &[register], &mut word)
            .map_err(Fault::Bus)?;
        Ok(u16::from_be_bytes(word))
    }

    /// Write one register's 16 bits, big-endian.
    fn write_register<Bus: I2c>(&self, bus: &mut Bus, register: u8, value: u16) -> Result<(), Bus::Error> {
        let [high, low] = value.to_be_bytes();
        bus.write(self.address, &[register, high, low])
    }

    /// One channel from its two registers.
    pub fn convert(&self, shunt: u16, bus_voltage: u16) -> Channel {
        let shunt_uv = steps(shunt) * SHUNT_UV;
        Channel {
            bus_mv: steps(bus_voltage) * BUS_MV,
            shunt_uv,
            current_ma: shunt_uv.div_euclid(self.shunt_mohms),
        }
    }

    /// Read the three channels: each its shunt voltage, then its bus voltage, six separate reads.
    pub fn read<Bus: I2c>(&self, bus: &mut Bus) -> Result<[Channel; CHANNELS], Fault<Bus::Error>> {
        let mut channels = [Channel::default(); CHANNELS];
        for (index, channel) in channels.iter_mut().enumerate() {
            let register = REGISTER_SHUNT_VOLTAGE + 2 * index as u8;
            let shunt = self.register(bus, register)?;
            *channel = self.convert(shunt, self.register(bus, register + 1)?);
        }
        Ok(channels)
    }

    /// Read the die id; [`Fault::Identity`] when it is not the INA3221's (an INA226 at 0x40 is refused here).
    pub fn identify<Bus: I2c>(&self, bus: &mut Bus) -> Result<(), Fault<Bus::Error>> {
        match self.register(bus, REGISTER_DIE_ID)? {
            DIE_ID => Ok(()),
            read => Err(Fault::Identity { expected: DIE_ID, read }),
        }
    }

    /// The register self-test (proper's validate): the manufacturer and die ids and the configuration read back.
    /// Read-only.
    pub fn self_test<Bus: I2c>(&self, bus: &mut Bus) -> Result<SelfTest, Fault<Bus::Error>> {
        Ok(SelfTest {
            manufacturer: self.register(bus, REGISTER_MANUFACTURER_ID)?,
            die: self.register(bus, REGISTER_DIE_ID)?,
            configuration: self.register(bus, REGISTER_CONFIGURATION)?,
        })
    }

    /// The CRITICAL line test (proper's validate, `critical` the line as the board reads it): the flags read clear
    /// and the line read; channel 1's critical limit at its bottom, which any shunt voltage exceeds with no current
    /// flowing, and after two cycles the line read; the limit at its top again, the flags read clear, the line read.
    /// The limit is back at its top whatever happened.
    ///
    /// Errors: a bus failure, or the line could not be read ([`Fault::Pin`]); the limit is restored all the same.
    pub fn critical_test<Bus: I2c, Line: InputPin>(
        &self,
        bus: &mut Bus,
        delay: &mut dyn DelayNs,
        critical: &mut Line,
    ) -> Result<CriticalTest, Fault<Bus::Error>> {
        let measured = self.run_critical_test(bus, delay, critical);
        let restored = self.write_register(bus, REGISTER_CRITICAL_LIMIT, CRITICAL_LIMIT_TOP);
        let measured = measured?;
        restored.map_err(Fault::Bus)?;
        Ok(measured)
    }

    /// The CRITICAL line test's writes and reads, channel 1's limit left at its top.
    fn run_critical_test<Bus: I2c, Line: InputPin>(
        &self,
        bus: &mut Bus,
        delay: &mut dyn DelayNs,
        critical: &mut Line,
    ) -> Result<CriticalTest, Fault<Bus::Error>> {
        self.register(bus, REGISTER_MASK_ENABLE)?;
        let idle = critical.is_high().map_err(|_| Fault::Pin)?;
        self.write_register(bus, REGISTER_CRITICAL_LIMIT, CRITICAL_LIMIT_BOTTOM)
            .map_err(Fault::Bus)?;
        delay.delay_ms(CRITICAL_SETTLE_MS);
        let forced = critical.is_high().map_err(|_| Fault::Pin)?;
        self.write_register(bus, REGISTER_CRITICAL_LIMIT, CRITICAL_LIMIT_TOP)
            .map_err(Fault::Bus)?;
        delay.delay_ms(CRITICAL_SETTLE_MS);
        self.register(bus, REGISTER_MASK_ENABLE)?;
        let released = critical.is_high().map_err(|_| Fault::Pin)?;
        Ok(CriticalTest { idle, forced, released })
    }
}

impl<Bus: I2c> Device<Bus> for Ina3221 {
    type BusError = Bus::Error;

    /// Verify the die id, then write the configuration.
    fn setup(&mut self, bus: &mut Bus, _delay: &mut dyn DelayNs) -> Result<(), Fault<Bus::Error>> {
        self.identify(bus)?;
        self.write_register(bus, REGISTER_CONFIGURATION, CONFIGURATION)
            .map_err(Fault::Bus)
    }

    /// The configuration again: a general call left the part at its reset one.
    fn rearm(&mut self, bus: &mut Bus, _delay: &mut dyn DelayNs) -> Result<(), Fault<Bus::Error>> {
        self.write_register(bus, REGISTER_CONFIGURATION, CONFIGURATION)
            .map_err(Fault::Bus)
    }
}

#[cfg(test)]
mod tests;
