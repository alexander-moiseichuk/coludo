//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The test I2C bus (doc/specs/proper.md "Buses", P4): the shared bus layer's port 0 (src/avionics/buses, the flight
//! firmware's own rules) on wire 4 (SDA, D10) and wire 5 (SCL, D9), the C6's pull-ups off (the board's 2.2 kOhm
//! carry the lines). It is made at its first use while the bus is `i2c`, and made again after any release (a bus
//! change or an ALERT floated its pads under it).
//!
//! The probe: the lines (a low one gets the 9-clock clear and is reported), two scans at 100 kHz, the read-only id
//! reads of crates/proper_ui::probe for every address that answered both.

use buses::i2c::I2cPort;
use esp_idf_svc::hal::delay::Delay;
use esp_idf_svc::sys;
use proper_ui::probe::{Report, both, identify};

use crate::wires;

/// The HP I2C controller.
const PORT: u8 = 0;

/// SDA: wire 4.
const SDA: u8 = 18;

/// SCL: wire 5.
const SCL: u8 = 20;

/// The probe's clock, Hz.
pub const PROBE_HZ: u32 = 100_000;

/// The test port and the release it was made after.
pub struct TestBus {
    /// The port and [`wires::releases`] when it was made.
    port: Option<(I2cPort, u32)>,
    /// The clock the port runs at (`i2c speed`), Hz.
    clock_hz: u32,
}

impl Default for TestBus {
    fn default() -> TestBus {
        TestBus::new()
    }
}

impl TestBus {
    /// No port yet.
    pub fn new() -> TestBus {
        TestBus {
            port: None,
            clock_hz: PROBE_HZ,
        }
    }

    /// The port, made on first use or again after a release.
    ///
    /// Errors: the driver refused the port.
    pub fn port(&mut self) -> Result<&mut I2cPort, String> {
        let releases = wires::releases();
        if let Some((_, made)) = &self.port
            && *made != releases
            && let Some((stale, _)) = self.port.take()
        {
            stale.delete();
        }
        if self.port.is_none() {
            let port = I2cPort::create(PORT, SDA, SCL, self.clock_hz, false)
                .map_err(|error| format!("the test port: {error}"))?;
            self.port = Some((port, releases));
        }
        match &mut self.port {
            Some((port, _)) => Ok(port),
            None => Err("the test port is gone".into()),
        }
    }

    /// The clock for the transfers after (100 kHz .. 1 MHz).
    ///
    /// Errors: the handles could not be made at it.
    pub fn speed(&mut self, clock_hz: u32) -> Result<(), String> {
        self.clock_hz = clock_hz;
        self.port()?
            .configure(clock_hz)
            .map_err(|error| format!("{clock_hz} Hz: {error}"))
    }

    /// The lines' levels: SDA, SCL.
    fn lines() -> (bool, bool) {
        // SAFETY: plain level reads of the test wires' pads (the port's open-drain keeps their inputs on).
        unsafe {
            (
                sys::gpio_get_level(i32::from(SDA)) == 1,
                sys::gpio_get_level(i32::from(SCL)) == 1,
            )
        }
    }

    /// One scan: the addresses that answered.
    ///
    /// Errors: the bus failed four probes in a row (stuck or shorted).
    pub fn scan(&mut self) -> Result<Vec<u8>, String> {
        let addresses = self
            .port()?
            .scan()
            .map_err(|error| format!("the scan stopped: {error}"))?;
        Ok(addresses.iter().collect())
    }

    /// The probe: the lines, two scans, each address that answered both identified.
    ///
    /// Errors: the port could not be made, or a scan stopped.
    pub fn probe(&mut self) -> Result<Report, String> {
        let port = self.port()?;
        let mut report = Report::default();
        let (sda, scl) = TestBus::lines();
        if !(sda && scl) {
            report.cleared = true;
            let _ = port.clear();
        }
        (report.sda_high, report.scl_high) = TestBus::lines();
        if !(report.sda_high && report.scl_high) {
            return Ok(report);
        }
        let first = self.scan()?;
        let second = self.scan()?;
        report.found = both(&first, &second);
        report.ghosts = first
            .iter()
            .chain(&second)
            .copied()
            .filter(|address| !report.found.contains(address))
            .collect();
        report.ghosts.sort_unstable();
        report.ghosts.dedup();
        let port = self.port()?;
        let mut delay = Delay::new_default();
        report.identities = report
            .found
            .iter()
            .map(|address| identify(port, &mut delay, *address))
            .collect();
        Ok(report)
    }
}
