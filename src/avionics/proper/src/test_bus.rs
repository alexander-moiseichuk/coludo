//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The test I2C bus (doc/specs/proper.md "Buses", P4): the shared bus layer's port 0 (src/avionics/buses, the flight
//! firmware's own rules) on wire 4 (SDA, D10) and wire 5 (SCL, D9), the C6's pull-ups off (the board's 2.2 kOhm
//! carry the lines). It is made at its first use while the bus is `i2c`, and made again after any release (a bus
//! change or an ALERT floated its pads under it).
//!
//! The probe: the lines (a low one gets the 9-clock clear and is reported), two scans at 100 kHz, the read-only id
//! reads of crates/proper_ui::probe for every address that answered both. The straps: SDO (wire 6) driven low, then
//! high, two scans at each, then floating: the parts read the strap at every transaction (an LSM6DSO32 moved between
//! 0x6A and 0x6B with no replug), so nothing is unplugged. validate and tune (P5): a part on its
//! flight driver (crates/proper_ui::validate), at the fleet's clock or up the ladder, each a retune of the port (so a
//! wedge cure drops back to the port's own clock), the port's own clock again after.

use buses::i2c::I2cPort;
use esp_idf_svc::hal::delay::Delay;
use esp_idf_svc::sys;
use proper_ui::probe::{Report, both, identify};
use proper_ui::validate::{self, Part, Step, Validation, Verdict};

use crate::pins::{Pull, drive_pad, float_pad};
use crate::wires;

/// SDO: wire 6, the dual-mode parts' address strap.
const SDO: i32 = 19;

/// The straps' two scans: the addresses with SDO low, then with it high.
pub type Straps = (Vec<u8>, Vec<u8>);

/// The wait after SDO changes level, before its scans (the pad and the part's input settle in microseconds).
const STRAP_SETTLE: std::time::Duration = std::time::Duration::from_millis(2);

/// The I2C controller's SCL output in the C6's GPIO matrix (gpio_sig_map.h `I2CEXT0_SCL_OUT_IDX`).
const SCL_OUT_SIGNAL: u32 = 45;

/// How long the clock's reception may wait for the round it watches, ms.
const CLOCK_WAIT_MS: u32 = 50;

/// The HP I2C controller.
const PORT: u8 = 0;

/// SDA: wire 4.
const SDA: u8 = 18;

/// SCL: wire 5.
const SCL: u8 = 20;

/// The probe's clock, Hz.
pub const PROBE_HZ: u32 = 100_000;

/// The microsecond clock the drivers judge freshness by.
fn now_us() -> u64 {
    // SAFETY: a plain read of IDF's microsecond timer.
    unsafe { sys::esp_timer_get_time() as u64 }
}

/// What a tune found.
pub struct Tuned {
    /// The verdict.
    pub verdict: Verdict,
    /// Why, in a few words.
    pub reason: String,
    /// The result page's lines.
    pub lines: Vec<String>,
    /// The steps as they ran.
    pub steps: Vec<Step>,
}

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

    /// SDO (wire 6) driven to `level`, or floating (None).
    ///
    /// Errors: IDF refused the pad.
    pub fn strap(&mut self, level: Option<bool>) -> Result<(), String> {
        match level {
            Some(level) => drive_pad(SDO, level),
            None => float_pad(SDO, Pull::None),
        }
    }

    /// The addresses that answered two scans.
    ///
    /// Errors: a scan stopped.
    pub fn scan_twice(&mut self) -> Result<Vec<u8>, String> {
        let first = self.scan()?;
        let second = self.scan()?;
        Ok(both(&first, &second))
    }

    /// The straps: SDO driven low, two scans, driven high, two scans, then floating; the addresses at each level.
    ///
    /// Errors: IDF refused the pad, or a scan stopped (SDO floats either way).
    pub fn straps(&mut self) -> Result<Straps, String> {
        let scanned = self.strap_scans();
        let floated = self.strap(None);
        let scanned = scanned?;
        floated?;
        Ok(scanned)
    }

    /// The straps' scans, SDO left driven high.
    fn strap_scans(&mut self) -> Result<Straps, String> {
        let mut found = Vec::with_capacity(2);
        for level in [false, true] {
            self.strap(Some(level))?;
            std::thread::sleep(STRAP_SETTLE);
            found.push(self.scan_twice()?);
        }
        let high = found.pop().unwrap_or_default();
        let low = found.pop().unwrap_or_default();
        Ok((low, high))
    }

    /// validate on the part `name` at `address`: its flight driver's setup, self-test and reads at the part's fleet
    /// clock.
    ///
    /// Errors: no driver for the part here, the port could not be made, or not run at that clock.
    pub fn validate(&mut self, name: &str, address: u8) -> Result<Validation, String> {
        let mut part = Part::new(name, address).ok_or(format!("no driver for {name} here"))?;
        let own_hz = self.clock_hz;
        let port = self.port()?;
        let fleet_hz = part.fleet_hz();
        port.retune(fleet_hz)
            .map_err(|error| format!("{fleet_hz} Hz: {error}"))?;
        let validation = validate::validate(&mut part, port, &mut Delay::new_default(), &mut now_us, validate::READS);
        let _ = port.retune(own_hz);
        Ok(validation)
    }

    /// tune on the part `name` at `address`: its flight driver's setup at the port's own clock, then
    /// [`validate::ROUNDS`] rounds at each of `steps` (Hz), the wedges the bus layer cured in each counted, and one
    /// more round with an RMT receiver on SCL: the clock the step really ran (the C6 stretches each high by the
    /// line's rise time, so it runs slower than asked).
    ///
    /// Errors: no driver for the part here, the port could not be made, or a step's clock not set.
    pub fn tune(&mut self, name: &str, address: u8, steps: &[u32]) -> Result<Tuned, String> {
        let mut part = Part::new(name, address).ok_or(format!("no driver for {name} here"))?;
        let own_hz = self.clock_hz;
        let port = self.port()?;
        if let Err(fault) = part.setup(port, &mut Delay::new_default()) {
            let reason = format!("setup: {fault}");
            return Ok(Tuned {
                verdict: Verdict::Reject,
                lines: vec![Verdict::Reject.word().into(), reason.clone()],
                reason,
                steps: Vec::new(),
            });
        }
        let mut ran = Vec::with_capacity(steps.len());
        for &clock_hz in steps {
            let port = self.port()?;
            if let Err(error) = port.retune(clock_hz) {
                let _ = port.retune(own_hz);
                return Err(format!("{clock_hz} Hz: {error}"));
            }
            let before = port.figures().wedges;
            let tally = validate::step(&mut part, port, &mut now_us, validate::ROUNDS);
            let wedges = port.figures().wedges - before;
            let measured_hz = self.measure_clock(&mut part);
            ran.push(Step {
                clock_hz,
                tally,
                wedges,
                measured_hz,
            });
        }
        let _ = self.port()?.retune(own_hz);
        let (verdict, reason, lines) = validate::tune_report(&ran, part.fleet_hz());
        Ok(Tuned {
            verdict,
            reason,
            lines,
            steps: ran,
        })
    }

    /// The clock one round of `part`'s reads runs at, at the port's present clock: an RMT receiver on SCL around the
    /// round, then the port made again (the receiver's teardown resets the pad); None when nothing usable came.
    fn measure_clock(&mut self, part: &mut Part) -> Option<u32> {
        let speed_hz = self.port.as_ref().map(|(port, _)| port.figures().speed_hz)?;
        let levels = {
            let (port, _) = self.port.as_mut()?;
            crate::pins::receive_around(i32::from(SCL), SCL_OUT_SIGNAL, CLOCK_WAIT_MS, || {
                validate::step(part, port, &mut now_us, 1);
            })
        };
        if let Some((port, _)) = self.port.take() {
            port.delete();
        }
        if let Ok(port) = self.port() {
            let _ = port.retune(speed_hz);
        }
        proper_ui::pins::clock_hz(&levels.ok()?, 12.5).map(|hz| hz as u32)
    }

    /// The parts `targets` on their flight drivers, set up for the live view (one that fails its setup is left out).
    ///
    /// Errors: the port could not be made.
    pub fn live_parts(&mut self, targets: &[(&'static str, u8)]) -> Result<Vec<Part>, String> {
        let port = self.port()?;
        let mut delay = Delay::new_default();
        Ok(targets
            .iter()
            .filter_map(|(name, address)| Part::new(name, *address))
            .filter_map(|mut part| part.setup(port, &mut delay).is_ok().then_some(part))
            .collect())
    }

    /// One live read of each part: their lines, one after the other.
    ///
    /// Errors: the port could not be made.
    pub fn live(&mut self, parts: &mut [Part]) -> Result<Vec<String>, String> {
        let port = self.port()?;
        Ok(parts.iter_mut().flat_map(|part| part.live(port, now_us())).collect())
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
