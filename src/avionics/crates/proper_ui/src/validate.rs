//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! validate and tune (doc/specs/proper.md "validate", "tune") over any `embedded_hal::i2c::I2c`, so the mock bus
//! checks every step here and the board runs the same code on its test port. A part runs on its flight driver
//! (`crates/drivers`) through the calls the firmware's part layer makes (`crates/parts`): the driver's setup, its
//! self-test, then its reads at the fleet's period, each judged by the driver's own verdict. tune runs the driver's
//! identity read and its read back to back at each clock step and counts what went wrong.
//!
//! - **The verdicts are the driver's**: a BMP280 read is fresh, unchanged, stale, torn or implausible as
//!   `drivers::bmp280::Outcome` says; a BNO055 read is live, starting or stalled as `drivers::bno055::Fusion` says.
//!   proper only counts them, so a part that passes here passes the code that flies it.
//! - **The limits start conservative** (the spec: they move with data): a fault in more than 1 read of 100 rejects,
//!   any fault is marginal, and torn pairs past 1 in 10 are marginal. A torn pair is mostly a conversion landing
//!   between the two bursts: the firmware measured 1 in 80 at its 10 ms tick, and tune's back-to-back pairs at 100 kHz
//!   (2 ms of the BMP280's 12 ms conversion) tear 1 in 20 on a healthy part.

use drivers::bmp280::{self, Bmp280};
use drivers::bno055::{self, Bno055};
use drivers::device::Device;
use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

/// The parts validate and tune run, by the probe's names.
pub const PARTS: [&str; 2] = ["bmp280", "bno055"];

/// The clock steps tune climbs, Hz (the spec's I2C ladder).
pub const STEPS_HZ: [u32; 6] = [100_000, 200_000, 400_000, 600_000, 800_000, 1_000_000];

/// The rounds of a tune step: each an identity read and a driver read (about 1000 transactions on a BMP280).
pub const ROUNDS: u32 = 400;

/// The reads of a validate.
pub const READS: u32 = 200;

/// The verdict names that are faults: the bus failed, the part answered as another, a pair agreed out of range, the
/// part stopped converting, the fusion froze.
const FAULTS: [&str; 5] = ["bus", "identity", "implausible", "stale", "stalled"];

/// The verdict names of a good read.
const GOOD: [&str; 3] = ["fresh", "unchanged", "live"];

/// A run rejects past one fault in this many reads.
const READS_PER_FAULT: u32 = 100;

/// A run is marginal past one torn pair in this many reads.
const READS_PER_TORN: u32 = 10;

/// What a run of reads counted, by the driver's verdict names, in the order each first came.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Tally(Vec<(&'static str, u32)>);

impl Tally {
    /// One more `name`.
    pub fn add(&mut self, name: &'static str) {
        match self.0.iter_mut().find(|(known, _)| *known == name) {
            Some((_, count)) => *count += 1,
            None => self.0.push((name, 1)),
        }
    }

    /// How many `name`s.
    pub fn get(&self, name: &str) -> u32 {
        self.0
            .iter()
            .find(|(known, _)| *known == name)
            .map_or(0, |(_, count)| *count)
    }

    /// Every count.
    pub fn total(&self) -> u32 {
        self.0.iter().map(|(_, count)| count).sum()
    }

    /// The faults counted.
    pub fn faults(&self) -> u32 {
        FAULTS.iter().map(|name| self.get(name)).sum()
    }

    /// The good reads counted.
    pub fn good(&self) -> u32 {
        GOOD.iter().map(|name| self.get(name)).sum()
    }

    /// The counts as `name count` pairs.
    pub fn counts(&self) -> &[(&'static str, u32)] {
        &self.0
    }

    /// The counts on one line: `fresh 180 torn 2`.
    pub fn text(&self) -> String {
        let pairs: Vec<String> = self.0.iter().map(|(name, count)| format!("{name} {count}")).collect();
        pairs.join(" ")
    }
}

/// A part's verdict.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Healthy at the fleet's speed.
    Pass,
    /// Usable, but at an edge: a rare fault, little margin.
    Marginal,
    /// Not to be flown.
    Reject,
}

impl Verdict {
    /// The verdict's word, as the result lines carry it.
    pub fn word(self) -> &'static str {
        match self {
            Verdict::Pass => "pass",
            Verdict::Marginal => "marginal",
            Verdict::Reject => "reject",
        }
    }
}

/// The flight driver of one part.
enum Driver {
    /// A BMP280: setup reads the calibration and captures the ground.
    Bmp280(Bmp280),
    /// A BNO055: setup brings the fusion up in NDOF.
    Bno055(Bno055),
}

/// A part on its flight driver, and its last good reading.
pub struct Part {
    /// The driver.
    driver: Driver,
    /// The last good reading, in a few words.
    last: Option<String>,
}

impl Part {
    /// The part named `name` (one of [`PARTS`]) at `address`; None for a part validate does not run yet.
    pub fn new(name: &str, address: u8) -> Option<Part> {
        let driver = match name {
            "bmp280" => Driver::Bmp280(Bmp280::new(address)),
            "bno055" => Driver::Bno055(Bno055::new(address)),
            _ => return None,
        };
        Some(Part { driver, last: None })
    }

    /// The default address of the part named `name` (its driver's), None for one validate does not run.
    pub fn default_address(name: &str) -> Option<u8> {
        match name {
            "bmp280" => Some(bmp280::ADDRESS),
            "bno055" => Some(bno055::ADDRESS),
            _ => None,
        }
    }

    /// The part's name.
    pub fn name(&self) -> &'static str {
        match self.driver {
            Driver::Bmp280(_) => "bmp280",
            Driver::Bno055(_) => "bno055",
        }
    }

    /// The part's address.
    pub fn address(&self) -> u8 {
        match &self.driver {
            Driver::Bmp280(part) => part.address(),
            Driver::Bno055(part) => part.address(),
        }
    }

    /// The clock the fleet runs the part at, Hz: both on i2c:0 at 400 kHz.
    pub fn fleet_hz(&self) -> u32 {
        400_000
    }

    /// How often the firmware reads the part, ms: the BMP280 on the owner's 10 ms tick, the BNO055 at its default.
    fn period_ms(&self) -> u32 {
        match self.driver {
            Driver::Bmp280(_) => 10,
            Driver::Bno055(_) => bno055::DEFAULT_PERIOD_MS,
        }
    }

    /// The driver's setup, as the firmware's bring-up runs it.
    ///
    /// Errors: the driver's fault, as its text.
    pub fn setup<B: I2c>(&mut self, bus: &mut B, delay: &mut dyn DelayNs) -> Result<(), String> {
        let outcome = match &mut self.driver {
            Driver::Bmp280(part) => part.setup(bus, delay),
            Driver::Bno055(part) => part.setup(bus, delay),
        };
        outcome.map_err(|fault| fault.to_string())
    }

    /// The part's own self-test: the BMP280's calibration sanity, the BNO055's power-on self-test.
    ///
    /// Errors: the test failed (what failed), or its read did.
    pub fn self_test<B: I2c>(&mut self, bus: &mut B) -> Result<String, String> {
        match &self.driver {
            Driver::Bmp280(part) => {
                if part.calibration().sane() {
                    Ok("calibration sane".into())
                } else {
                    Err("calibration blank".into())
                }
            }
            Driver::Bno055(part) => {
                let bits = part.self_test(bus).map_err(|fault| fault.to_string())?;
                let failed = bno055::self_test_failures(bits);
                if failed.is_empty() {
                    Ok(format!("post {bits:02x}"))
                } else {
                    Err(format!("post {bits:02x}: {}", failed.join(" ")))
                }
            }
        }
    }

    /// The driver's identity read: `id` when the part answers as itself, `identity` as another, `bus` not at all.
    fn identify<B: I2c>(&self, bus: &mut B) -> &'static str {
        let (read, expected) = match &self.driver {
            Driver::Bmp280(part) => (part.identity(bus), bmp280::IDENTITY),
            Driver::Bno055(part) => (part.identity(bus), bno055::IDENTITY),
        };
        match read {
            Ok(read) if read == expected => "id",
            Ok(_) => "identity",
            Err(_) => "bus",
        }
    }

    /// One read as the firmware makes it at `now_us`, by the driver's verdict's name; a good one kept as the last.
    fn read<B: I2c>(&mut self, bus: &mut B, now_us: u64) -> &'static str {
        match &mut self.driver {
            Driver::Bmp280(part) => match part.read_fresh(bus, now_us) {
                Ok(bmp280::Outcome::Fresh(reading)) => {
                    self.last = Some(format!(
                        "{:.2} hPa {:.2} C",
                        reading.pressure / 100.0,
                        reading.temperature
                    ));
                    "fresh"
                }
                Ok(bmp280::Outcome::Unchanged) => "unchanged",
                Ok(bmp280::Outcome::Stale) => "stale",
                Ok(bmp280::Outcome::Torn) => "torn",
                Ok(bmp280::Outcome::Implausible(_)) => "implausible",
                Err(_) => "bus",
            },
            Driver::Bno055(part) => match part.read(bus) {
                Ok(sample) => match part.judge(&sample) {
                    bno055::Fusion::Live => {
                        let [heading, roll, pitch] = sample.euler;
                        self.last = Some(format!("h {heading:.1} r {roll:.1} p {pitch:.1}"));
                        "live"
                    }
                    bno055::Fusion::Starting => "starting",
                    bno055::Fusion::Stalled | bno055::Fusion::StillStalled => "stalled",
                },
                Err(_) => "bus",
            },
        }
    }
}

/// What a validate found.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Validation {
    /// The verdict.
    pub verdict: Verdict,
    /// Why, when not a pass.
    pub reasons: Vec<String>,
    /// The result page's lines.
    pub lines: Vec<String>,
    /// The reads' counts and the last good reading, on one line (empty when setup failed).
    pub detail: String,
}

/// validate: the driver's setup, the self-test, then `reads` driver reads at the fleet's period, `now` their
/// microsecond clock. The bus runs at the clock the caller set (the fleet's).
pub fn validate<B: I2c>(
    part: &mut Part,
    bus: &mut B,
    delay: &mut dyn DelayNs,
    now: &mut dyn FnMut() -> u64,
    reads: u32,
) -> Validation {
    let mut lines = vec![format!("{} 0x{:02x}", part.name(), part.address())];
    let mut reasons = Vec::new();
    if let Err(fault) = part.setup(bus, delay) {
        reasons.push(format!("setup: {fault}"));
        lines.push(format!("setup: {fault}"));
        return finish(Verdict::Reject, reasons, lines, String::new());
    }
    lines.push("setup ok".into());
    match part.self_test(bus) {
        Ok(evidence) => lines.push(evidence),
        Err(failure) => {
            reasons.push(format!("self-test: {failure}"));
            lines.push(failure);
        }
    }
    let mut tally = Tally::default();
    for index in 0..reads {
        if index > 0 {
            delay.delay_ms(part.period_ms());
        }
        tally.add(part.read(bus, now()));
    }
    lines.push(format!("{reads} reads:"));
    lines.extend(tally.counts().iter().map(|(name, count)| format!("  {name} {count}")));
    lines.extend(part.last.clone());
    let (verdict, why) = judge(&tally);
    reasons.extend(why);
    let verdict = if reasons.iter().any(|reason| reason.starts_with("self-test")) {
        Verdict::Reject
    } else {
        verdict
    };
    let detail = match &part.last {
        Some(last) => format!("{}; {last}", tally.text()),
        None => tally.text(),
    };
    finish(verdict, reasons, lines, detail)
}

/// The verdict line on top of the page, the reasons under it.
fn finish(verdict: Verdict, reasons: Vec<String>, lines: Vec<String>, detail: String) -> Validation {
    let mut page = vec![verdict.word().to_string()];
    page.extend(reasons.iter().cloned());
    page.extend(lines);
    Validation {
        verdict,
        reasons,
        lines: page,
        detail,
    }
}

/// A run of reads judged: no good read or faults past 1 in [`READS_PER_FAULT`] reject; any fault, or torn pairs
/// past 1 in [`READS_PER_TORN`], is marginal.
fn judge(tally: &Tally) -> (Verdict, Vec<String>) {
    let total = tally.total();
    let faults = tally.faults();
    let torn = tally.get("torn");
    if tally.good() == 0 {
        (Verdict::Reject, vec![format!("no good read in {total}")])
    } else if faults * READS_PER_FAULT > total {
        (Verdict::Reject, vec![format!("{faults} faults in {total}")])
    } else if faults > 0 {
        (Verdict::Marginal, vec![format!("{faults} faults in {total}")])
    } else if torn * READS_PER_TORN > total {
        (Verdict::Marginal, vec![format!("{torn} torn in {total}")])
    } else {
        (Verdict::Pass, Vec::new())
    }
}

/// One tune step: `rounds` of the driver's identity read and its read, back to back, `now` their microsecond clock.
/// The bus runs at the step's clock (the caller set it).
pub fn step<B: I2c>(part: &mut Part, bus: &mut B, now: &mut dyn FnMut() -> u64, rounds: u32) -> Tally {
    let mut tally = Tally::default();
    for _ in 0..rounds {
        tally.add(part.identify(bus));
        tally.add(part.read(bus, now()));
    }
    tally
}

/// One clock step of a tune, as it ran.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Step {
    /// The clock asked for, Hz.
    pub clock_hz: u32,
    /// What its rounds counted.
    pub tally: Tally,
    /// Wedges the bus layer cured during it (each one dropped the rest of the step to the configured clock).
    pub wedges: u32,
}

impl Step {
    /// Clean: no fault, no wedge, a good read, and torn pairs within 1 in [`READS_PER_TORN`] reads (each round
    /// counts twice: its identity read and its read).
    pub fn clean(&self) -> bool {
        let reads = self.tally.total() / 2;
        self.tally.faults() == 0
            && self.wedges == 0
            && self.tally.good() > 0
            && self.tally.get("torn") * READS_PER_TORN <= reads
    }

    /// The step's faults, percent of its transactions.
    pub fn fault_percent(&self) -> f32 {
        let total = self.tally.total().max(1);
        self.tally.faults() as f32 * 100.0 / total as f32
    }

    /// The step on one screen line: `400k   0.0% clean`, or its largest fault.
    pub fn line(&self) -> String {
        let worst = if self.wedges > 0 {
            format!("wedge {}", self.wedges)
        } else if self.clean() {
            "clean".into()
        } else {
            FAULTS
                .iter()
                .chain(["torn"].iter())
                .map(|name| (*name, self.tally.get(name)))
                .max_by_key(|(_, count)| *count)
                .map_or(String::new(), |(name, count)| format!("{name} {count}"))
        };
        format!("{:>4}k {:>5.1}% {worst}", self.clock_hz / 1000, self.fault_percent())
    }
}

/// tune's result: its verdict, the reason, and the page (a line per step, the highest clean step, the advice one step
/// back, its margin over the fleet's clock).
///
/// The highest clean step is the last of the clean run from the lowest step (a clean step above a failed one is luck);
/// the advice is one step below it, as bustune's rule. Pass when the advice is at or above the fleet's clock, marginal
/// when only the highest clean step is, reject when even that is below it.
pub fn tune_report(steps: &[Step], fleet_hz: u32) -> (Verdict, String, Vec<String>) {
    let mut lines: Vec<String> = steps.iter().map(Step::line).collect();
    let clean = steps.iter().take_while(|step| step.clean()).count();
    if clean == 0 {
        let reason = "no clean step".to_string();
        lines.insert(0, Verdict::Reject.word().into());
        lines.insert(1, reason.clone());
        return (Verdict::Reject, reason, lines);
    }
    let highest = steps[clean - 1].clock_hz;
    let advice = steps[clean.saturating_sub(2)].clock_hz;
    let (verdict, reason) = if advice >= fleet_hz {
        (
            Verdict::Pass,
            format!("clean to {}k, advice {}k", highest / 1000, advice / 1000),
        )
    } else if highest >= fleet_hz {
        (
            Verdict::Marginal,
            format!("clean to {}k: no margin over {}k", highest / 1000, fleet_hz / 1000),
        )
    } else {
        (
            Verdict::Reject,
            format!("clean to {}k only, fleet {}k", highest / 1000, fleet_hz / 1000),
        )
    };
    lines.push(format!("clean to {}k", highest / 1000));
    lines.push(format!("advice {}k", advice / 1000));
    lines.push(format!("fleet {}k", fleet_hz / 1000));
    lines.insert(0, verdict.word().into());
    (verdict, reason, lines)
}

#[cfg(test)]
mod tests {
    use drivers::bmp280::{
        CALIBRATION, CHIP_ID, CONFIG, CTRL_MEAS, DATA, GROUND_SAMPLE_MS, GROUND_SAMPLES, GROUND_TRIES,
    };
    use drivers::bno055::{
        MODE_CONFIG, MODE_NDOF, MODE_SETTLE_MS, OPR_MODE, POWER_NORMAL, PWR_MODE, SELF_TEST_PASSED, ST_RESULT,
        UNIT_SEL, UNITS,
    };
    use drivers::mock::MockBus;

    use super::{Part, Step, Tally, Verdict, step, tune_report, validate};

    /// The datasheet's example calibration (drivers' bmp280 tests), as the part's 24 bytes.
    const DATASHEET: [u8; 24] = [
        0x70, 0x6B, 0x43, 0x67, 0x18, 0xFC, 0x7D, 0x8E, 0x43, 0xD6, 0xD0, 0x0B, 0x27, 0x0B, 0x8C, 0x00, 0xF9, 0xFF,
        0x8C, 0x3C, 0xF8, 0xC6, 0x70, 0x17,
    ];

    /// The datasheet's example frame: 1006.53 hPa, 25.08 C.
    const EXAMPLE: [u8; 6] = [0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00];

    /// The same conversion one count of pressure on: a fresh frame.
    const NEXT: [u8; 6] = [0x65, 0x5A, 0xD0, 0x7E, 0xED, 0x00];

    /// The BMP280's setup on the mock: identity, calibration, configuration, the first conversion, the ground.
    fn bmp280_setup(mock: &MockBus, calibration: &[u8; 24]) {
        mock.expect_write_read(0x76, &[CHIP_ID], &[0x58]);
        mock.expect_write_read(0x76, &[CALIBRATION], calibration);
        mock.expect_write(0x76, &[CONFIG, 0x08]);
        mock.expect_write(0x76, &[CTRL_MEAS, 0x2F]);
        mock.expect_delay_ms(50);
        for _ in 0..GROUND_SAMPLES {
            mock.expect_write_read(0x76, &[DATA], &EXAMPLE);
            mock.expect_write_read(0x76, &[DATA], &EXAMPLE);
            mock.expect_delay_ms(GROUND_SAMPLE_MS);
        }
    }

    /// One BMP280 driver read on the mock: the pair.
    fn bmp280_pair(mock: &MockBus, first: &[u8; 6], second: &[u8; 6]) {
        mock.expect_write_read(0x76, &[DATA], first);
        mock.expect_write_read(0x76, &[DATA], second);
    }

    /// A microsecond clock that steps 10 ms a call.
    fn clock() -> impl FnMut() -> u64 {
        let mut now = 0;
        move || {
            now += 10_000;
            now
        }
    }

    #[test]
    fn a_healthy_bmp280_passes_on_its_driver_s_verdicts() {
        let mock = MockBus::new();
        bmp280_setup(&mock, &DATASHEET);
        bmp280_pair(&mock, &EXAMPLE, &EXAMPLE);
        mock.expect_delay_ms(10);
        bmp280_pair(&mock, &NEXT, &NEXT);
        mock.expect_delay_ms(10);
        bmp280_pair(&mock, &NEXT, &EXAMPLE);
        let mut part = Part::new("bmp280", 0x76).unwrap();
        let validation = validate(&mut part, &mut mock.clone(), &mut mock.delay(), &mut clock(), 3);
        mock.done();
        // the ground's frame repeats unjudged (the first judged read is fresh), the next is fresh, the last torn: one
        // torn in three is past 1 in 10, so marginal
        assert_eq!(validation.verdict, Verdict::Marginal, "{validation:?}");
        assert_eq!(validation.reasons, ["1 torn in 3"]);
        assert_eq!(validation.lines[0], "marginal");
        assert!(validation.lines.contains(&"calibration sane".to_string()));
        assert!(
            validation.lines.contains(&"  fresh 2".to_string()),
            "{:?}",
            validation.lines
        );
        assert!(validation.lines.iter().any(|line| line.ends_with("hPa 25.08 C")));
        assert_eq!(validation.detail, "fresh 2 torn 1; 1006.53 hPa 25.08 C");
    }

    #[test]
    fn a_bmp280_with_a_blank_calibration_is_rejected_by_its_driver_s_range_guard() {
        let mut blank = DATASHEET;
        blank[0] = 0;
        blank[1] = 0;
        let mock = MockBus::new();
        mock.expect_write_read(0x76, &[CHIP_ID], &[0x58]);
        mock.expect_write_read(0x76, &[CALIBRATION], &blank);
        mock.expect_write(0x76, &[CONFIG, 0x08]);
        mock.expect_write(0x76, &[CTRL_MEAS, 0x2F]);
        mock.expect_delay_ms(50);
        // dig_T1 0 compensates the example to 160 C: every ground pair agrees out of range
        for _ in 0..GROUND_TRIES {
            bmp280_pair(&mock, &EXAMPLE, &EXAMPLE);
        }
        let mut part = Part::new("bmp280", 0x76).unwrap();
        let validation = validate(&mut part, &mut mock.clone(), &mut mock.delay(), &mut clock(), 1);
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["setup: garbage on every try"]);
        assert_eq!(part.self_test(&mut mock.clone()), Err("calibration blank".into()));
    }

    #[test]
    fn a_part_that_fails_setup_is_rejected_with_the_driver_s_fault() {
        let mock = MockBus::new();
        mock.expect_write_read(0x76, &[CHIP_ID], &[0x60]);
        let mut part = Part::new("bmp280", 0x76).unwrap();
        let validation = validate(&mut part, &mut mock.clone(), &mut mock.delay(), &mut clock(), 5);
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["setup: id 0x0060 != 0x0058"]);
        // NEGATIVE: nothing is read after a failed setup
        assert!(!validation.lines.iter().any(|line| line.contains("reads")));
    }

    /// The BNO055's setup on the mock: identity, CONFIG, normal power, the units, NDOF read back.
    fn bno055_setup(mock: &MockBus) {
        mock.expect_write_read(0x28, &[0x00], &[0xA0]);
        mock.expect_write(0x28, &[OPR_MODE, MODE_CONFIG]);
        mock.expect_delay_ms(MODE_SETTLE_MS);
        mock.expect_write(0x28, &[PWR_MODE, POWER_NORMAL]);
        mock.expect_write(0x28, &[UNIT_SEL, UNITS]);
        mock.expect_write(0x28, &[OPR_MODE, MODE_NDOF]);
        mock.expect_delay_ms(MODE_SETTLE_MS);
        mock.expect_write_read(0x28, &[OPR_MODE], &[MODE_NDOF]);
    }

    /// A BNO055 block with the Euler heading at `heading` sixteenths of a degree.
    fn block(heading: i16) -> [u8; 24] {
        let mut block = [0u8; 24];
        block[18..20].copy_from_slice(&heading.to_le_bytes());
        block[4] = 0x10; // some accel, so the block is not blank
        block
    }

    #[test]
    fn a_bno055_passes_once_its_fusion_runs_and_fails_its_post() {
        let mock = MockBus::new();
        bno055_setup(&mock);
        mock.expect_write_read(0x28, &[ST_RESULT], &[SELF_TEST_PASSED]);
        mock.expect_write_read(0x28, &[0x08], &block(0));
        mock.expect_delay_ms(20);
        mock.expect_write_read(0x28, &[0x08], &block(160));
        let mut part = Part::new("bno055", 0x28).unwrap();
        let validation = validate(&mut part, &mut mock.clone(), &mut mock.delay(), &mut clock(), 2);
        mock.done();
        // the restarted fusion's zero Euler is "starting", not a fault
        assert_eq!(validation.verdict, Verdict::Pass, "{validation:?}");
        assert!(validation.lines.contains(&"post 0f".to_string()));
        assert!(
            validation.lines.contains(&"h 10.0 r 0.0 p 0.0".to_string()),
            "{:?}",
            validation.lines
        );
        // NEGATIVE: a gyroscope that failed its power-on self-test rejects, even with good reads
        let failing = MockBus::new();
        bno055_setup(&failing);
        failing.expect_write_read(0x28, &[ST_RESULT], &[0x0B]);
        failing.expect_write_read(0x28, &[0x08], &block(160));
        let mut part = Part::new("bno055", 0x28).unwrap();
        let validation = validate(&mut part, &mut failing.clone(), &mut failing.delay(), &mut clock(), 1);
        failing.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["self-test: post 0b: gyroscope"]);
    }

    #[test]
    fn a_fusion_that_never_starts_is_rejected() {
        let mock = MockBus::new();
        bno055_setup(&mock);
        mock.expect_write_read(0x28, &[ST_RESULT], &[SELF_TEST_PASSED]);
        mock.expect_write_read(0x28, &[0x08], &block(0));
        let mut part = Part::new("bno055", 0x28).unwrap();
        let validation = validate(&mut part, &mut mock.clone(), &mut mock.delay(), &mut clock(), 1);
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["no good read in 1"]);
    }

    #[test]
    fn faults_past_one_in_a_hundred_reject_and_fewer_are_marginal() {
        let tally = |good: u32, bus: u32| {
            let mut tally = Tally::default();
            (0..good).for_each(|_| tally.add("fresh"));
            (0..bus).for_each(|_| tally.add("bus"));
            tally
        };
        assert_eq!(super::judge(&tally(199, 1)).0, Verdict::Marginal);
        assert_eq!(super::judge(&tally(198, 2)).0, Verdict::Marginal);
        // NEGATIVE: 3 in 200 is past 1 in 100
        assert_eq!(super::judge(&tally(197, 3)).0, Verdict::Reject);
        assert_eq!(super::judge(&tally(200, 0)).0, Verdict::Pass);
    }

    #[test]
    fn a_step_counts_the_identity_reads_and_the_driver_s_reads() {
        let mock = MockBus::new();
        bmp280_setup(&mock, &DATASHEET);
        let mut part = Part::new("bmp280", 0x76).unwrap();
        part.setup(&mut mock.clone(), &mut mock.delay()).unwrap();
        mock.expect_write_read(0x76, &[CHIP_ID], &[0x58]);
        bmp280_pair(&mock, &NEXT, &NEXT);
        mock.expect_write_read(0x76, &[CHIP_ID], &[0x5A]);
        mock.expect_write_read(0x76, &[DATA], &NEXT).then_fail();
        let tally = step(&mut part, &mut mock.clone(), &mut clock(), 2);
        mock.done();
        assert_eq!(tally.text(), "id 1 fresh 1 identity 1 bus 1");
        assert_eq!(tally.faults(), 2);
    }

    /// A step at `khz` with `good` good reads and `bus` bus faults.
    fn ran(khz: u32, good: u32, bus: u32, wedges: u32) -> Step {
        let mut tally = Tally::default();
        (0..good).for_each(|_| tally.add("live"));
        (0..bus).for_each(|_| tally.add("bus"));
        Step {
            clock_hz: khz * 1000,
            tally,
            wedges,
        }
    }

    #[test]
    fn tune_advises_one_step_below_the_highest_clean_one() {
        let steps = [
            ran(100, 800, 0, 0),
            ran(200, 800, 0, 0),
            ran(400, 800, 0, 0),
            ran(600, 800, 0, 0),
            ran(800, 700, 100, 1),
            ran(1000, 800, 0, 0),
        ];
        let (verdict, reason, lines) = tune_report(&steps, 400_000);
        assert_eq!(verdict, Verdict::Pass);
        // NEGATIVE: the clean 1 MHz above the failed 800k is luck, not the highest clean step
        assert_eq!(reason, "clean to 600k, advice 400k");
        assert_eq!(lines[0], "pass");
        assert_eq!(lines[1], " 100k   0.0% clean");
        assert_eq!(lines[5], " 800k  12.5% wedge 1");
        assert!(
            lines.iter().all(|line| line.len() <= crate::screen::COLUMNS),
            "{lines:?}"
        );
    }

    #[test]
    fn tune_without_margin_is_marginal_and_below_the_fleet_rejects() {
        let marginal = [
            ran(100, 800, 0, 0),
            ran(200, 800, 0, 0),
            ran(400, 800, 0, 0),
            ran(600, 790, 10, 0),
        ];
        let (verdict, reason, _) = tune_report(&marginal, 400_000);
        assert_eq!(
            (verdict, reason.as_str()),
            (Verdict::Marginal, "clean to 400k: no margin over 400k")
        );
        let slow = [ran(100, 800, 0, 0), ran(200, 790, 10, 0)];
        assert_eq!(tune_report(&slow, 400_000).0, Verdict::Reject);
        let dead = [ran(100, 0, 800, 3)];
        let (verdict, reason, lines) = tune_report(&dead, 400_000);
        assert_eq!((verdict, reason.as_str()), (Verdict::Reject, "no clean step"));
        assert_eq!(lines[2], " 100k 100.0% wedge 3");
    }
}
