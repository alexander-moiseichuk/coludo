//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! validate and tune (doc/specs/proper.md "validate", "tune") over any `embedded_hal::i2c::I2c`, so the mock bus
//! checks every step here and the board runs the same code on its test port. A part runs on its flight driver
//! (`crates/drivers`) through the calls the firmware's part layer makes (`crates/parts`): the driver's setup, its
//! self-test, then its reads at the fleet's period, each judged by the driver's own verdict. tune runs the driver's
//! identity read and its read back to back at each clock step and counts what went wrong.
//!
//! - **The verdicts are the driver's**: a BMP280 read is fresh, unchanged, stale, torn or implausible as
//!   `drivers::bmp280::Outcome` says; a BNO055 read is live, starting or stalled as `drivers::bno055::Fusion` says;
//!   an LSM6DSO32 read is fresh when either half's flag (or its raced bytes) says so, stale past the firmware's
//!   [`drivers::lsm6dso32::STALE_LIMIT`] ticks without one, implausible when all twelve output bytes are zero.
//!   proper only counts them, so a part that passes here passes the code that flies it.
//! - **The limits start conservative** (the spec: they move with data): a fault in more than 1 read of 100 rejects,
//!   any fault is marginal, and torn pairs past 1 in 10 are marginal. A torn pair is mostly a conversion landing
//!   between the two bursts: the firmware measured 1 in 80 at its 10 ms tick, and tune's back-to-back pairs at 100 kHz
//!   (2 ms of the BMP280's 12 ms conversion) tear 1 in 20 on a healthy part.

use drivers::bmi323::{self, Bmi323};
use drivers::bmm350::{self, Bmm350};
use drivers::bmp280::{self, Bmp280};
use drivers::bmp581::{self, Bmp581};
use drivers::bno055::{self, Bno055};
use drivers::device::{Device, Fault};
use drivers::freshness::Change;
use drivers::icp10111::{self, Icp10111};
use drivers::ina226::{self, Ina226};
use drivers::ina3221::{self, Ina3221};
use drivers::lsm6dso32::{self, Interface, Lsm6dso32, OverI2c, OverSpi};
use drivers::sdp810::{self, Sdp810};
use drivers::vl53l1x::{self, Ranging, VL53L1X, Vl53};
use drivers::vl53l4cx::VL53L4CX;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{ErrorKind, ErrorType, InputPin, OutputPin};
use embedded_hal::i2c::I2c;
use embedded_hal::spi::SpiDevice;

/// The parts validate and tune run on I2C, by the probe's names.
pub const PARTS: [&str; 12] = [
    "bmi323",
    "bmm350",
    "bmp280",
    "bmp581",
    "bno055",
    "icp10111",
    "ina226",
    "ina3221",
    "lsm6dso32",
    "sdp810",
    "vl53l1x",
    "vl53l4cx",
];

/// What the console's `part=` takes: `any` (the probe's), every part validate runs on I2C or SPI, the SD card and the
/// servo types (proper_ui::servo::SERVOS). A test keeps it whole: a part added to a list and missing here could not be
/// named.
pub const PART_CHOICES: [&str; 16] = [
    "any",
    "bmi323",
    "bmm350",
    "bmp280",
    "bmp581",
    "bno055",
    "icp10111",
    "ina226",
    "ina3221",
    "lsm6dso32",
    "sdp810",
    "vl53l1x",
    "vl53l4cx",
    "sdcard",
    "sg90",
    "mg90s",
];

/// The parts validate and tune run on SPI.
pub const SPI_PARTS: [&str; 1] = ["lsm6dso32"];

/// The clock steps tune climbs on I2C, Hz (the spec's I2C ladder).
pub const STEPS_HZ: [u32; 6] = [100_000, 200_000, 400_000, 600_000, 800_000, 1_000_000];

/// The clock steps tune climbs on SPI, Hz (the spec's SPI ladder; 40 MHz is the C6's GPIO-matrix limit).
pub const SPI_STEPS_HZ: [u32; 10] = [
    1_000_000, 2_000_000, 5_000_000, 8_000_000, 10_000_000, 12_000_000, 16_000_000, 20_000_000, 26_000_000, 40_000_000,
];

/// The fleet's SPI clock (TMS-8's IMU bus, mode 3), Hz.
pub const SPI_FLEET_HZ: u32 = 5_000_000;

/// The rounds of a tune step: each an identity read and a driver read (about 1000 transactions on a BMP280).
pub const ROUNDS: u32 = 400;

/// The reads of a validate.
pub const READS: u32 = 200;

/// The verdict names that are faults: the bus failed, the part answered as another, a pair agreed out of range, the
/// part stopped converting, the fusion froze, a card's chunk read back other than written.
const FAULTS: [&str; 6] = ["bus", "identity", "implausible", "stale", "stalled", "crc"];

/// The verdict names of a good read (a card's: a chunk read back as written).
const GOOD: [&str; 4] = ["fresh", "unchanged", "live", "ok"];

/// A run rejects past one fault in this many reads.
const READS_PER_FAULT: u32 = 100;

/// The firmware's control tick, us: the LSM6DSO32 is read on it, and goes stale after
/// [`lsm6dso32::STALE_LIMIT`] of them with no new conversion.
const TICK_US: u64 = 10_000;

/// Readings the live view's pressure trace keeps: one a screen column.
pub const PRESSURE_SAMPLES: usize = 128;

/// The pressure trace's smallest span, Pa: pad noise (~2 Pa) stays a few pixels, a lift of a metre or two (12-24 Pa)
/// shows.
pub const MIN_SPAN_PA: f32 = 20.0;

/// The pressure trace's full scale, as [`PressureTrace::bars`] hands it to the screen.
pub const TRACE_FULL: i32 = 1000;

/// A run is marginal past one torn pair in this many reads.
const READS_PER_TORN: u32 = 10;

/// An INA226's bus voltage (an INA3221 channel's) under this reads it unwired, mV: no supply check then.
const VBUS_OPEN_MV: i32 = 100;

/// How far an INA226's bus voltage may sit from proper's own reading of the same 3.3 V, mV: both parts' worst gain
/// (0.1 %) and offset (7.5 mV) errors at 3.3 V, ~22 mV, rounded up.
const VBUS_TOLERANCE_MV: i32 = 25;

/// How far an INA3221 channel's bus voltage may sit from proper's own reading, mV: its 8 mV step, its worst gain
/// (0.25 %) and offset (8 mV) errors at 3.3 V and proper's INA226's, ~35 mV, rounded up.
const CHANNEL_TOLERANCE_MV: i32 = 40;

/// What proper offers a part's self-test besides its bus: wire 8 (INT, ALERT) and the 3.3 V it measures itself.
pub trait Bench {
    /// Wire 8's level, the C6's pull-up on (an open-drain ALERT idles high): true for high.
    ///
    /// Errors: the pad could not be read.
    fn line(&mut self) -> Result<bool, String>;
    /// The 3.3 V at J1-3 as proper's own INA226 reads it, mV; None before its first reading.
    fn supply_mv(&self) -> Option<i32>;
}

/// A laser's settings as TMS-8 flies it (`laser_agl`): 50 ms a read, a 100 ms timing budget.
const VL53_SETTINGS: vl53l1x::Settings = vl53l1x::Settings {
    address: vl53l1x::ADDRESS,
    period_ms: 50,
    timing_budget_ms: 100,
};

/// The reads a laser's self-test waits for a valid range, [`VL53_RANGE_WAIT_MS`] apart (~2 s).
const VL53_RANGE_TRIES: u32 = 100;

/// The wait between those reads, ms.
const VL53_RANGE_WAIT_MS: u32 = 20;

/// Wire 9 (XSHUT, RST) as the drivers drive a line: the board's pad, or a mock's pin in the host tests.
pub struct Wire9(Box<dyn FnMut(bool) -> Result<(), String>>);

impl Wire9 {
    /// The line `drive` sets: true high.
    pub fn new(drive: impl FnMut(bool) -> Result<(), String> + 'static) -> Wire9 {
        Wire9(Box::new(drive))
    }
}

impl ErrorType for Wire9 {
    type Error = ErrorKind;
}

impl OutputPin for Wire9 {
    /// The line low.
    fn set_low(&mut self) -> Result<(), ErrorKind> {
        (self.0)(false).map_err(|_| ErrorKind::Other)
    }

    /// The line high.
    fn set_high(&mut self) -> Result<(), ErrorKind> {
        (self.0)(true).map_err(|_| ErrorKind::Other)
    }
}

/// Wire 8 as the drivers read a line.
struct Line<'a>(&'a mut dyn Bench);

impl ErrorType for Line<'_> {
    type Error = ErrorKind;
}

impl InputPin for Line<'_> {
    /// The wire's level.
    fn is_high(&mut self) -> Result<bool, ErrorKind> {
        self.0.line().map_err(|_| ErrorKind::Other)
    }

    /// The wire's level, inverted.
    fn is_low(&mut self) -> Result<bool, ErrorKind> {
        self.is_high().map(|high| !high)
    }
}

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

/// What a part's reads have shown: the last good reading (a line, and the live view's lines) and when the last new
/// conversion came (the LSM6DSO32's stale rule).
#[derive(Clone, Debug, Default)]
struct Seen {
    /// The last good reading, in a few words.
    last: Option<String>,
    /// When the last new conversion was read, us.
    fresh_us: Option<u64>,
    /// The last good reading as the live view's lines.
    view: Vec<String>,
    /// A barometer's last pressure, Pa (the live view's trace).
    pressure_pa: Option<f32>,
}

/// The live view's pressure trace: the last [`PRESSURE_SAMPLES`] readings of the first barometer.
#[derive(Clone, Debug, Default)]
pub struct PressureTrace {
    /// The readings, oldest first, Pa.
    samples: std::collections::VecDeque<f32>,
}

impl PressureTrace {
    /// One more reading.
    pub fn push(&mut self, pressure_pa: f32) {
        if self.samples.len() == PRESSURE_SAMPLES {
            self.samples.pop_front();
        }
        self.samples.push_back(pressure_pa);
    }

    /// The window's lowest reading and its span (at least [`MIN_SPAN_PA`]), Pa.
    fn window(&self) -> Option<(f32, f32)> {
        let low = self.samples.iter().copied().reduce(f32::min)?;
        let high = self.samples.iter().copied().reduce(f32::max)?;
        Some((low, (high - low).max(MIN_SPAN_PA)))
    }

    /// The bars, one a reading, in [`TRACE_FULL`]ths of the span over the window's lowest reading (which still shows
    /// one pixel's worth): what [`crate::screen::Screen::bars_to`] draws.
    pub fn bars(&self) -> Vec<i32> {
        let Some((low, span)) = self.window() else {
            return Vec::new();
        };
        self.samples
            .iter()
            .map(|pressure| (((pressure - low) / span) * TRACE_FULL as f32) as i32 + TRACE_FULL / 32)
            .collect()
    }

    /// The trace's span as a line under it: `span 20 Pa`.
    pub fn span_line(&self) -> Option<String> {
        self.window().map(|(_, span)| format!("trace span {span:.0} Pa"))
    }
}

/// A part on its flight driver over the bus `B` ([`Part`] on I2C, [`SpiPart`] on SPI): what validate, tune and the
/// live view ask of it.
pub trait Runs<B> {
    /// The part's name.
    fn name(&self) -> &'static str;
    /// Where it sits on its bus: `0x6a`, `cs 7`.
    fn place(&self) -> String;
    /// How often the firmware reads it, ms.
    fn period_ms(&self) -> u32;
    /// The driver's setup, as the firmware's bring-up runs it.
    ///
    /// Errors: the driver's fault, as its text.
    fn setup(&mut self, bus: &mut B, delay: &mut dyn DelayNs) -> Result<(), String>;
    /// The part's own self-test, `bench` for what it needs of proper (a line, the supply): the evidence, one screen
    /// line or a few, `\n` between them.
    ///
    /// Errors: the test failed (what failed), or its reads did.
    fn self_test(&mut self, bus: &mut B, delay: &mut dyn DelayNs, bench: &mut dyn Bench) -> Result<String, String>;
    /// The driver's identity read: `id` when the part answers as itself, `identity` as another, `bus` not at all.
    fn identify(&self, bus: &mut B) -> &'static str;
    /// One read as the firmware makes it at `now_us`, by the driver's verdict's name; a good one kept. `delay` is
    /// for a read that is a whole conversion (the ICP-10111's: the command, its wait, the frame).
    fn read(&mut self, bus: &mut B, delay: &mut dyn DelayNs, now_us: u64) -> &'static str;
    /// The last good reading, in a few words.
    fn last(&self) -> Option<&str>;
    /// The last good reading as the live view's lines.
    fn view(&self) -> &[String];
    /// A barometer's last pressure, Pa (the live view's trace); None for any other part.
    fn pressure_pa(&self) -> Option<f32> {
        None
    }
}

/// The LSM6DSO32's self-test (ST's procedure and the gravity scale, the flight configuration written again after) as
/// the result page's lines, through its window `F` (I2C or SPI).
fn lsm6_self_test<F, Bus>(part: &mut Lsm6dso32<F>, bus: &mut Bus, delay: &mut dyn DelayNs) -> Result<String, String>
where
    F: Interface<Bus>,
    F::BusError: core::fmt::Debug,
{
    let measured = part.self_test(bus, delay).map_err(|fault| fault.to_string())?;
    let failed = measured.failures();
    if !failed.is_empty() {
        return Err(failed.join(", "));
    }
    let [x, y, z] = measured.accel_mg;
    let [gx, gy, gz] = measured.gyro_dps;
    Ok(format!(
        "st a {x:.0} {y:.0} {z:.0} mg\nst g {gx:.0} {gy:.0} {gz:.0} dps\ngravity {:.2} g",
        measured.gravity_g
    ))
}

/// The LSM6DSO32's identity read through its window `F`.
fn lsm6_identify<F: Interface<Bus>, Bus>(part: &Lsm6dso32<F>, bus: &mut Bus) -> &'static str {
    match part.identity(bus) {
        Ok(lsm6dso32::IDENTITY) => "id",
        Ok(_) => "identity",
        Err(_) => "bus",
    }
}

/// The INA226's self-test: its registers ([`ina226::Ina226::self_test`]), its ALERT line on wire 8
/// ([`ina226::Ina226::alert_test`], the trip armed again after), then its bus voltage against proper's own reading of
/// the 3.3 V its VBS is jumpered to (an unwired VBS reads ~0 and is only told).
fn ina226_self_test<B: I2c>(
    part: &mut Ina226,
    bus: &mut B,
    delay: &mut dyn DelayNs,
    bench: &mut dyn Bench,
) -> Result<String, String> {
    let registers = part.self_test(bus).map_err(|fault| fault.to_string())?;
    let mut failed = registers.failures();
    let alert = part
        .alert_test(bus, delay, &mut Line(bench))
        .map_err(|fault| format!("alert: {fault}"))?;
    failed.extend(alert.failures());
    let vbus = part.read(bus).map_err(|fault| fault.to_string())?.voltage_mv;
    let supply = match bench.supply_mv() {
        _ if vbus < VBUS_OPEN_MV => format!("vbus open ({vbus} mV)"),
        Some(supply) if (vbus - supply).abs() > VBUS_TOLERANCE_MV => {
            failed.push(format!("vbus {vbus} vs {supply} mV"));
            String::new()
        }
        Some(supply) => format!("vbus {vbus}, proper {supply}"),
        None => format!("vbus {vbus} mV"),
    };
    if failed.is_empty() {
        Ok(format!(
            "ti, die {:04x}\nconfig, cal read back\nalert line ok\n{supply}",
            registers.die
        ))
    } else {
        Err(failed.join(", "))
    }
}

/// The INA3221's self-test: its registers ([`ina3221::Ina3221::self_test`]), its CRITICAL line on wire 8
/// ([`ina3221::Ina3221::critical_test`], channel 1's limit at its top again after), then each channel's bus voltage
/// against proper's own 3.3 V reading where the channel is wired to it (a module's common supply terminal wires all
/// three; an open channel reads ~0 and shows as `-`).
fn ina3221_self_test<B: I2c>(
    part: &mut Ina3221,
    bus: &mut B,
    delay: &mut dyn DelayNs,
    bench: &mut dyn Bench,
) -> Result<String, String> {
    let registers = part.self_test(bus).map_err(|fault| fault.to_string())?;
    let mut failed = registers.failures();
    let critical = part
        .critical_test(bus, delay, &mut Line(bench))
        .map_err(|fault| format!("critical: {fault}"))?;
    failed.extend(critical.failures());
    let channels = part.read(bus).map_err(|fault| fault.to_string())?;
    let wired = |bus_mv: i32| bus_mv >= VBUS_OPEN_MV;
    let shown: Vec<String> = channels
        .iter()
        .map(|channel| {
            if wired(channel.bus_mv) {
                channel.bus_mv.to_string()
            } else {
                "-".into()
            }
        })
        .collect();
    let mut evidence = format!(
        "ti, die 3220\nconfig read back\ncritical line ok\nbus mV {}",
        shown.join(" ")
    );
    if let Some(supply) = bench.supply_mv() {
        evidence.push_str(&format!("\nproper {supply} mV"));
        failed.extend(
            channels
                .iter()
                .enumerate()
                .filter(|(_, channel)| wired(channel.bus_mv) && (channel.bus_mv - supply).abs() > CHANNEL_TOLERANCE_MV)
                .map(|(index, channel)| format!("ch{} {} vs {supply} mV", index + 1, channel.bus_mv)),
        );
    }
    if failed.is_empty() {
        Ok(evidence)
    } else {
        Err(failed.join(", "))
    }
}

/// The laser silicon named `name`: the L4CX's ULD block, else the L1X's.
fn silicon(name: &str) -> &'static vl53l1x::Silicon {
    if name == "vl53l4cx" { &VL53L4CX } else { &VL53L1X }
}

/// [`VL53_SETTINGS`] at `address`.
fn vl53_settings(address: u8) -> vl53l1x::Settings {
    vl53l1x::Settings {
        address,
        ..VL53_SETTINGS
    }
}

/// A laser's self-test: its XSHUT on wire 9 silences it ([`vl53l1x::Vl53::xshut_test`], the bring-up again after;
/// skipped with no XSHUT given), its GPIO1 on wire 8 follows a measurement and its release
/// ([`vl53l1x::Vl53::interrupt_test`]), then one valid range within ~2 s: it needs a target in its reach, ~0.6 m in
/// room light on the ULD block.
fn vl53_self_test<B: I2c>(
    part: &mut Vl53<Wire9>,
    bus: &mut B,
    delay: &mut dyn DelayNs,
    bench: &mut dyn Bench,
) -> Result<String, String> {
    let mut failed = Vec::new();
    let mut evidence = Vec::new();
    if part.has_xshut() {
        let tested = part.xshut_test(bus, delay).map_err(|fault| format!("xshut: {fault}"))?;
        if tested.failures().is_empty() {
            evidence.push("xshut silences it".to_string());
        }
        failed.extend(tested.failures());
    }
    let line = part
        .interrupt_test(bus, delay, &mut Line(bench))
        .map_err(|fault| format!("gpio1: {fault}"))?;
    if line.failures().is_empty() {
        evidence.push("gpio1 line ok".to_string());
    }
    failed.extend(line.failures());
    let mut valid = None;
    for _ in 0..VL53_RANGE_TRIES {
        match part.range(bus).map_err(|fault| fault.to_string())? {
            Ranging::Valid { distance_mm } => {
                valid = Some(distance_mm);
                break;
            }
            Ranging::NotReady | Ranging::Invalid { .. } => delay.delay_ms(VL53_RANGE_WAIT_MS),
        }
    }
    match valid {
        Some(distance_mm) => evidence.push(format!("range {distance_mm} mm")),
        None => failed.push("no valid range (target?)".to_string()),
    }
    if failed.is_empty() {
        Ok(evidence.join("\n"))
    } else {
        Err(failed.join(", "))
    }
}

/// An IMU's fresh sample kept: the last line and the live view's axes, and when it came.
fn imu_seen(seen: &mut Seen, accel: [f32; 3], rate: [f32; 3], now_us: u64) {
    let [x, y, z] = accel;
    seen.last = Some(format!("a {x:.2} {y:.2} {z:.2} g"));
    seen.view = vec!["  accel g  gyro dps".into()];
    seen.view.extend(
        ["x", "y", "z"]
            .iter()
            .zip(accel.iter().zip(rate))
            .map(|(axis, (accel, rate))| format!("{axis} {accel:>7.2} {rate:>9.1}")),
    );
    seen.fresh_us = Some(now_us);
}

/// An IMU read with nothing new: stale once the firmware's `limit` ticks have passed without a fresh one.
fn imu_quiet(seen: &mut Seen, now_us: u64, limit: u32) -> &'static str {
    let quiet = now_us.saturating_sub(*seen.fresh_us.get_or_insert(now_us));
    if quiet > u64::from(limit) * TICK_US {
        "stale"
    } else {
        "unchanged"
    }
}

/// A barometer's fresh reading kept: the last line, the live view's lines, the trace's pressure.
fn barometer_seen(seen: &mut Seen, pressure_pa: f32, temperature: f32, elevation: f32) {
    seen.last = Some(format!("{:.2} hPa {temperature:.2} C", pressure_pa / 100.0));
    seen.view = vec![
        format!("{:.2} hPa", pressure_pa / 100.0),
        format!("{temperature:.2} C"),
        format!("elevation {elevation:.2} m"),
    ];
    seen.pressure_pa = Some(pressure_pa);
}

/// One LSM6DSO32 read through its window `F`, judged by the driver's flags: fresh when either half is new, stale past
/// the firmware's [`lsm6dso32::STALE_LIMIT`] ticks with none, implausible when all twelve output bytes are zero.
fn lsm6_read<F: Interface<Bus>, Bus>(
    part: &mut Lsm6dso32<F>,
    bus: &mut Bus,
    now_us: u64,
    seen: &mut Seen,
) -> &'static str {
    match part.read_fresh(bus) {
        Ok((_, sample)) if sample == lsm6dso32::Sample::default() => "implausible",
        Ok((fresh, sample)) if fresh.accel || fresh.rate => {
            imu_seen(seen, sample.accel_g(), sample.rate_degrees_per_second(), now_us);
            "fresh"
        }
        Ok(_) => imu_quiet(seen, now_us, lsm6dso32::STALE_LIMIT),
        Err(_) => "bus",
    }
}

/// The flight driver of one part.
enum Driver {
    /// A BMP280: setup reads the calibration and captures the ground.
    Bmp280(Bmp280),
    /// A BNO055: setup brings the fusion up in NDOF.
    Bno055(Bno055),
    /// An ICP-10111: setup reads its OTP and captures the ground; a read is one whole conversion (the driver's probe).
    Icp10111(Icp10111),
    /// An LSM6DSO32 on I2C (the fleet runs it on SPI: P6), no INT1 declared.
    Lsm6dso32(Lsm6dso32<OverI2c>),
    /// The SEN0697's BMI323, no INT1 declared.
    Bmi323(Bmi323),
    /// The SEN0697's BMP581: setup captures the ground.
    Bmp581(Bmp581),
    /// The SEN0697's BMM350: raw counts, as the driver publishes them.
    Bmm350(Bmm350),
    /// An INA226 with the fleet's settings (TMS-8: 10 mOhm, 5 A full scale, the trip at 3 A on a wired ALERT).
    Ina226(Ina226),
    /// An INA3221 on the module's 0.1 Ohm shunts (Coludo 2.0's servo currents; no fleet settings yet).
    Ina3221(Ina3221),
    /// A VL53L4CX or VL53L1X laser as TMS-8 flies it, its XSHUT on wire 9 once given ([`Part::with_xshut`]).
    Vl53(Vl53<Wire9>),
    /// The pitot's SDP810 (any SDP8xx) as TMS-8 flies it: the 1.18 kg/m^3 span, untared (a validate never writes a
    /// tare).
    Sdp810(Sdp810),
}

/// A part on its flight driver, and its last good reading.
pub struct Part {
    /// The driver.
    driver: Driver,
    /// The part's address.
    address: u8,
    /// What its reads have shown.
    seen: Seen,
}

impl Part {
    /// The part named `name` (one of [`PARTS`]) at `address`; None for a part validate does not run yet.
    pub fn new(name: &str, address: u8) -> Option<Part> {
        let driver = match name {
            "bmp280" => Driver::Bmp280(Bmp280::new(address)),
            "bno055" => Driver::Bno055(Bno055::new(address)),
            "icp10111" => Driver::Icp10111(Icp10111::new(address, icp10111::DEFAULT_PERIOD_MS)),
            "lsm6dso32" => Driver::Lsm6dso32(Lsm6dso32::new(OverI2c { address }, false)),
            "bmi323" => Driver::Bmi323(Bmi323::new(address, false)),
            "bmp581" => Driver::Bmp581(Bmp581::new(address)),
            "bmm350" => Driver::Bmm350(Bmm350::new(address)),
            "ina226" => Driver::Ina226(Ina226::new(&ina226::Settings {
                address,
                period_ms: ina226::DEFAULT_PERIOD_MS,
                shunt_mohms: ina226::DEFAULT_SHUNT_MOHMS,
                max_current_ma: ina226::DEFAULT_MAX_CURRENT_MA,
                scaling_is_integer: true,
                alert_ma: Some(ina226::DEFAULT_ALERT_MA),
            })),
            "ina3221" => Driver::Ina3221(Ina3221::new(address, ina3221::DEFAULT_SHUNT_MOHMS)),
            "vl53l4cx" | "vl53l1x" => Driver::Vl53(Vl53::new(silicon(name), &vl53_settings(address), None)),
            "sdp810" => Driver::Sdp810(Sdp810::new(&sdp810::Settings {
                address,
                period_ms: sdp810::DEFAULT_PERIOD_MS,
                air_density: sdp810::AIR_DENSITY,
                zero_offset: 0,
            })),
            _ => return None,
        };
        Some(Part {
            driver,
            address,
            seen: Seen::default(),
        })
    }

    /// The default address of the part named `name` (its driver's), None for one validate does not run.
    pub fn default_address(name: &str) -> Option<u8> {
        match name {
            "bmp280" => Some(bmp280::ADDRESS),
            "bno055" => Some(bno055::ADDRESS),
            "icp10111" => Some(icp10111::ADDRESS),
            "lsm6dso32" => Some(lsm6dso32::ADDRESS),
            "bmi323" => Some(bmi323::ADDRESS),
            "bmp581" => Some(bmp581::ADDRESS),
            "bmm350" => Some(bmm350::ADDRESS),
            "ina226" => Some(ina226::ADDRESS),
            "ina3221" => Some(ina3221::ADDRESS),
            "vl53l4cx" | "vl53l1x" => Some(vl53l1x::ADDRESS),
            "sdp810" => Some(sdp810::ADDRESS),
            _ => None,
        }
    }

    /// The part's name.
    pub fn name(&self) -> &'static str {
        match self.driver {
            Driver::Bmp280(_) => "bmp280",
            Driver::Bno055(_) => "bno055",
            Driver::Icp10111(_) => "icp10111",
            Driver::Lsm6dso32(_) => "lsm6dso32",
            Driver::Bmi323(_) => "bmi323",
            Driver::Bmp581(_) => "bmp581",
            Driver::Bmm350(_) => "bmm350",
            Driver::Ina226(_) => "ina226",
            Driver::Ina3221(_) => "ina3221",
            Driver::Vl53(ref part) => part.silicon().name,
            Driver::Sdp810(_) => "sdp810",
        }
    }

    /// The part's address.
    pub fn address(&self) -> u8 {
        self.address
    }

    /// The clock the fleet runs the part at, Hz: i2c:1's 100 kHz for the ICP-10111, the laser and the pitot (their
    /// bus on the v1.x boards and TMS-8), i2c:0's 400 kHz for the rest (the LSM6DSO32 flies on SPI; 400 kHz is its I2C
    /// fleet clock should a config name i2c).
    pub fn fleet_hz(&self) -> u32 {
        match self.driver {
            Driver::Icp10111(_) | Driver::Vl53(_) | Driver::Sdp810(_) => 100_000,
            _ => 400_000,
        }
    }

    /// How often the firmware reads the part, ms: the BMP280 on the owner's 10 ms tick, the LSM6DSO32 on the control
    /// tick, the BNO055 at its default.
    fn period_ms(&self) -> u32 {
        match self.driver {
            Driver::Bmp280(_) | Driver::Lsm6dso32(_) | Driver::Icp10111(_) | Driver::Bmi323(_) | Driver::Bmp581(_) => {
                10
            }
            Driver::Bno055(_) => bno055::DEFAULT_PERIOD_MS,
            Driver::Bmm350(_) => bmm350::POLL_PERIOD_MS,
            // the INA3221 has no firmware glue yet: the power monitor's period
            Driver::Ina226(_) | Driver::Ina3221(_) => ina226::DEFAULT_PERIOD_MS,
            Driver::Vl53(_) => VL53_SETTINGS.period_ms,
            Driver::Sdp810(_) => sdp810::DEFAULT_PERIOD_MS,
        }
    }

    /// The driver's setup, as the firmware's bring-up runs it.
    ///
    /// Errors: the driver's fault, as its text.
    pub fn setup<B: I2c>(&mut self, bus: &mut B, delay: &mut dyn DelayNs) -> Result<(), String> {
        let outcome = match &mut self.driver {
            Driver::Bmp280(part) => part.setup(bus, delay),
            Driver::Bno055(part) => part.setup(bus, delay),
            Driver::Icp10111(part) => part.setup(bus, delay),
            Driver::Lsm6dso32(part) => part.setup(bus, delay),
            Driver::Bmi323(part) => part.setup(bus, delay),
            Driver::Bmp581(part) => part.setup(bus, delay),
            Driver::Bmm350(part) => part.setup(bus, delay),
            Driver::Ina226(part) => part.setup(bus, delay),
            Driver::Ina3221(part) => part.setup(bus, delay),
            Driver::Vl53(part) => part.setup(bus, delay),
            Driver::Sdp810(part) => part.setup(bus, delay),
        };
        outcome.map_err(|fault| fault.to_string())
    }

    /// The part's own self-test: the BMP280's calibration sanity, the BNO055's power-on and built-in self-tests, the
    /// ICP-10111's OTP CRCs, the LSM6DSO32's ST procedure and gravity scale, the BMI323's feature-engine self-test, the
    /// BMP581's NVM integrity, the BMM350's TMR self-test (each part's flight configuration written again after), the
    /// INA226's registers, its ALERT line on wire 8 and its bus voltage against proper's own 3.3 V. The evidence is one
    /// screen line or a few, `\n` between them; a failure's reasons are `, ` apart.
    ///
    /// Errors: the test failed (what failed), or its reads did.
    pub fn self_test<B: I2c>(
        &mut self,
        bus: &mut B,
        delay: &mut dyn DelayNs,
        bench: &mut dyn Bench,
    ) -> Result<String, String> {
        match &mut self.driver {
            Driver::Bmp280(part) => {
                if part.calibration().sane() {
                    Ok("calibration sane".into())
                } else {
                    Err("calibration blank".into())
                }
            }
            Driver::Bno055(part) => {
                // the power-on result first: the built-in test overwrites ST_RESULT
                let bits = part.self_test(bus).map_err(|fault| fault.to_string())?;
                let failed = bno055::self_test_failures(bits);
                if !failed.is_empty() {
                    return Err(format!("post {bits:02x}: {}", failed.join(" ")));
                }
                let tested = part
                    .built_in_test(bus, delay)
                    .map_err(|fault| format!("bist: {fault}"))?;
                let failed = tested.failures();
                if failed.is_empty() {
                    Ok(format!("post {bits:02x}\nbist ok {:02x}", tested.bits))
                } else {
                    Err(format!("bist: {}", failed.join(", ")))
                }
            }
            Driver::Icp10111(part) => {
                let tested = part.self_test(bus).map_err(|fault| fault.to_string())?;
                let failed = tested.failures();
                if failed.is_empty() {
                    Ok(format!("id {:04x} crc ok\notp words crc ok", tested.identity))
                } else {
                    Err(failed.join(", "))
                }
            }
            Driver::Lsm6dso32(part) => lsm6_self_test(part, bus, delay),
            Driver::Bmi323(part) => {
                let tested = part.self_test(bus, delay).map_err(|fault| fault.to_string())?;
                let failed = tested.failures();
                match tested.status {
                    Some(status) if failed.is_empty() => {
                        Ok(format!("st ok io1 {status:04x}\nchecks {:02x}", tested.result))
                    }
                    _ => Err(failed.join(", ")),
                }
            }
            Driver::Bmp581(part) => {
                let checked = part.integrity(bus, delay).map_err(|fault| fault.to_string())?;
                let failed = checked.failures();
                if failed.is_empty() {
                    Ok(format!(
                        "nvm ok status {:02x}\ntrim id {} row {:04x}",
                        checked.status,
                        checked.trim_id(),
                        checked.words[0]
                    ))
                } else {
                    Err(failed.join(", "))
                }
            }
            Driver::Bmm350(part) => {
                let tested = part.self_test(bus, delay).map_err(|fault| fault.to_string())?;
                let failed = tested.failures();
                if failed.is_empty() {
                    Ok(format!(
                        "st x {} y {} uT",
                        bmm350::SelfTest::microtesla(tested.x_counts()),
                        bmm350::SelfTest::microtesla(tested.y_counts())
                    ))
                } else {
                    Err(failed.join(", "))
                }
            }
            Driver::Ina226(part) => ina226_self_test(part, bus, delay, bench),
            Driver::Ina3221(part) => ina3221_self_test(part, bus, delay, bench),
            Driver::Vl53(part) => vl53_self_test(part, bus, delay, bench),
            Driver::Sdp810(part) => {
                let tested = part.self_test(bus, delay).map_err(|fault| fault.to_string())?;
                let failed = tested.failures();
                if failed.is_empty() {
                    Ok(format!(
                        "{} {:08x}\nserial {:016x}\nscale {}, crcs ok",
                        tested.known().map_or("sdp8xx", |(name, _)| name),
                        tested.product,
                        tested.serial,
                        tested.scale
                    ))
                } else {
                    Err(failed.join(", "))
                }
            }
        }
    }

    /// The driver's identity read: `id` when the part answers as itself, `identity` as another, `bus` not at all.
    fn identify<B: I2c>(&self, bus: &mut B) -> &'static str {
        let (read, expected) = match &self.driver {
            Driver::Bmp280(part) => (part.identity(bus).map_err(|_| ()), bmp280::IDENTITY),
            Driver::Bno055(part) => (part.identity(bus).map_err(|_| ()), bno055::IDENTITY),
            Driver::Icp10111(part) => {
                return match part.identity(bus) {
                    Ok(word) if word & icp10111::IDENTITY_MASK == icp10111::IDENTITY => "id",
                    Ok(_) => "identity",
                    Err(_) => "bus",
                };
            }
            Driver::Lsm6dso32(part) => return lsm6_identify(part, bus),
            Driver::Bmi323(part) => (part.identity(bus).map_err(|_| ()), bmi323::IDENTITY),
            Driver::Bmp581(part) => (part.identity(bus).map_err(|_| ()), bmp581::IDENTITY),
            Driver::Bmm350(part) => (part.identity(bus).map_err(|_| ()), bmm350::IDENTITY),
            Driver::Ina226(part) => {
                return match part.identify(bus) {
                    Ok(()) => "id",
                    Err(Fault::Identity { .. }) => "identity",
                    Err(_) => "bus",
                };
            }
            Driver::Ina3221(part) => {
                return match part.identify(bus) {
                    Ok(()) => "id",
                    Err(Fault::Identity { .. }) => "identity",
                    Err(_) => "bus",
                };
            }
            Driver::Vl53(part) => {
                return match part.identify(bus) {
                    Ok(()) => "id",
                    Err(Fault::Identity { .. }) => "identity",
                    Err(_) => "bus",
                };
            }
            // no id register: the stream's frame, all three CRCs right and the scale setup latched
            Driver::Sdp810(part) => {
                let mut frame = [0u8; sdp810::FRAME_LENGTH];
                return match bus.read(self.address, &mut frame) {
                    Ok(()) if sdp810::frame_ok(&frame) && u16::from_be_bytes([frame[6], frame[7]]) == part.scale() => {
                        "id"
                    }
                    Ok(()) => "identity",
                    Err(_) => "bus",
                };
            }
        };
        match read {
            Ok(read) if read == expected => "id",
            Ok(_) => "identity",
            Err(_) => "bus",
        }
    }

    /// One read as the firmware makes it at `now_us`, by the driver's verdict's name; a good one kept as the last.
    fn read<B: I2c>(&mut self, bus: &mut B, delay: &mut dyn DelayNs, now_us: u64) -> &'static str {
        match &mut self.driver {
            Driver::Icp10111(part) => match part.probe(bus, delay) {
                Ok(reading) => {
                    let elevation = part.elevation(&reading).unwrap_or(0.0);
                    barometer_seen(&mut self.seen, reading.pressure, reading.temperature, elevation);
                    "fresh"
                }
                Err(Fault::Checksum) => "crc",
                Err(_) => "bus",
            },
            Driver::Bmp280(part) => match part.read_fresh(bus, now_us) {
                Ok(bmp280::Outcome::Fresh(reading)) => {
                    let elevation = part.elevation(&reading);
                    barometer_seen(&mut self.seen, reading.pressure, reading.temperature, elevation);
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
                        self.seen.last = Some(format!("h {heading:.1} r {roll:.1} p {pitch:.1}"));
                        let gravity = sample.accel.iter().map(|axis| axis * axis).sum::<f32>().sqrt();
                        self.seen.view = vec![
                            format!("heading {heading:.1}"),
                            format!("roll {roll:.1}"),
                            format!("pitch {pitch:.1}"),
                            format!("|a| {gravity:.2} g"),
                        ];
                        "live"
                    }
                    bno055::Fusion::Starting => "starting",
                    bno055::Fusion::Stalled | bno055::Fusion::StillStalled => "stalled",
                },
                Err(_) => "bus",
            },
            Driver::Lsm6dso32(part) => lsm6_read(part, bus, now_us, &mut self.seen),
            Driver::Bmi323(part) => match part.read_fresh(bus) {
                Ok((_, sample)) if !sample.is_sample() => "starting",
                Ok((fresh, sample)) if fresh.accel || fresh.rate => {
                    imu_seen(
                        &mut self.seen,
                        sample.accel_g(),
                        sample.rate_degrees_per_second(),
                        now_us,
                    );
                    "fresh"
                }
                Ok(_) => imu_quiet(&mut self.seen, now_us, bmi323::STALE_LIMIT),
                Err(_) => "bus",
            },
            Driver::Bmp581(part) => match part.read_fresh(bus, now_us) {
                Ok(bmp581::Outcome::Fresh(reading)) => {
                    let elevation = part.elevation(&reading);
                    barometer_seen(&mut self.seen, reading.pressure, reading.temperature, elevation);
                    "fresh"
                }
                Ok(bmp581::Outcome::Unchanged) => "unchanged",
                Ok(bmp581::Outcome::Stale) => "stale",
                Ok(bmp581::Outcome::Torn) => "torn",
                Ok(bmp581::Outcome::Implausible(_)) => "implausible",
                Err(_) => "bus",
            },
            Driver::Bmm350(part) => match part.read_fresh(bus, now_us) {
                Ok((Change::Fresh, field)) => {
                    self.seen.last = Some(format!("mag {} {} {}", field.x, field.y, field.z));
                    self.seen.view = vec![
                        "  mag counts".into(),
                        format!("x {:>9}", field.x),
                        format!("y {:>9}", field.y),
                        format!("z {:>9}", field.z),
                    ];
                    "fresh"
                }
                Ok((Change::Unchanged, _)) => "unchanged",
                Ok((Change::Stale, _)) => "stale",
                Err(_) => "bus",
            },
            Driver::Ina226(part) => match part.read(bus) {
                Ok(reading) => {
                    let ina226::Measurement {
                        voltage_mv,
                        current_ma,
                        power_mw,
                    } = reading;
                    self.seen.last = Some(format!("{voltage_mv} mV {current_ma} mA"));
                    self.seen.view = vec![
                        format!("bus {voltage_mv} mV"),
                        format!("current {current_ma} mA"),
                        format!("power {power_mw} mW"),
                    ];
                    "ok"
                }
                Err(_) => "bus",
            },
            Driver::Ina3221(part) => match part.read(bus) {
                Ok(channels) => {
                    let [first, ..] = channels;
                    self.seen.last = Some(format!("ch1 {} mV {} mA", first.bus_mv, first.current_ma));
                    self.seen.view = vec!["ch  bus mV  current mA".into()];
                    self.seen
                        .view
                        .extend(channels.iter().enumerate().map(|(index, channel)| {
                            format!("{} {:>7} {:>11}", index + 1, channel.bus_mv, channel.current_ma)
                        }));
                    "ok"
                }
                Err(_) => "bus",
            },
            Driver::Sdp810(part) => match part.read(bus, delay) {
                Ok(sample) => {
                    let sdp810::Sample {
                        dynamic_pressure,
                        airspeed,
                        temperature,
                        ..
                    } = sample;
                    self.seen.last = Some(format!("q {dynamic_pressure:.2} Pa {temperature:.1} C"));
                    self.seen.view = vec![
                        format!("q {dynamic_pressure:.2} Pa"),
                        format!("airspeed {airspeed:.1} m/s"),
                        format!("{temperature:.1} C"),
                    ];
                    "fresh"
                }
                Err(failure) if matches!(failure.fault, Fault::Checksum) => "crc",
                Err(_) => "bus",
            },
            Driver::Vl53(part) => match part.range(bus) {
                Ok(Ranging::Valid { distance_mm }) => {
                    self.seen.last = Some(format!("{distance_mm} mm"));
                    self.seen.view = vec![format!("distance {distance_mm} mm")];
                    "fresh"
                }
                Ok(Ranging::NotReady) => "unchanged",
                Ok(Ranging::Invalid { .. }) => "no range",
                Err(_) => "bus",
            },
        }
    }
}

impl Part {
    /// The part with its XSHUT on wire 9, driven by `xshut` (a laser's; any other part is left as it is): setup
    /// pulses it, and the self-test proves it silences the part.
    pub fn with_xshut(mut self, xshut: Wire9) -> Part {
        if let Driver::Vl53(part) = &self.driver {
            self.driver = Driver::Vl53(Vl53::new(part.silicon(), &vl53_settings(self.address), Some(xshut)));
        }
        self
    }

    /// One read for the live view ([`live`]).
    pub fn live<B: I2c>(&mut self, bus: &mut B, delay: &mut dyn DelayNs, now_us: u64) -> Vec<String> {
        live(self, bus, delay, now_us)
    }

    /// A barometer's last pressure, Pa (the live view's trace).
    pub fn pressure_pa(&self) -> Option<f32> {
        self.seen.pressure_pa
    }
}

impl<B: I2c> Runs<B> for Part {
    fn name(&self) -> &'static str {
        Part::name(self)
    }

    fn place(&self) -> String {
        format!("0x{:02x}", self.address)
    }

    fn period_ms(&self) -> u32 {
        Part::period_ms(self)
    }

    fn setup(&mut self, bus: &mut B, delay: &mut dyn DelayNs) -> Result<(), String> {
        Part::setup(self, bus, delay)
    }

    fn self_test(&mut self, bus: &mut B, delay: &mut dyn DelayNs, bench: &mut dyn Bench) -> Result<String, String> {
        Part::self_test(self, bus, delay, bench)
    }

    fn identify(&self, bus: &mut B) -> &'static str {
        Part::identify(self, bus)
    }

    fn read(&mut self, bus: &mut B, delay: &mut dyn DelayNs, now_us: u64) -> &'static str {
        Part::read(self, bus, delay, now_us)
    }

    fn last(&self) -> Option<&str> {
        self.seen.last.as_deref()
    }

    fn view(&self) -> &[String] {
        &self.seen.view
    }

    fn pressure_pa(&self) -> Option<f32> {
        self.seen.pressure_pa
    }
}

/// A part on SPI on its flight driver: the LSM6DSO32 through `OverSpi`, on the caller's device (its chip select), no
/// INT1 declared.
pub struct SpiPart {
    /// The driver.
    imu: Lsm6dso32<OverSpi>,
    /// What its reads have shown.
    seen: Seen,
}

impl SpiPart {
    /// The part named `name` (one of [`SPI_PARTS`]); None for one validate does not run on SPI.
    pub fn new(name: &str) -> Option<SpiPart> {
        (name == "lsm6dso32").then(|| SpiPart {
            imu: Lsm6dso32::new(OverSpi, false),
            seen: Seen::default(),
        })
    }
}

impl<B: SpiDevice> Runs<B> for SpiPart {
    fn name(&self) -> &'static str {
        "lsm6dso32"
    }

    fn place(&self) -> String {
        "cs 7".into()
    }

    fn period_ms(&self) -> u32 {
        10
    }

    fn setup(&mut self, bus: &mut B, delay: &mut dyn DelayNs) -> Result<(), String> {
        self.imu.setup(bus, delay).map_err(|fault| fault.to_string())
    }

    fn self_test(&mut self, bus: &mut B, delay: &mut dyn DelayNs, _bench: &mut dyn Bench) -> Result<String, String> {
        lsm6_self_test(&mut self.imu, bus, delay)
    }

    fn identify(&self, bus: &mut B) -> &'static str {
        lsm6_identify(&self.imu, bus)
    }

    fn read(&mut self, bus: &mut B, _delay: &mut dyn DelayNs, now_us: u64) -> &'static str {
        lsm6_read(&mut self.imu, bus, now_us, &mut self.seen)
    }

    fn last(&self) -> Option<&str> {
        self.seen.last.as_deref()
    }

    fn view(&self) -> &[String] {
        &self.seen.view
    }
}

/// One read for the live view: the part's name and the read's verdict, then the last good reading's lines (an IMU's
/// axes, a fusion's attitude, a barometer's pressure, temperature and elevation).
pub fn live<B, P: Runs<B>>(part: &mut P, bus: &mut B, delay: &mut dyn DelayNs, now_us: u64) -> Vec<String> {
    let verdict = part.read(bus, delay, now_us);
    let mut lines = vec![format!("{} {verdict}", part.name())];
    lines.extend(part.view().iter().cloned());
    lines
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

/// validate: the driver's setup, the self-test (`bench` what it needs of proper), then `reads` driver reads at the
/// fleet's period, `now` their microsecond clock. The bus runs at the clock the caller set (the fleet's).
pub fn validate<B, P: Runs<B>>(
    part: &mut P,
    bus: &mut B,
    delay: &mut dyn DelayNs,
    now: &mut dyn FnMut() -> u64,
    bench: &mut dyn Bench,
    reads: u32,
) -> Validation {
    let mut lines = vec![format!("{} {}", part.name(), part.place())];
    let mut reasons = Vec::new();
    if let Err(fault) = part.setup(bus, delay) {
        reasons.push(format!("setup: {fault}"));
        lines.push(format!("setup: {fault}"));
        return finish(Verdict::Reject, reasons, lines, String::new());
    }
    lines.push("setup ok".into());
    match part.self_test(bus, delay, bench) {
        Ok(evidence) => lines.extend(evidence.lines().map(String::from)),
        Err(failure) => {
            reasons.push(format!("self-test: {failure}"));
            lines.extend(failure.split(", ").map(String::from));
        }
    }
    let mut tally = Tally::default();
    for index in 0..reads {
        if index > 0 {
            delay.delay_ms(part.period_ms());
        }
        tally.add(part.read(bus, delay, now()));
    }
    lines.push(format!("{reads} reads:"));
    lines.extend(tally.counts().iter().map(|(name, count)| format!("  {name} {count}")));
    lines.extend(part.last().map(String::from));
    let (verdict, why) = judge(&tally);
    reasons.extend(why);
    let verdict = if reasons.iter().any(|reason| reason.starts_with("self-test")) {
        Verdict::Reject
    } else {
        verdict
    };
    let detail = match part.last() {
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
pub fn step<B, P: Runs<B>>(
    part: &mut P,
    bus: &mut B,
    delay: &mut dyn DelayNs,
    now: &mut dyn FnMut() -> u64,
    rounds: u32,
) -> Tally {
    let mut tally = Tally::default();
    for _ in 0..rounds {
        tally.add(part.identify(bus));
        tally.add(part.read(bus, delay, now()));
    }
    tally
}

/// A clock as the screen shows it: `400k`, `1000k`, and past 1 MHz `5M` (the measured column follows the unit).
pub fn clock_text(hz: u32) -> String {
    if hz > 1_000_000 {
        format!("{}M", hz / 1_000_000)
    } else {
        format!("{}k", hz / 1000)
    }
}

/// The column names over the steps' lines ([`Step::line`]).
pub const STEPS_HEADER: &str = "clock  real faults";

/// One clock step of a tune, as it ran.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Step {
    /// The clock asked for, Hz.
    pub clock_hz: u32,
    /// What its rounds counted.
    pub tally: Tally,
    /// Wedges the bus layer cured during it (each one dropped the rest of the step to the configured clock).
    pub wedges: u32,
    /// The clock SCL really ran at during one round of the step, Hz (None when it was not measured).
    pub measured_hz: Option<u32>,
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

    /// The step on one screen line: the clock asked, the clock measured (kHz, under [`STEPS_HEADER`]'s `real`), the
    /// faults' share, then `clean` or the largest fault: `1000k  833   0.0% clean`.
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
        let measured = self.measured_hz.map_or("   ?".to_string(), |hz| {
            if self.clock_hz > 1_000_000 {
                format!("{:>4.1}", hz as f32 / 1e6)
            } else {
                format!("{:>4}", (hz + 500) / 1000)
            }
        });
        format!(
            "{:>5} {measured} {:>5.1}% {worst}",
            clock_text(self.clock_hz),
            self.fault_percent()
        )
    }
}

/// tune's result: its verdict, the reason, and the page (a line per step, the highest clean step, the advice one step
/// back, its margin over the fleet's clock).
///
/// The highest clean step is the last of the clean run from the lowest step (a clean step above a failed one is luck);
/// the advice is one step below it, as bustune's rule. Pass when the advice is at or above the fleet's clock, marginal
/// when only the highest clean step is, reject when even that is below it.
pub fn tune_report(steps: &[Step], fleet_hz: u32) -> (Verdict, String, Vec<String>) {
    let mut lines: Vec<String> = vec![STEPS_HEADER.to_string()];
    lines.extend(steps.iter().map(Step::line));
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
            format!("clean to {}, advice {}", clock_text(highest), clock_text(advice)),
        )
    } else if highest >= fleet_hz {
        (
            Verdict::Marginal,
            format!(
                "clean to {}: no margin over {}",
                clock_text(highest),
                clock_text(fleet_hz)
            ),
        )
    } else {
        (
            Verdict::Reject,
            format!("clean to {} only, fleet {}", clock_text(highest), clock_text(fleet_hz)),
        )
    };
    lines.push(format!("clean to {}", clock_text(highest)));
    lines.push(format!("advice {}", clock_text(advice)));
    lines.push(format!("fleet {}", clock_text(fleet_hz)));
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
    use drivers::lsm6dso32;
    use drivers::mock::MockBus;

    use super::{Bench, Part, Step, Tally, Verdict, step, tune_report, validate};

    /// A bench with no line and no supply reading.
    struct NoBench;

    impl Bench for NoBench {
        fn line(&mut self) -> Result<bool, String> {
            Err("no line".into())
        }

        fn supply_mv(&self) -> Option<i32> {
            None
        }
    }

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
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            3,
        );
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
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["setup: garbage on every try"]);
        assert_eq!(
            part.self_test(&mut mock.clone(), &mut mock.delay(), &mut NoBench),
            Err("calibration blank".into())
        );
    }

    #[test]
    fn a_part_that_fails_setup_is_rejected_with_the_driver_s_fault() {
        let mock = MockBus::new();
        mock.expect_write_read(0x76, &[CHIP_ID], &[0x60]);
        let mut part = Part::new("bmp280", 0x76).unwrap();
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            5,
        );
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

    /// The BNO055's built-in self-test on the mock, passing: CONFIG read back, the trigger, the wait, the results,
    /// the re-arm into NDOF.
    fn bno055_built_in_test(mock: &MockBus) {
        use drivers::bno055::{BUILT_IN_TEST_MS, SYS_ERR, SYS_TRIGGER};
        mock.expect_write_read(0x28, &[SYS_ERR], &[0]);
        mock.expect_write(0x28, &[OPR_MODE, MODE_CONFIG]);
        mock.expect_delay_ms(MODE_SETTLE_MS);
        mock.expect_write_read(0x28, &[OPR_MODE], &[0x10]);
        mock.expect_write(0x28, &[SYS_TRIGGER, 0x01]);
        mock.expect_delay_ms(BUILT_IN_TEST_MS);
        mock.expect_write_read(0x28, &[SYS_ERR], &[0]);
        mock.expect_write_read(0x28, &[ST_RESULT], &[SELF_TEST_PASSED]);
        mock.expect_write(0x28, &[OPR_MODE, MODE_CONFIG]);
        mock.expect_delay_ms(MODE_SETTLE_MS);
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
        bno055_built_in_test(&mock);
        mock.expect_write_read(0x28, &[0x08], &block(0));
        mock.expect_delay_ms(20);
        mock.expect_write_read(0x28, &[0x08], &block(160));
        let mut part = Part::new("bno055", 0x28).unwrap();
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            2,
        );
        mock.done();
        // the restarted fusion's zero Euler is "starting", not a fault
        assert_eq!(validation.verdict, Verdict::Pass, "{validation:?}");
        assert!(validation.lines.contains(&"post 0f".to_string()));
        assert!(
            validation.lines.contains(&"bist ok 0f".to_string()),
            "{:?}",
            validation.lines
        );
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
        let validation = validate(
            &mut part,
            &mut failing.clone(),
            &mut failing.delay(),
            &mut clock(),
            &mut NoBench,
            1,
        );
        failing.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["self-test: post 0b: gyroscope"]);
    }

    #[test]
    fn a_fusion_that_never_starts_is_rejected() {
        let mock = MockBus::new();
        bno055_setup(&mock);
        mock.expect_write_read(0x28, &[ST_RESULT], &[SELF_TEST_PASSED]);
        bno055_built_in_test(&mock);
        mock.expect_write_read(0x28, &[0x08], &block(0));
        let mut part = Part::new("bno055", 0x28).unwrap();
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["no good read in 1"]);
    }

    /// The LSM6DSO32's I2C address in these tests.
    const IMU: u8 = 0x6A;

    /// The LSM6DSO32's write-then-verify bring-up and flight configuration on the mock.
    fn lsm6_bring_up(mock: &MockBus) {
        let (register, value) = lsm6dso32::PIN_INTERFACE;
        mock.expect_write(IMU, &[register, value]);
        mock.expect_write_read(IMU, &[lsm6dso32::WHO_AM_I], &[0x6C]);
        for (register, value) in lsm6dso32::CONFIGURATION {
            mock.expect_write(IMU, &[register, value]);
        }
    }

    /// One self-test phase on the mock: its flag at once, a discarded sample, five samples `counts`.
    fn lsm6_phase(mock: &MockBus, flag: u8, output: u8, counts: [i16; 3]) {
        let mut bytes = [0u8; 6];
        for (axis, count) in counts.iter().enumerate() {
            bytes[2 * axis..2 * axis + 2].copy_from_slice(&count.to_le_bytes());
        }
        for _ in 0..6 {
            mock.expect_write_read(IMU, &[lsm6dso32::STATUS_REG], &[flag]);
            mock.expect_write_read(IMU, &[output], &bytes);
        }
    }

    /// ST's self-test on a still DSO32 (1 g on z, ~400 mg and ~300 dps of force an axis), then the bring-up again.
    fn lsm6_self_test(mock: &MockBus) {
        use lsm6dso32::{CTRL1_XL, CTRL2_G, CTRL5_C, OUTX_L_A, OUTX_L_G, PIN_INTERFACE};
        mock.expect_write(IMU, &[PIN_INTERFACE.0, PIN_INTERFACE.1]);
        mock.expect_write(IMU, &[CTRL2_G, 0]);
        mock.expect_write(IMU, &[CTRL5_C, 0]);
        mock.expect_write(IMU, &[CTRL1_XL, 0x30]);
        mock.expect_delay_ms(100);
        lsm6_phase(mock, 0x01, OUTX_L_A, [10, -20, 8197]);
        mock.expect_write(IMU, &[CTRL5_C, 0x01]);
        mock.expect_delay_ms(100);
        lsm6_phase(mock, 0x01, OUTX_L_A, [3289, 3259, 11476]);
        mock.expect_write(IMU, &[CTRL5_C, 0]);
        mock.expect_write(IMU, &[CTRL1_XL, 0]);
        mock.expect_write(IMU, &[CTRL2_G, 0x5C]);
        mock.expect_delay_ms(100);
        lsm6_phase(mock, 0x02, OUTX_L_G, [3, -2, 1]);
        mock.expect_write(IMU, &[CTRL5_C, 0x04]);
        mock.expect_delay_ms(100);
        lsm6_phase(mock, 0x02, OUTX_L_G, [4289, 4284, 4287]);
        mock.expect_write(IMU, &[CTRL5_C, 0]);
        mock.expect_write(IMU, &[CTRL2_G, 0]);
        mock.expect_write(IMU, &[CTRL5_C, 0]);
        lsm6_bring_up(mock);
    }

    /// One LSM6DSO32 status burst on the mock: `status`, then the gyro and accel counts.
    fn lsm6_burst(mock: &MockBus, status: u8, gyro: [i16; 3], accel: [i16; 3]) {
        let mut frame = [0u8; 16];
        frame[0] = status;
        for (index, word) in gyro.iter().chain(accel.iter()).enumerate() {
            frame[4 + 2 * index..6 + 2 * index].copy_from_slice(&word.to_le_bytes());
        }
        mock.expect_write_read(IMU, &[lsm6dso32::STATUS_REG], &frame);
    }

    #[test]
    fn a_still_lsm6dso32_passes_its_self_test_and_its_reads() {
        let mock = MockBus::new();
        lsm6_bring_up(&mock);
        lsm6_self_test(&mock);
        lsm6_burst(&mock, 0x03, [3, -2, 1], [5, -7, 1025]);
        mock.expect_delay_ms(10);
        lsm6_burst(&mock, 0x00, [3, -2, 1], [5, -7, 1025]);
        let mut part = Part::new("lsm6dso32", IMU).unwrap();
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            2,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Pass, "{validation:?}");
        assert!(
            validation.lines.contains(&"gravity 1.00 g".to_string()),
            "{:?}",
            validation.lines
        );
        assert!(
            validation.lines.contains(&"a 0.00 -0.01 1.00 g".to_string()),
            "{:?}",
            validation.lines
        );
        assert_eq!(validation.detail, "fresh 1 unchanged 1; a 0.00 -0.01 1.00 g");
        assert!(
            validation.lines.iter().all(|line| line.len() <= crate::screen::COLUMNS),
            "{:?}",
            validation.lines
        );
    }

    #[test]
    fn the_live_view_shows_the_last_good_reading_under_the_read_s_verdict() {
        let mock = MockBus::new();
        lsm6_burst(&mock, 0x03, [10, -20, 0], [5, -7, 1025]);
        lsm6_burst(&mock, 0x00, [10, -20, 0], [5, -7, 1025]);
        let mut part = Part::new("lsm6dso32", IMU).unwrap();
        let first = part.live(&mut mock.clone(), &mut mock.delay(), 10_000);
        assert_eq!(
            first,
            [
                "lsm6dso32 fresh",
                "  accel g  gyro dps",
                "x    0.00       0.7",
                "y   -0.01      -1.4",
                "z    1.00       0.0"
            ]
        );
        // NEGATIVE: a read with nothing new keeps the reading and says so
        let second = part.live(&mut mock.clone(), &mut mock.delay(), 20_000);
        mock.done();
        assert_eq!(second[0], "lsm6dso32 unchanged");
        assert_eq!(second[1..], first[1..]);
        assert!(first.iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    #[test]
    fn an_lsm6dso32_with_no_new_conversion_past_three_ticks_is_stale_and_zeros_implausible() {
        let mock = MockBus::new();
        lsm6_burst(&mock, 0x03, [3, -2, 1], [5, -7, 1025]);
        for _ in 0..4 {
            lsm6_burst(&mock, 0x00, [3, -2, 1], [5, -7, 1025]);
        }
        lsm6_burst(&mock, 0x03, [0, 0, 0], [0, 0, 0]);
        let mut part = Part::new("lsm6dso32", IMU).unwrap();
        let mut now = clock();
        let verdicts: Vec<&str> = (0..6)
            .map(|_| part.read(&mut mock.clone(), &mut mock.delay(), now()))
            .collect();
        mock.done();
        // reads 10 ms apart: 10, 20, 30 ms quiet are the firmware's three ticks; 40 is past them
        assert_eq!(
            verdicts,
            ["fresh", "unchanged", "unchanged", "unchanged", "stale", "implausible"]
        );
    }

    /// An ICP-10111 word answer: the word and its CRC.
    fn icp_word(value: i16) -> [u8; 3] {
        let [high, low] = value.to_be_bytes();
        [high, low, drivers::commons::sensirion_crc8(high, low)]
    }

    /// A captured ICP-10111 frame (the drivers' tests' LIVE): ~1005 hPa, its CRCs good.
    const ICP_FRAME: [u8; 9] = [0xAE, 0x54, 0xA9, 0x3D, 0x00, 0x73, 0x6E, 0x7A, 0x9A];

    /// The ICP-10111's id and OTP reads on the mock.
    fn icp_identity_and_otp(mock: &MockBus) {
        use drivers::icp10111::{OTP_READ, OTP_UNLOCK, READ_ID};
        mock.expect_write(0x63, &READ_ID).expect_read(0x63, &icp_word(0x0848));
        mock.expect_write(0x63, &OTP_UNLOCK);
        for constant in [211, 371, 553, 3833] {
            mock.expect_write(0x63, &OTP_READ)
                .expect_read(0x63, &icp_word(constant));
        }
    }

    /// One ICP-10111 conversion on the mock: the command, its wait, `frame`.
    fn icp_conversion(mock: &MockBus, frame: &[u8; 9]) {
        use drivers::icp10111::{MEASURE, MEASURE_MS};
        mock.expect_write(0x63, &MEASURE)
            .expect_delay_ms(MEASURE_MS)
            .expect_read(0x63, frame);
    }

    #[test]
    fn an_icp10111_passes_on_its_driver_with_every_word_s_crc_checked() {
        let mock = MockBus::new();
        // setup's first touch is an id read of its own, then the checked one with the OTP
        mock.expect_write(0x63, &drivers::icp10111::READ_ID)
            .expect_read(0x63, &icp_word(0x0848));
        icp_identity_and_otp(&mock);
        for _ in 0..drivers::icp10111::GROUND_SAMPLES {
            icp_conversion(&mock, &ICP_FRAME);
        }
        icp_identity_and_otp(&mock);
        icp_conversion(&mock, &ICP_FRAME);
        mock.expect_delay_ms(10);
        let mut torn = ICP_FRAME;
        torn[4] ^= 0x01;
        icp_conversion(&mock, &torn);
        let mut part = Part::new("icp10111", 0x63).unwrap();
        assert_eq!(part.fleet_hz(), 100_000, "the ICP-10111 flies on i2c:1 at 100 kHz");
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            2,
        );
        mock.done();
        assert!(
            validation.lines.contains(&"id 0848 crc ok".to_string()),
            "{:?}",
            validation.lines
        );
        assert!(validation.lines.contains(&"otp words crc ok".to_string()));
        // NEGATIVE: the second frame's flipped bit is a crc fault: one in two reads rejects
        assert_eq!(validation.detail.split(';').next(), Some("fresh 1 crc 1"));
        assert_eq!(validation.verdict, Verdict::Reject);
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
        let tally = step(&mut part, &mut mock.clone(), &mut mock.delay(), &mut clock(), 2);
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
            measured_hz: Some(khz * 900),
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
        assert_eq!(lines[1], "clock  real faults");
        assert_eq!(lines[2], " 100k   90   0.0% clean");
        assert_eq!(lines[6], " 800k  720  12.5% wedge 1");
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
        assert_eq!(lines[3], " 100k   90 100.0% wedge 3");
    }

    /// A scripted LSM6DSO32 on SPI: each frame answered as the part would (WHO_AM_I, the status burst), writes taken.
    struct SpiImu {
        /// The status bursts answered in turn: (status, gyro, accel).
        bursts: std::collections::VecDeque<(u8, [i16; 3], [i16; 3])>,
    }

    impl embedded_hal::spi::ErrorType for SpiImu {
        type Error = core::convert::Infallible;
    }

    impl embedded_hal::spi::SpiDevice for SpiImu {
        fn transaction(&mut self, operations: &mut [embedded_hal::spi::Operation<'_, u8>]) -> Result<(), Self::Error> {
            use embedded_hal::spi::Operation;
            let mut register = None;
            for operation in operations {
                match operation {
                    Operation::Write(bytes) => register = register.or(Some(bytes[0])),
                    Operation::Read(buffer) => match register {
                        Some(0x8F) => buffer[0] = 0x6C,
                        Some(0x9E) => {
                            let (status, gyro, accel) = self.bursts.pop_front().unwrap_or((0, [0; 3], [0; 3]));
                            buffer.fill(0);
                            buffer[0] = status;
                            for (index, word) in gyro.iter().chain(accel.iter()).enumerate() {
                                buffer[4 + 2 * index..6 + 2 * index].copy_from_slice(&word.to_le_bytes());
                            }
                        }
                        _ => buffer.fill(0),
                    },
                    _ => {}
                }
            }
            Ok(())
        }
    }

    #[test]
    fn the_spi_part_runs_the_same_steps_through_the_driver_s_spi_window() {
        let mut imu = SpiImu {
            bursts: [(0x03, [3, -2, 1], [5, -7, 1025]), (0x00, [3, -2, 1], [5, -7, 1025])].into(),
        };
        let mut part = super::SpiPart::new("lsm6dso32").unwrap();
        assert!(
            super::SpiPart::new("bmp280").is_none(),
            "only the LSM6DSO32 runs on SPI"
        );
        let tally = step(
            &mut part,
            &mut imu,
            &mut drivers::mock::MockBus::new().delay(),
            &mut clock(),
            2,
        );
        assert_eq!(tally.text(), "id 2 fresh 1 unchanged 1");
        assert_eq!(super::Runs::<SpiImu>::place(&part), "cs 7");
        assert_eq!(super::Runs::<SpiImu>::last(&part), Some("a 0.00 -0.01 1.00 g"));
    }

    #[test]
    fn spi_steps_read_in_mhz_and_i2c_steps_in_khz() {
        assert_eq!(super::clock_text(400_000), "400k");
        assert_eq!(super::clock_text(1_000_000), "1000k");
        assert_eq!(super::clock_text(26_000_000), "26M");
        let step = Step {
            clock_hz: 10_000_000,
            tally: Tally::default(),
            wedges: 0,
            measured_hz: Some(9_876_543),
        };
        assert!(step.line().starts_with("  10M  9.9"), "{}", step.line());
    }

    #[test]
    fn the_pressure_trace_keeps_the_window_with_a_floor_under_its_span() {
        let mut trace = super::PressureTrace::default();
        assert!(trace.bars().is_empty());
        for pressure in [101_700.0, 101_701.0, 101_702.0] {
            trace.push(pressure);
        }
        // a 2 Pa wobble on the 20 Pa floor stays low; the lowest still shows a sliver
        assert_eq!(trace.bars(), [31, 81, 131]);
        assert_eq!(trace.span_line().as_deref(), Some("trace span 20 Pa"));
        // a 1.5 m lift (~18 Pa down) inside a 40 Pa window: the scale follows the window
        trace.push(101_660.0);
        assert_eq!(trace.span_line().as_deref(), Some("trace span 42 Pa"));
        // NEGATIVE: the window never grows past its columns
        for _ in 0..300 {
            trace.push(101_700.0);
        }
        assert_eq!(trace.bars().len(), super::PRESSURE_SAMPLES);
        assert_eq!(
            trace.span_line().as_deref(),
            Some("trace span 20 Pa"),
            "the lift scrolled out"
        );
    }

    /// A bench whose wire 8 is the mock's pin, its 3.3 V reading `supply_mv`.
    struct MockBench {
        /// The mock's pin, read as the line.
        pin: drivers::mock::MockPin,
        /// proper's own 3.3 V reading, mV.
        supply_mv: Option<i32>,
    }

    impl Bench for MockBench {
        fn line(&mut self) -> Result<bool, String> {
            embedded_hal::digital::InputPin::is_high(&mut self.pin).map_err(|_| "pin".to_string())
        }

        fn supply_mv(&self) -> Option<i32> {
            self.supply_mv
        }
    }

    /// The INA226's validate on the mock, its fleet setup through its first read: the line answering `levels` (idle,
    /// forced, released), the bus voltage register `vbus`.
    fn ina226_script(mock: &MockBus, levels: [bool; 3], vbus: u16) {
        // setup: the die, CONFIGURATION, CALIBRATION 3355 (5 A on 10 mOhm), the 3 A trip and SOL
        mock.expect_write_read(0x40, &[0xFF], &[0x22, 0x60])
            .expect_write(0x40, &[0x00, 0x43, 0x27])
            .expect_write(0x40, &[0x05, 0x0D, 0x1B])
            .expect_write(0x40, &[0x07, 0x2E, 0xE0])
            .expect_write(0x40, &[0x06, 0x80, 0x00]);
        // the registers
        mock.expect_write_read(0x40, &[0xFE], &[0x54, 0x49])
            .expect_write_read(0x40, &[0xFF], &[0x22, 0x60])
            .expect_write_read(0x40, &[0x00], &[0x43, 0x27])
            .expect_write_read(0x40, &[0x05], &[0x0D, 0x1B]);
        // the ALERT line: off, forced by the bus-under condition at 40.96 V, off; the trip armed again
        mock.expect_write(0x40, &[0x06, 0x00, 0x00])
            .expect_write_read(0x40, &[0x06], &[0x00, 0x00])
            .expect_level(levels[0])
            .expect_write(0x40, &[0x07, 0x7F, 0xFF])
            .expect_write(0x40, &[0x06, 0x10, 0x00])
            .expect_delay_ms(20)
            .expect_level(levels[1])
            .expect_write(0x40, &[0x06, 0x00, 0x00])
            .expect_write_read(0x40, &[0x06], &[0x00, 0x00])
            .expect_level(levels[2])
            .expect_write(0x40, &[0x07, 0x2E, 0xE0])
            .expect_write(0x40, &[0x06, 0x80, 0x00]);
        ina226_read(mock, vbus);
    }

    /// One INA226 read on the mock: bus voltage, current, power.
    fn ina226_read(mock: &MockBus, vbus: u16) {
        mock.expect_write_read(0x40, &[0x02], &vbus.to_be_bytes())
            .expect_write_read(0x40, &[0x04], &[0x00, 0x00])
            .expect_write_read(0x40, &[0x03], &[0x00, 0x00]);
    }

    #[test]
    fn an_ina226_passes_on_its_registers_its_alert_line_and_proper_s_own_supply() {
        let mock = MockBus::new();
        // 0x0A48 = 2632 x 1.25 mV = 3290 mV, as proper reads its 3.3 V
        ina226_script(&mock, [true, false, true], 0x0A48);
        ina226_read(&mock, 0x0A48);
        mock.expect_delay_ms(drivers::ina226::DEFAULT_PERIOD_MS);
        ina226_read(&mock, 0x0A48);
        let mut part = Part::new("ina226", 0x40).unwrap();
        let mut bench = MockBench {
            pin: mock.pin(),
            supply_mv: Some(3290),
        };
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut bench,
            2,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Pass, "{:?}", validation.lines);
        assert!(validation.lines.contains(&"alert line ok".to_string()));
        assert!(validation.lines.contains(&"vbus 3290, proper 3290".to_string()));
        assert_eq!(validation.detail, "ok 2; 3290 mV 0 mA");
        assert!(validation.lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    #[test]
    fn an_ina226_whose_alert_never_drops_or_whose_bus_voltage_is_off_is_rejected() {
        // NEGATIVE: the line never low; the bus voltage 3000 mV against proper's 3290
        let mock = MockBus::new();
        ina226_script(&mock, [true, true, true], 0x0960);
        ina226_read(&mock, 0x0960);
        let mut part = Part::new("ina226", 0x40).unwrap();
        let mut bench = MockBench {
            pin: mock.pin(),
            supply_mv: Some(3290),
        };
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut bench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(
            validation.reasons,
            ["self-test: alert never low (wired?), vbus 3000 vs 3290 mV"]
        );
        // an unwired VBS reads ~0: told, not judged
        let mock = MockBus::new();
        ina226_script(&mock, [true, false, true], 0x0004);
        ina226_read(&mock, 0x0004);
        let mut part = Part::new("ina226", 0x40).unwrap();
        let mut bench = MockBench {
            pin: mock.pin(),
            supply_mv: Some(3290),
        };
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut bench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Pass);
        assert!(validation.lines.contains(&"vbus open (5 mV)".to_string()));
    }

    /// The INA3221's validate on the mock, setup through its first read: the line answering `levels` (idle, forced,
    /// released), channel 1's bus voltage register `bus_voltage`.
    fn ina3221_script(mock: &MockBus, levels: [bool; 3], bus_voltage: u16) {
        mock.expect_write_read(0x40, &[0xFF], &[0x32, 0x20])
            .expect_write(0x40, &[0x00, 0x73, 0x27])
            .expect_write_read(0x40, &[0xFE], &[0x54, 0x49])
            .expect_write_read(0x40, &[0xFF], &[0x32, 0x20])
            .expect_write_read(0x40, &[0x00], &[0x73, 0x27])
            .expect_write_read(0x40, &[0x0F], &[0x00, 0x02])
            .expect_level(levels[0])
            .expect_write(0x40, &[0x07, 0x80, 0x00])
            .expect_delay_ms(60)
            .expect_level(levels[1])
            .expect_write(0x40, &[0x07, 0x7F, 0xF8])
            .expect_delay_ms(60)
            .expect_write_read(0x40, &[0x0F], &[0x02, 0x02])
            .expect_level(levels[2])
            .expect_write(0x40, &[0x07, 0x7F, 0xF8]);
        ina3221_read(mock, bus_voltage);
    }

    /// One INA3221 read on the mock: each channel's shunt, then bus; channel 1's bus `bus_voltage`, the rest 0.
    fn ina3221_read(mock: &MockBus, bus_voltage: u16) {
        for (index, (shunt, bus)) in [(0x01u8, 0x02u8), (0x03, 0x04), (0x05, 0x06)].into_iter().enumerate() {
            let word = if index == 0 { bus_voltage } else { 0 };
            mock.expect_write_read(0x40, &[shunt], &[0x00, 0x00])
                .expect_write_read(0x40, &[bus], &word.to_be_bytes());
        }
    }

    #[test]
    fn an_ina3221_passes_on_its_registers_its_critical_line_and_channel_one_s_supply() {
        let mock = MockBus::new();
        // 0x0CD8 >> 3 = 411 steps of 8 mV: 3288 mV, against proper's 3290
        ina3221_script(&mock, [true, false, true], 0x0CD8);
        ina3221_read(&mock, 0x0CD8);
        let mut part = Part::new("ina3221", 0x40).unwrap();
        let mut bench = MockBench {
            pin: mock.pin(),
            supply_mv: Some(3290),
        };
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut bench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Pass, "{:?}", validation.lines);
        assert!(validation.lines.contains(&"critical line ok".to_string()));
        assert!(validation.lines.contains(&"bus mV 3288 - -".to_string()));
        assert!(validation.lines.contains(&"proper 3290 mV".to_string()));
        assert_eq!(validation.detail, "ok 1; ch1 3288 mV 0 mA");
        assert!(validation.lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
        // NEGATIVE: the CRITICAL line never low, channel 1 at 3000 mV against proper's 3290
        let mock = MockBus::new();
        ina3221_script(&mock, [true, true, true], 0x0BB8);
        ina3221_read(&mock, 0x0BB8);
        let mut part = Part::new("ina3221", 0x40).unwrap();
        let mut bench = MockBench {
            pin: mock.pin(),
            supply_mv: Some(3290),
        };
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut bench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(
            validation.reasons,
            ["self-test: critical never low (wired?), ch1 3000 vs 3290 mV"]
        );
    }

    /// A whole VL53L1X bring-up on the mock (its boot, id, block, polarity 1, the VHV cycle, continuous ranging).
    fn vl53_bring_up(mock: &MockBus) {
        let mut block = vec![0x00, 0x2D];
        block.extend_from_slice(&drivers::vl53l1x::DEFAULT_CONFIGURATION);
        mock.expect_delay_ms(2)
            .expect_write_read(0x29, &[0x00, 0xE5], &[0x03])
            .expect_write_read(0x29, &[0x01, 0x0F], &[0xEA, 0xCC])
            .expect_write(0x29, &block)
            .expect_write_read(0x29, &[0x00, 0x30], &[0x01])
            .expect_write(0x29, &[0x00, 0x87, 0x40])
            .expect_write_read(0x29, &[0x00, 0x31], &[0x01])
            .expect_write(0x29, &[0x00, 0x86, 0x01])
            .expect_write(0x29, &[0x00, 0x87, 0x00])
            .expect_write(0x29, &[0x00, 0x08, 0x09])
            .expect_write(0x29, &[0x00, 0x0B, 0x00])
            .expect_write(0x29, &[0x00, 0x87, 0x40]);
    }

    /// The XSHUT pulse and the bring-up after it.
    fn vl53_pulsed_bring_up(mock: &MockBus) {
        mock.expect_pin(false).expect_delay_ms(2).expect_pin(true);
        vl53_bring_up(mock);
    }

    /// A laser with its XSHUT on the mock's pin.
    fn wired_laser(mock: &MockBus) -> Part {
        let mut pin = mock.pin();
        Part::new("vl53l1x", 0x29)
            .unwrap()
            .with_xshut(super::Wire9::new(move |high| {
                let driven = if high {
                    embedded_hal::digital::OutputPin::set_high(&mut pin)
                } else {
                    embedded_hal::digital::OutputPin::set_low(&mut pin)
                };
                driven.map_err(|_| "pin".to_string())
            }))
    }

    /// The laser's self-test up to its range: XSHUT silencing it, the bring-up again, GPIO1 following a measurement.
    fn vl53_lines(mock: &MockBus) {
        vl53_pulsed_bring_up(mock);
        mock.expect_pin(false)
            .expect_delay_ms(2)
            .expect_write_read(0x29, &[0x01, 0x0F], &[0xEA, 0xCC])
            .then_fail();
        vl53_pulsed_bring_up(mock);
        mock.expect_write_read(0x29, &[0x00, 0x31], &[0x01])
            .expect_level(true)
            .expect_write(0x29, &[0x00, 0x86, 0x01])
            .expect_level(false);
    }

    #[test]
    fn a_laser_passes_on_its_xshut_its_gpio1_and_a_valid_range() {
        let mock = MockBus::new();
        vl53_lines(&mock);
        // a valid range: status 0x09 (ULD 0), 300 mm
        mock.expect_write_read(0x29, &[0x00, 0x31], &[0x01])
            .expect_write_read(0x29, &[0x00, 0x89], &[0x09])
            .expect_write_read(0x29, &[0x00, 0x96], &[0x01, 0x2C])
            .expect_write(0x29, &[0x00, 0x86, 0x01]);
        // one validate read: nothing new yet
        mock.expect_write_read(0x29, &[0x00, 0x31], &[0x00]);
        let mut part = wired_laser(&mock);
        let mut bench = MockBench {
            pin: mock.pin(),
            supply_mv: Some(3290),
        };
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut bench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Pass, "{:?}", validation.lines);
        for line in ["xshut silences it", "gpio1 line ok", "range 300 mm"] {
            assert!(
                validation.lines.contains(&line.to_string()),
                "{line}: {:?}",
                validation.lines
            );
        }
        assert_eq!(part.fleet_hz(), 100_000);
    }

    #[test]
    fn a_laser_with_nothing_in_reach_is_rejected() {
        // NEGATIVE: no valid range in ~2 s (nothing in front, or a dead emitter)
        let mock = MockBus::new();
        vl53_lines(&mock);
        for _ in 0..100 {
            mock.expect_write_read(0x29, &[0x00, 0x31], &[0x00]).expect_delay_ms(20);
        }
        mock.expect_write_read(0x29, &[0x00, 0x31], &[0x00]);
        let mut part = wired_laser(&mock);
        let mut bench = MockBench {
            pin: mock.pin(),
            supply_mv: None,
        };
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut bench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["self-test: no valid range (target?)"]);
    }

    /// An SDP810 word triple: the word and its CRC.
    fn sdp_word(word: u16) -> [u8; 3] {
        let [high, low] = word.to_be_bytes();
        [high, low, drivers::commons::sensirion_crc8(high, low)]
    }

    /// An SDP810 stream frame: `pressure` counts, 25 C, `scale`.
    fn sdp_frame(pressure: i16, scale: u16) -> Vec<u8> {
        [pressure as u16, 5000, scale].into_iter().flat_map(sdp_word).collect()
    }

    /// The SDP810's setup and self-test on the mock: the stream started (`scale`), the product id `product` read
    /// with the stream stopped, the stream started again.
    fn sdp_setup_and_self_test(mock: &MockBus, product: u32, scale: u16) {
        use drivers::sdp810::{COMMAND_PRODUCT, COMMAND_START, COMMAND_STOP, FIRST_RESULT_MS, STOP_SETTLE_MS};
        let start = |mock: &MockBus| {
            mock.expect_write(0x25, &COMMAND_STOP)
                .expect_delay_ms(STOP_SETTLE_MS)
                .expect_write(0x25, &COMMAND_START)
                .expect_delay_ms(FIRST_RESULT_MS)
                .expect_read(0x25, &sdp_frame(3, scale));
        };
        start(mock);
        let answer: Vec<u8> = [(product >> 16) as u16, product as u16, 0x00AB, 0xCDEF, 0x0123, 0x4567]
            .into_iter()
            .flat_map(sdp_word)
            .collect();
        mock.expect_write(0x25, &COMMAND_STOP)
            .expect_delay_ms(STOP_SETTLE_MS)
            .expect_write(0x25, &COMMAND_PRODUCT[0])
            .expect_write(0x25, &COMMAND_PRODUCT[1])
            .expect_read(0x25, &answer);
        start(mock);
    }

    #[test]
    fn an_sdp810_passes_on_its_product_id_its_scale_and_its_reads() {
        let mock = MockBus::new();
        sdp_setup_and_self_test(&mock, 0x0302_0A01, 60);
        // two reads 20 ms apart, the pressure 0.10 Pa (6 counts at 60 a Pa)
        mock.expect_read(0x25, &sdp_frame(6, 60))
            .expect_delay_ms(20)
            .expect_read(0x25, &sdp_frame(6, 60));
        let mut part = Part::new("sdp810", 0x25).unwrap();
        assert_eq!(
            (part.fleet_hz(), part.period_ms()),
            (100_000, 20),
            "TMS-8's i2c:1 and its period"
        );
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            2,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Pass, "{:?}", validation.lines);
        for line in ["sdp810-500pa 03020a01", "serial 00abcdef01234567", "scale 60, crcs ok"] {
            assert!(
                validation.lines.contains(&line.to_string()),
                "{line}: {:?}",
                validation.lines
            );
        }
        assert_eq!(validation.detail, "fresh 2; q 0.10 Pa 25.0 C");
        assert!(validation.lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    #[test]
    fn an_sdp810_scaled_for_the_other_range_or_failing_its_crcs_is_rejected() {
        // NEGATIVE: a -500 Pa part streaming the -125 Pa scale (every pressure off 4x): the self-test rejects
        let mock = MockBus::new();
        sdp_setup_and_self_test(&mock, 0x0302_0A01, 240);
        mock.expect_read(0x25, &sdp_frame(6, 240));
        let mut part = Part::new("sdp810", 0x25).unwrap();
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            1,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["self-test: scale 240 for an sdp810-500pa"]);
        // NEGATIVE: every read's frame corrupt: no good read rejects, the CRCs counted
        let mock = MockBus::new();
        sdp_setup_and_self_test(&mock, 0x0302_0A01, 60);
        let mut corrupt = sdp_frame(6, 60);
        corrupt[2] ^= 0x01;
        mock.expect_read(0x25, &corrupt)
            .expect_delay_ms(20)
            .expect_read(0x25, &corrupt);
        let mut part = Part::new("sdp810", 0x25).unwrap();
        let validation = validate(
            &mut part,
            &mut mock.clone(),
            &mut mock.delay(),
            &mut clock(),
            &mut NoBench,
            2,
        );
        mock.done();
        assert_eq!(validation.verdict, Verdict::Reject);
        assert_eq!(validation.reasons, ["no good read in 2"]);
        assert!(
            validation.lines.contains(&"  crc 2".to_string()),
            "{:?}",
            validation.lines
        );
    }

    #[test]
    fn every_part_validate_runs_can_be_named_on_the_console() {
        // NEGATIVE: a part on any list but not on the console's could not be named (the INA226, the INA3221, the
        // lasers and the servos once were not)
        for part in super::PARTS
            .iter()
            .chain(super::SPI_PARTS.iter())
            .chain(crate::servo::SERVOS.iter())
            .chain(["any", "sdcard"].iter())
        {
            assert!(super::PART_CHOICES.contains(part), "{part} missing from PART_CHOICES");
        }
    }
}
