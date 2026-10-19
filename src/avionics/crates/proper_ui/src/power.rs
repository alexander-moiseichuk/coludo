//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's power meter (doc/specs/proper.md "Power and measurement", "Power reporting"): the INA226's current made
//! true, the part's own volts, and what the part drew since it was plugged in.
//!
//! - **The calibration** is two numbers: the zero (`power zero`, the INA226's own offset with J1 empty) and the
//!   current trim (`power trim ohms=`, from a measured resistor: the first board's shunt path reads x1.137, its header
//!   pins and solder counted with the R100).
//! - **The resolution**: one INA226 step is 25 uA on the R100, and its own offset is about one step, so a current
//!   under [`RESOLVED_UA`] cannot be told from nothing (a 326 kOhm on 3.3 V, 10 uA, read as 14): it shows as
//!   `<0.10mA`, and it neither plugs a part in nor proves a wire.
//! - **The part's volts** are its supply less the shunt path's drop, which lifts its ground: 0.1 mV per mA.
//! - **A plug-in** is the current rising past [`RESOLVED_UA`]; it starts the figures afresh: now, min, average, max,
//!   the peak in the first [`PLUG_PEAK_MS`], the charge and the energy, and the [`Trace`]. Under the threshold for
//!   [`UNPLUG_MS`] is an unplug; the figures stay for reading until the next part.

/// A trim's unit: parts per million.
pub const PPM: i64 = 1_000_000;

/// The smallest current proper tells from nothing (4 INA226 steps), uA.
pub const RESOLVED_UA: i32 = 100;

/// Below [`RESOLVED_UA`] this long, the part is taken as unplugged, ms.
pub const UNPLUG_MS: u32 = 500;

/// The plug-in's peak is the largest reading this long after it, ms.
pub const PLUG_PEAK_MS: u32 = 200;

/// A gap longer than this between two readings is integrated as this long (a stall must not book phantom energy),
/// ms.
const LONGEST_STEP_MS: u32 = 100;

/// The current a trim's load must draw for a 1 % trim (80 steps), uA.
pub const TRIM_LEAST_UA: i32 = 2000;

/// The current trim's farthest from 1, ppm: the first board's x0.88 is inside, a wrong `ohms=` is not.
pub const CURRENT_TRIM_MOST: i64 = 250_000;

/// A divider's trim farthest from 1, ppm (a wrong probe point past it).
pub const VOLTAGE_TRIM_MOST: i64 = 50_000;

/// A zero past this is a part still drawing, not the INA226's offset, uA.
pub const ZERO_MOST_UA: i32 = 250;

/// The INA226's correction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calibration {
    /// The INA226's own reading with nothing plugged in, uA.
    pub zero_ua: i32,
    /// The current trim, ppm: the true current over the zeroed reading.
    pub current_ppm: i64,
}

impl Default for Calibration {
    fn default() -> Calibration {
        Calibration {
            zero_ua: 0,
            current_ppm: PPM,
        }
    }
}

impl Calibration {
    /// The true current for the INA226's reading.
    pub fn current_ua(&self, raw_ua: i32) -> i32 {
        (i64::from(raw_ua - self.zero_ua) * self.current_ppm / PPM) as i32
    }

    /// The INA226's own milliamps at a true current (the scale its alert limit is written in).
    pub fn raw_ma(&self, true_ma: i64) -> i64 {
        true_ma * PPM / self.current_ppm
    }
}

/// The part's own volts: its supply less the drop the INA226's reading says the shunt path lifts its ground by
/// (0.1 Ohm by the calibration: 1 mV per 10 mA of reading).
pub fn part_mv(supply_mv: i32, raw_ua: i32) -> i32 {
    supply_mv - raw_ua / 10_000
}

/// A current as the screen shows it: `<0.10mA` under [`RESOLVED_UA`].
pub fn current_text(microamps: i32) -> String {
    if microamps < RESOLVED_UA {
        "<0.10mA".into()
    } else {
        crate::wiring::milliamps(microamps)
    }
}

/// The current trim from a measured load: `ohms` on a rail of `rail_mv` (its INA226 or sense reading), the INA226's
/// mean reading `raw_ua` through it and the zero.
///
/// Errors: under [`TRIM_LEAST_UA`] (too few steps for a 1 % trim), or a trim past [`CURRENT_TRIM_MOST`].
pub fn current_trim(ohms: f64, rail_mv: i32, raw_ua: i32, zero_ua: i32) -> Result<i64, String> {
    let measured = raw_ua - zero_ua;
    if ohms.is_nan() || ohms <= 0.0 {
        return Err(format!("ohms= takes the load's measured resistance, not {ohms}"));
    }
    if measured < TRIM_LEAST_UA {
        return Err(format!(
            "{} through the load; a 1 % trim needs {} (at most {:.0} Ohm on this rail)",
            crate::wiring::milliamps(measured),
            crate::wiring::milliamps(TRIM_LEAST_UA),
            f64::from(rail_mv) / f64::from(TRIM_LEAST_UA) * 1000.0
        ));
    }
    let expected_ua = f64::from(part_mv(rail_mv, raw_ua)) / ohms * 1000.0;
    let ppm = (expected_ua / f64::from(measured) * PPM as f64).round() as i64;
    if (ppm - PPM).abs() > CURRENT_TRIM_MOST {
        return Err(format!(
            "the load reads {} where {:.0} Ohm draws {}: a trim of {:.3} is past 25 % -- is ohms= right, and the \
             load on this rail?",
            crate::wiring::milliamps(measured),
            ohms,
            crate::wiring::milliamps(expected_ua as i32),
            ppm as f64 / PPM as f64
        ));
    }
    Ok(ppm)
}

/// A divider's trim from a meter's reading and the untrimmed one, ppm.
///
/// Errors: no untrimmed reading, or a trim past [`VOLTAGE_TRIM_MOST`] (a wrong probe point).
pub fn voltage_trim(meter_mv: i32, untrimmed_mv: i32) -> Result<i64, String> {
    if untrimmed_mv <= 0 {
        return Err("the sense reads nothing: no voltage to trim".into());
    }
    let ppm = i64::from(meter_mv) * PPM / i64::from(untrimmed_mv);
    if (ppm - PPM).abs() > VOLTAGE_TRIM_MOST {
        return Err(format!(
            "the meter's {meter_mv} mV is {:+.1} % off the sense's {untrimmed_mv} mV: past 5 %, a wrong probe point?",
            (ppm - PPM) as f64 / 10_000.0
        ));
    }
    Ok(ppm)
}

/// The zero from the INA226's mean reading with J1 empty.
///
/// Errors: past [`ZERO_MOST_UA`]: a part is still drawing.
pub fn zero(raw_mean_ua: i32) -> Result<i32, String> {
    if raw_mean_ua.abs() > ZERO_MOST_UA {
        return Err(format!(
            "{} with J1 empty is past the INA226's offset: unplug the part first",
            crate::wiring::milliamps(raw_mean_ua)
        ));
    }
    Ok(raw_mean_ua)
}

/// The current over time since the plug-in, in at most [`Trace::WIDTH`] columns, each the largest reading of its
/// span; when the columns are full, neighbours merge and each spans twice as long, so the whole time always fits.
#[derive(Clone, Debug)]
pub struct Trace {
    /// The columns, oldest first.
    columns: Vec<i32>,
    /// Readings per column.
    span: u32,
    /// Readings in the last column so far.
    filling: u32,
}

impl Default for Trace {
    fn default() -> Trace {
        Trace::new()
    }
}

impl Trace {
    /// The columns the screen has.
    pub const WIDTH: usize = 128;

    /// An empty trace.
    pub fn new() -> Trace {
        Trace {
            columns: Vec::with_capacity(Trace::WIDTH),
            span: 1,
            filling: 0,
        }
    }

    /// One more reading.
    pub fn push(&mut self, value: i32) {
        if self.filling > 0
            && let Some(last) = self.columns.last_mut()
        {
            *last = (*last).max(value);
        } else {
            if self.columns.len() == Trace::WIDTH {
                self.columns = self
                    .columns
                    .chunks(2)
                    .map(|pair| pair.iter().copied().max().unwrap_or(0))
                    .collect();
                self.span *= 2;
            }
            self.columns.push(value);
        }
        self.filling = (self.filling + 1) % self.span;
    }

    /// The columns, oldest first.
    pub fn columns(&self) -> &[i32] {
        &self.columns
    }

    /// Readings per column.
    pub fn span(&self) -> u32 {
        self.span
    }
}

/// What the part drew since its plug-in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Figures {
    /// The latest current, uA.
    pub now_ua: i32,
    /// The smallest, uA.
    pub min_ua: i32,
    /// The average over the time, uA.
    pub average_ua: i32,
    /// The largest, uA.
    pub max_ua: i32,
    /// The largest within [`PLUG_PEAK_MS`] of the plug-in, uA.
    pub peak_ua: i32,
    /// The charge, nAh.
    pub charge_nah: i64,
    /// The energy, uJ.
    pub energy_uj: i64,
    /// The time since the plug-in, ms.
    pub elapsed_ms: i64,
}

/// A change of the part on the cable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plug {
    /// A part started drawing.
    In,
    /// The part stopped drawing (unplugged, or asleep under the resolution).
    Out,
}

/// The meter: the figures since the plug-in.
#[derive(Clone, Debug, Default)]
pub struct Meter {
    /// A part draws now.
    plugged: bool,
    /// When the current fell under the threshold, while plugged, ms.
    below_since: Option<u32>,
    /// When the part was plugged in, ms.
    plugged_at: u32,
    /// The last reading's time, ms.
    last_ms: Option<u32>,
    /// The figures; None before the first part.
    figures: Option<Figures>,
    /// Current x time, uA ms.
    charge: i64,
    /// Current x volts x time, uA mV ms (pJ).
    energy: i64,
    /// The trace.
    trace: Trace,
}

impl Meter {
    /// An empty meter: no part yet.
    pub fn new() -> Meter {
        Meter::default()
    }

    /// Whether a part draws now.
    pub fn plugged(&self) -> bool {
        self.plugged
    }

    /// When the part drawing now was plugged in, ms (None: nothing draws): one plug-in's mark, so a fact learnt about
    /// the part (an SD card in SPI mode) lasts exactly until its unplug.
    pub fn plugged_at(&self) -> Option<u32> {
        self.plugged.then_some(self.plugged_at)
    }

    /// The figures of the present part (or the last one, after its unplug); None before the first.
    pub fn figures(&self) -> Option<Figures> {
        self.figures
    }

    /// The trace of the present (or last) part.
    pub fn trace(&self) -> &Trace {
        &self.trace
    }

    /// One reading: the true current and the part's volts at `now_ms`; a plug-in or an unplug, if it was one.
    pub fn sample(&mut self, now_ms: u32, current_ua: i32, part_mv: i32) -> Option<Plug> {
        let step = self
            .last_ms
            .map_or(0, |last| now_ms.wrapping_sub(last).min(LONGEST_STEP_MS));
        self.last_ms = Some(now_ms);
        if !self.plugged {
            if current_ua < RESOLVED_UA {
                return None;
            }
            self.plugged = true;
            self.below_since = None;
            self.plugged_at = now_ms;
            self.charge = 0;
            self.energy = 0;
            self.trace = Trace::new();
            self.trace.push(current_ua);
            self.figures = Some(Figures {
                now_ua: current_ua,
                min_ua: current_ua,
                average_ua: current_ua,
                max_ua: current_ua,
                peak_ua: current_ua,
                charge_nah: 0,
                energy_uj: 0,
                elapsed_ms: 0,
            });
            return Some(Plug::In);
        }
        let mut plug = None;
        if current_ua < RESOLVED_UA {
            let since = *self.below_since.get_or_insert(now_ms);
            if now_ms.wrapping_sub(since) >= UNPLUG_MS {
                self.plugged = false;
                plug = Some(Plug::Out);
            }
        } else {
            self.below_since = None;
        }
        self.charge += i64::from(current_ua) * i64::from(step);
        self.energy += i64::from(current_ua) * i64::from(part_mv) * i64::from(step);
        self.trace.push(current_ua);
        let since_plug = now_ms.wrapping_sub(self.plugged_at);
        if let Some(figures) = &mut self.figures {
            figures.now_ua = current_ua;
            figures.min_ua = figures.min_ua.min(current_ua);
            figures.max_ua = figures.max_ua.max(current_ua);
            if since_plug <= PLUG_PEAK_MS {
                figures.peak_ua = figures.peak_ua.max(current_ua);
            }
            figures.elapsed_ms = i64::from(since_plug);
            if since_plug > 0 {
                figures.average_ua = (self.charge / i64::from(since_plug)) as i32;
            }
            // uA ms -> nAh: / 3600; pJ -> uJ: / 1e6
            figures.charge_nah = self.charge / 3600;
            figures.energy_uj = self.energy / 1_000_000;
        }
        plug
    }
}

/// The power page's figure lines (the trace above them is drawn apart): the part's volts and power, then the
/// figures since its plug-in, the alert's limit and count.
pub fn page_lines(meter: &Meter, part_mv: Option<i32>, limit_ma: i64, alerts: u32) -> Vec<String> {
    let volts = part_mv.map_or("--".into(), crate::wiring::volts);
    let mut lines = Vec::new();
    match meter.figures() {
        None => {
            lines.push(format!("now <0.10mA {volts}"));
            lines.push("no part drawing yet".into());
        }
        Some(figures) => {
            let milliwatts = part_mv.map_or(0.0, |millivolts| {
                f64::from(figures.now_ua) * f64::from(millivolts) / 1e6
            });
            lines.push(format!(
                "now {} {volts} {milliwatts:.1}mW",
                current_text(figures.now_ua)
            ));
            lines.push(format!(
                "min {} max {}",
                current_text(figures.min_ua),
                current_text(figures.max_ua)
            ));
            lines.push(format!(
                "avg {} peak {}",
                current_text(figures.average_ua),
                current_text(figures.peak_ua)
            ));
            lines.push(format!(
                "{:.1}mJ {:.4}mAh {:.0}s",
                figures.energy_uj as f64 / 1000.0,
                figures.charge_nah as f64 / 1e6,
                figures.elapsed_ms as f64 / 1000.0
            ));
            if !meter.plugged() {
                lines.push("(unplugged: last part)".into());
            }
        }
    }
    lines.push(format!("limit {limit_ma}mA alerts {alerts}"));
    lines
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::screen::COLUMNS;

    /// The first board's calibration: the zero and the x0.881 trim from its 357.4 Ohm.
    const BOARD: Calibration = Calibration {
        zero_ua: -25,
        current_ppm: 880_900,
    };

    #[test]
    fn the_calibration_takes_the_zero_then_the_trim() {
        assert_eq!(Calibration::default().current_ua(1234), 1234);
        // the first board's three loads, as the INA226 read them, against Ohm's law: the trimming load exact, the
        // 5 V load within 1 %, the 1 mA load within one step
        assert!(
            (BOARD.current_ua(10_409) - 9_191).abs() <= 10,
            "357.4 Ohm: {}",
            BOARD.current_ua(10_409)
        );
        assert!(
            (BOARD.current_ua(46_950) - 41_070).abs() <= 410,
            "129.3 Ohm: {}",
            BOARD.current_ua(46_950)
        );
        assert!(
            (BOARD.current_ua(1_004) - 919).abs() <= 25,
            "3576 Ohm: {}",
            BOARD.current_ua(1_004)
        );
        // the alert's limit in the INA226's own scale: 150 mA true reads as 170
        assert_eq!(BOARD.raw_ma(150), 170);
    }

    #[test]
    fn the_part_s_volts_are_the_supply_less_the_shunt_path() {
        assert_eq!(part_mv(3300, 0), 3300);
        assert_eq!(part_mv(5000, 800_000), 4920, "0.8 A lifts the ground 80 mV");
    }

    #[test]
    fn a_current_under_the_resolution_reads_as_such() {
        assert_eq!(current_text(14), "<0.10mA", "the 326 kOhm's 10 uA");
        assert_eq!(current_text(-25), "<0.10mA");
        assert_eq!(current_text(RESOLVED_UA), "0.10mA");
        assert_eq!(current_text(9_190), "9.2mA");
    }

    #[test]
    fn the_current_trim_from_the_first_board_s_357_ohm() {
        let ppm = current_trim(357.4, 3286, 10_409, -25).expect("a trim");
        assert!((ppm - 880_900).abs() < 100, "{ppm}");
        // NEGATIVE: too little current for a 1 % trim, a trim past 25 %, no resistance
        let small = current_trim(3576.0, 3286, 1_004, -25).expect_err("1 mA is too little");
        assert!(small.contains("needs 2.0mA"), "{small}");
        let wrong = current_trim(35.74, 3286, 10_409, -25).expect_err("ohms= off by ten");
        assert!(wrong.contains("past 25 %"), "{wrong}");
        assert!(current_trim(0.0, 3286, 10_409, -25).is_err());
        assert!(current_trim(f64::NAN, 3286, 10_409, -25).is_err());
    }

    #[test]
    fn a_voltage_trim_is_the_meter_over_the_sense() {
        assert_eq!(voltage_trim(3618, 3689), Ok(980_753));
        assert_eq!(voltage_trim(5321, 5335), Ok(997_375));
        // NEGATIVE: a wrong probe point, no reading
        assert!(voltage_trim(3300, 3689).expect_err("10 %").contains("past 5 %"));
        assert!(voltage_trim(3618, 0).is_err());
    }

    #[test]
    fn the_zero_is_the_offset_and_not_a_part() {
        assert_eq!(zero(-25), Ok(-25));
        assert_eq!(zero(ZERO_MOST_UA), Ok(ZERO_MOST_UA));
        // NEGATIVE: the 3576 Ohm still on the cable
        assert!(zero(1004).expect_err("a part").contains("unplug"));
    }

    #[test]
    fn the_trace_keeps_the_whole_time_and_every_peak() {
        let mut trace = Trace::new();
        for value in 0..128 {
            trace.push(value);
        }
        assert_eq!(trace.columns().len(), 128);
        assert_eq!(trace.span(), 1);
        trace.push(1000);
        assert_eq!(trace.span(), 2, "full: neighbours merged");
        assert_eq!(trace.columns().len(), 65);
        assert_eq!(trace.columns()[0], 1, "each merged column is the larger of its two");
        assert_eq!(trace.columns()[64], 1000);
        trace.push(5);
        assert_eq!(trace.columns().len(), 65, "a column now takes two readings");
        assert_eq!(trace.columns()[64], 1000, "the peak is kept");
        for _ in 0..1000 {
            trace.push(7);
        }
        assert!(trace.columns().len() <= Trace::WIDTH);
        assert!(trace.columns().contains(&1000), "a single spike survives every merge");
    }

    #[test]
    fn a_plug_in_starts_the_figures_and_an_unplug_keeps_them() {
        let mut meter = Meter::new();
        // NEGATIVE: the offset alone plugs nothing in
        assert_eq!(meter.sample(0, -25, 3300), None);
        assert_eq!(meter.figures(), None);
        assert_eq!(meter.sample(10, 50_000, 3300), Some(Plug::In), "the inrush");
        for (index, ms) in (20..=1010).step_by(10).enumerate() {
            let current = if index < 5 { 20_000 } else { 9_000 };
            assert_eq!(meter.sample(ms, current, 3300), None);
        }
        let figures = meter.figures().expect("figures");
        assert_eq!(figures.peak_ua, 50_000, "the plug-in's peak");
        assert_eq!(figures.max_ua, 50_000);
        assert_eq!(figures.min_ua, 9_000);
        assert_eq!(figures.elapsed_ms, 1000);
        // 5 x 10 ms at 20 mA and 95 x 10 ms at 9 mA over the 1000 ms since the plug-in
        let charge: i64 = 5 * 10 * 20_000 + 95 * 10 * 9_000;
        assert_eq!(i64::from(figures.average_ua), charge / 1000);
        assert_eq!(figures.charge_nah, charge / 3600);
        assert_eq!(figures.energy_uj, charge * 3300 / 1_000_000);
        // unplugged: under the threshold for half a second, the figures stay
        for ms in (1020..1520).step_by(10) {
            assert_eq!(meter.sample(ms, 0, 3300), None);
        }
        assert_eq!(meter.sample(1520, 0, 3300), Some(Plug::Out));
        assert!(!meter.plugged());
        assert_eq!(meter.figures().map(|figures| figures.max_ua), Some(50_000));
        // the next part starts afresh
        assert_eq!(meter.sample(3000, 1_000, 3300), Some(Plug::In));
        assert_eq!(meter.figures().map(|figures| figures.max_ua), Some(1_000));
    }

    #[test]
    fn a_dip_shorter_than_the_unplug_time_is_no_unplug_and_a_stall_books_no_phantom_energy() {
        let mut meter = Meter::new();
        meter.sample(0, 5_000, 3300);
        for ms in (10..400).step_by(10) {
            assert_eq!(meter.sample(ms, 0, 3300), None);
        }
        assert_eq!(
            meter.sample(400, 5_000, 3300),
            None,
            "back within 500 ms: the same part"
        );
        assert!(meter.plugged());
        // NEGATIVE: a 10 s gap in the readings integrates as 100 ms
        let before = meter.figures().map(|figures| figures.charge_nah).unwrap_or(0);
        meter.sample(10_400, 3_600, 3300);
        let after = meter.figures().map(|figures| figures.charge_nah).unwrap_or(0);
        assert_eq!(after - before, 3_600 * 100 / 3600);
    }

    #[test]
    fn the_page_lines_fit_the_screen() {
        let mut meter = Meter::new();
        let empty = page_lines(&meter, Some(3286), 150, 0);
        assert_eq!(empty[1], "no part drawing yet");
        meter.sample(0, 812_000, 4900);
        meter.sample(10_000, 812_000, 4900);
        let lines = page_lines(&meter, Some(4900), 1000, 3);
        assert_eq!(lines.last().map(String::as_str), Some("limit 1000mA alerts 3"));
        assert!(lines.iter().all(|line| line.chars().count() <= COLUMNS), "{lines:?}");
    }

    #[test]
    fn a_plug_in_is_marked_until_its_unplug() {
        let mut meter = Meter::new();
        assert_eq!(meter.plugged_at(), None);
        meter.sample(1000, 5000, 3300);
        assert_eq!(meter.plugged_at(), Some(1000));
        meter.sample(1100, 5000, 3300);
        assert_eq!(meter.plugged_at(), Some(1000), "the same plug-in");
        // NEGATIVE: after the unplug no mark, and the next plug-in has its own
        meter.sample(1200, 0, 3300);
        meter.sample(1200 + UNPLUG_MS, 0, 3300);
        assert_eq!(meter.plugged_at(), None);
        meter.sample(5000, 5000, 3300);
        assert_eq!(meter.plugged_at(), Some(5000));
    }
}
