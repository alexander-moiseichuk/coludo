//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! How a case is timed. The runner's [`Clock`] is its finest free-running counter: the core's cycle counter on the
//! ESP32s and the RP2350 (32 bits: it wraps after ~12 s at 360 MHz, so no single run lasts that long), a monotonic
//! clock in nanoseconds on a host.
//!
//! * [`cost`]: nanoseconds per call of a body, loop and call included, the best of [`RUNS`] runs (the one the fewest
//!   interrupts landed in), each run sized first to about [`RUN_BUDGET_US`] by doubling the count, so a slow core
//!   runs fewer calls and every case takes about the same time on every platform;
//! * [`Samples`]: one duration per event (a wake-up, a round trip, an erase, a control tick), reported as p50, p99,
//!   p99.9, max and mean.

use alloc::format;
use alloc::vec::Vec;

use crate::report::Report;

/// A free-running counter.
pub trait Clock {
    /// The counter now, wrapping at 2^32.
    fn ticks(&self) -> u32;
    /// Its rate, Hz.
    fn hertz(&self) -> u32;
}

/// Runs per [`cost`]: the best is kept.
pub const RUNS: u32 = 5;

/// About how long one run of a [`cost`] lasts, µs.
pub const RUN_BUDGET_US: u32 = 2_000;

/// The most calls a run takes (a body the optimiser emptied would otherwise double for ever).
const MOST_CALLS: u32 = 1 << 24;

/// `ticks` of `clock` in nanoseconds.
pub fn nanoseconds<C: Clock>(clock: &C, ticks: u64) -> f64 {
    ticks as f64 * 1e9 / f64::from(clock.hertz())
}

/// The ticks one run of `count` calls of `body` took.
fn run<C: Clock>(clock: &C, count: u32, body: &mut impl FnMut()) -> u32 {
    let start = clock.ticks();
    for _ in 0..count {
        body();
    }
    clock.ticks().wrapping_sub(start)
}

/// The calls a run takes to last about `budget_us`: doubled from one until a run does (a body slower than the budget
/// runs once).
pub fn calibrate<C: Clock>(clock: &C, budget_us: u32, body: &mut impl FnMut()) -> u32 {
    let budget = (u64::from(clock.hertz()) * u64::from(budget_us) / 1_000_000) as u32;
    let mut count = 1;
    while count < MOST_CALLS && run(clock, count, body) < budget {
        count *= 2;
    }
    count
}

/// Nanoseconds per call of `body`: the best of [`RUNS`] runs of about [`RUN_BUDGET_US`] each.
pub fn cost<C: Clock>(clock: &C, mut body: impl FnMut()) -> f64 {
    cost_within(clock, RUN_BUDGET_US, &mut body)
}

/// As [`cost`], each run about `budget_us`.
pub fn cost_within<C: Clock>(clock: &C, budget_us: u32, body: &mut impl FnMut()) -> f64 {
    let count = calibrate(clock, budget_us, body);
    let best = (0..RUNS).map(|_| run(clock, count, body)).min().unwrap_or(0);
    nanoseconds(clock, u64::from(best)) / f64::from(count)
}

/// One duration per event, in the units of a counter of `hertz`.
pub struct Samples {
    /// The durations.
    values: Vec<u32>,
    /// Their counter's rate, Hz.
    hertz: u32,
}

impl Samples {
    /// Room for `capacity` durations of a counter of `hertz` (a clock's, or 1 MHz for microseconds).
    pub fn new(hertz: u32, capacity: usize) -> Samples {
        Samples {
            values: Vec::with_capacity(capacity),
            hertz,
        }
    }

    /// One more duration.
    pub fn push(&mut self, value: u32) {
        self.values.push(value);
    }

    /// How many durations.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// Whether there are none.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// The duration at `rank` per mille (0 the least, 1000 the largest), microseconds; None when empty.
    pub fn per_mille_us(&mut self, rank: usize) -> Option<f64> {
        if self.values.is_empty() {
            return None;
        }
        self.values.sort_unstable();
        let index = ((self.values.len() - 1) * rank / 1000).min(self.values.len() - 1);
        Some(self.microseconds(self.values[index]))
    }

    /// The mean, microseconds; None when empty.
    pub fn mean_us(&self) -> Option<f64> {
        if self.values.is_empty() {
            return None;
        }
        let total: u64 = self.values.iter().map(|&value| u64::from(value)).sum();
        Some(total as f64 * 1e6 / f64::from(self.hertz) / self.values.len() as f64)
    }

    /// `value` in microseconds.
    fn microseconds(&self, value: u32) -> f64 {
        f64::from(value) * 1e6 / f64::from(self.hertz)
    }

    /// `<name>_p50`, `_p99`, `_p999`, `_max` and `_mean` in µs into `report` under `group`; a note when empty.
    pub fn report(&mut self, report: &mut Report, group: &str, name: &str) {
        if self.values.is_empty() {
            report.note(&format!("{group} {name}: no samples"));
            return;
        }
        for (suffix, rank) in [("p50", 500), ("p99", 990), ("p999", 999), ("max", 1000)] {
            let value = self.per_mille_us(rank).unwrap_or(f64::NAN);
            report.value(group, &format!("{name}_{suffix}"), value, "us");
        }
        let mean = self.mean_us().unwrap_or(f64::NAN);
        report.value(group, &format!("{name}_mean"), mean, "us");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;

    /// A clock that advances 10 ticks of 1 MHz each time it is read.
    struct Stepping(Cell<u32>);

    impl Clock for Stepping {
        fn ticks(&self) -> u32 {
            let now = self.0.get();
            self.0.set(now.wrapping_add(10));
            now
        }

        fn hertz(&self) -> u32 {
            1_000_000
        }
    }

    #[test]
    fn a_run_doubles_until_it_reaches_its_budget() {
        // each run reads the clock twice: 10 ticks a run whatever its count, so no count reaches 2 ms: the cap does
        let clock = Stepping(Cell::new(0));
        let count = calibrate(&clock, 2_000, &mut || {});
        assert_eq!(count, MOST_CALLS);
        // a body that reads the clock once per call takes 10 us a call: 2 ms is 200 calls, so 256
        let clock = Stepping(Cell::new(0));
        let count = calibrate(&clock, 2_000, &mut || {
            clock.ticks();
        });
        assert_eq!(count, 256);
    }

    #[test]
    fn the_counter_wrap_is_no_jump() {
        let clock = Stepping(Cell::new(u32::MAX - 4));
        assert_eq!(run(&clock, 1, &mut || {}), 10);
    }

    #[test]
    fn percentiles_and_the_mean_in_microseconds() {
        let mut samples = Samples::new(2_000_000, 1000);
        for value in 1..=1000 {
            samples.push(value * 2);
        }
        assert_eq!(samples.per_mille_us(500), Some(500.0));
        assert_eq!(samples.per_mille_us(1000), Some(1000.0));
        assert_eq!(samples.mean_us(), Some(500.5));
        // NEGATIVE: no samples, no figure
        let mut empty = Samples::new(1_000_000, 0);
        assert_eq!(empty.per_mille_us(500), None);
        assert_eq!(empty.mean_us(), None);
    }
}
