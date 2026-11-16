//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! coludo_bench on ESP-IDF (doc/benches/coludo): one run, two stages.
//!  1. The hardware probe (src/probe.rs): the build and the chip, the instruction set as pass or fail (a trapped
//!     probe reboots into the next), the RAM, the flash, the thermometer.
//!  2. The performance, with the code built as the variant says (`meta;target_features`): the portable suite
//!     (crates/coludo_bench: cpu, memory over internal SRAM and PSRAM, codec, and the flight code on TMS-8), then the
//!     chip's own cases -- the flash on a scratch partition (src/storage.rs), the gptimer-paced loop and the thread
//!     round trips (src/timing.rs) -- between two die temperatures.
//!
//! Then the whole result set is dumped, and dumped again every 30 s, for tools/coludo_bench.py to collect whenever it
//! attaches. Build and flash with bench/build.sh and bench/flash.sh <variant>; variants/<variant>.env per board kind.

// inline assembly on Xtensa (the S3's cycle counter and its probes) is an unstable architecture in Rust, open on
// Espressif's toolchain (`esp`, a nightly)
#![cfg_attr(target_arch = "xtensa", feature(asm_experimental_arch))]

mod clock;
mod platform;
mod probe;
mod storage;
mod timing;

use std::time::Duration;

use coludo_bench::{Clock, Report, codec, cpu, flight};
use esp_idf_svc::hal::peripherals::Peripherals;

/// How long the run waits after boot: the boot log drains, and a collector opened right after a flash's reset is in
/// time for the first line.
const SETTLE: Duration = Duration::from_secs(2);

/// How often the closing dump repeats.
const DUMP_EVERY: Duration = Duration::from_secs(30);

fn main() {
    esp_idf_svc::sys::link_patches();
    std::thread::sleep(SETTLE);
    let thermometer = Peripherals::take()
        .ok()
        .and_then(|peripherals| platform::Thermometer::start(peripherals.temp_sensor));
    let mut sink = |line: &str| println!("{line}");
    let mut report = Report::new(&mut sink);
    platform::meta(&mut report);
    probe::run(&mut report, thermometer.as_ref());
    let clock = clock::Cycles::new();
    let rate = format!("{:.1} MHz", f64::from(clock.hertz()) / 1e6);
    report.probe("cycle_counter", !clock.fallback(), &rate);
    report.value("meta", "cpu_clock_measured", f64::from(clock.hertz()) / 1e6, "MHz");
    report.note("stage 2: the performance");
    platform::die(&mut report, thermometer.as_ref(), "start");
    cpu::run(&clock, &mut report);
    platform::memories(&clock, &mut report);
    codec::run(&clock, &mut report);
    flight::run(&clock, &mut report);
    storage::run(&clock, &mut report);
    timing::run(&clock, &mut report);
    platform::die(&mut report, thermometer.as_ref(), "end");
    platform::heap_left(&mut report);
    report.note("done: the dump repeats every 30 s");
    loop {
        report.dump();
        std::thread::sleep(DUMP_EVERY);
    }
}
