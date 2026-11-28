//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The suite's clock on an ESP32: the core's cycle counter, calibrated against esp_timer over 100 ms -- `rdcycle` on
//! the P4, the C5 and the S31 (the user cycle CSR), the performance counter on the C6 (CSR 0x7e2, counting cycles once 0x7e0
//! and 0x7e1 say so), CCOUNT on the S3's Xtensa cores (a special register, one per core), each as IDF's own cycle
//! count reads it. A counter that does not tick falls back to esp_timer's microseconds, and the probe says so
//! (`cycle_counter` fail).

use coludo_bench::Clock;
use esp_idf_svc::sys;

/// The cycle counter, or esp_timer when it does not tick.
pub struct Cycles {
    /// Its rate, Hz.
    hertz: u32,
    /// Whether the counter did not tick and esp_timer stands in.
    fallback: bool,
}

impl Cycles {
    /// The counter enabled and calibrated.
    pub fn new() -> Cycles {
        enable();
        let (start_cycles, start_us) = (read(), micros());
        while micros() - start_us < 100_000 {}
        let elapsed = read().wrapping_sub(start_cycles);
        let hertz = (u64::from(elapsed) * 1_000_000 / (micros() - start_us).max(1) as u64) as u32;
        if hertz < 1_000_000 {
            return Cycles {
                hertz: 1_000_000,
                fallback: true,
            };
        }
        Cycles { hertz, fallback: false }
    }

    /// Whether esp_timer stands in for a counter that did not tick.
    pub fn fallback(&self) -> bool {
        self.fallback
    }
}

impl Clock for Cycles {
    #[inline(always)]
    fn ticks(&self) -> u32 {
        if self.fallback { micros() as u32 } else { read() }
    }

    fn hertz(&self) -> u32 {
        self.hertz
    }
}

/// Microseconds since boot (esp_timer).
pub fn micros() -> i64 {
    // SAFETY: a plain read of the monotonic system timer.
    unsafe { sys::esp_timer_get_time() }
}

/// The P4's, the C5's and the S31's cycle counter.
#[cfg(any(bench_mcu = "esp32p4", bench_mcu = "esp32c5", bench_mcu = "esp32s31"))]
#[inline(always)]
pub(crate) fn read() -> u32 {
    let count: u32;
    // SAFETY: reads the user-visible cycle CSR; no side effects.
    unsafe { core::arch::asm!("rdcycle {0}", out(reg) count) };
    count
}

/// The P4, the C5 and the S31 count from reset.
#[cfg(any(bench_mcu = "esp32p4", bench_mcu = "esp32c5", bench_mcu = "esp32s31"))]
fn enable() {}

/// The C6's machine performance counter.
#[cfg(bench_mcu = "esp32c6")]
#[inline(always)]
pub(crate) fn read() -> u32 {
    let count: u32;
    // SAFETY: reads the machine performance count CSR; the app runs in machine mode.
    unsafe { core::arch::asm!("csrr {0}, 0x7e2", out(reg) count) };
    count
}

/// The C6's counter set to count cycles (event register 0x7e0) and enabled (mode register 0x7e1).
#[cfg(bench_mcu = "esp32c6")]
fn enable() {
    // SAFETY: writes the machine performance counter's own control CSRs, which nothing else here uses.
    unsafe { core::arch::asm!("csrw 0x7e0, {0}", "csrw 0x7e1, {0}", in(reg) 1u32) };
}

/// The S3's cycle counter: CCOUNT, each core's own, at the core's clock (no power management here to change it).
#[cfg(bench_mcu = "esp32s3")]
#[inline(always)]
pub(crate) fn read() -> u32 {
    let count: u32;
    // SAFETY: reads the core's cycle count special register; no side effects.
    unsafe { core::arch::asm!("rsr.ccount {0}", out(reg) count) };
    count
}

/// The S3's cores count from reset.
#[cfg(bench_mcu = "esp32s3")]
fn enable() {}

#[cfg(not(any(
    bench_mcu = "esp32p4",
    bench_mcu = "esp32c5",
    bench_mcu = "esp32c6",
    bench_mcu = "esp32s3",
    bench_mcu = "esp32s31"
)))]
compile_error!("coludo_bench_esp: build through bench/build.sh <variant> (MCU names the chip)");
