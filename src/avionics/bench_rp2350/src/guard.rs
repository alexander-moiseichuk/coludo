//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The cases a board nobody has run them on may hang or fault in (the RP2350 the ESP32s' trap crumb, for cases rather
//! than instructions): each runs under a crumb in the watchdog's scratch registers, which survive the watchdog's
//! reset, with an 8 s watchdog that every printed line and every long loop's step feeds. A case that hangs, or faults
//! (the fault handler records the faulting PC and waits: a fault with XIP off cannot even fetch it, and the chip locks
//! up), is reset out of by the watchdog; the next boot reports the case and its fault, files it as skipped, and runs
//! the rest. The first board this ran on (a WeAct RP2350B, 2026-11-08) wedged in the ring appends with its USB dead.
//!
//! SCRATCH0 marks a run in progress, SCRATCH1 holds 1 + the running case's index, SCRATCH2 the cases skipped (a bit
//! each), SCRATCH3 the PC of the last fault. SCRATCH4..7 are the bootrom's.

use core::cell::RefCell;

use alloc::format;

use coludo_bench::Report;
use critical_section::Mutex;
use rp235x_hal as hal;

use hal::pac;

/// Marks the scratch registers as this program's, mid-run.
const MAGIC: u32 = 0xC01D_B350;

/// The watchdog's period, µs (its counter's limit is 8.39 s).
const PERIOD_US: u32 = 8_000_000;

/// The guarded cases, by index (at most 32: a bit each).
pub const CASES: [&str; 13] = [
    "cpu",
    "memory",
    "codec",
    "storage_reads",
    "storage_erase",
    "storage_program",
    "storage_frames",
    "timing_isr_entry",
    "timing_pacing",
    "timing_fifo",
    "timing_costs",
    "thermal",
    "memory_psram",
];

/// The watchdog, fed from the console and the long loops.
static WATCHDOG: Mutex<RefCell<Option<hal::Watchdog>>> = Mutex::new(RefCell::new(None));

/// The watchdog block's registers.
fn registers() -> &'static pac::watchdog::RegisterBlock {
    // SAFETY: the scratch registers and the counter's reload are this module's; the HAL's Watchdog writes the same
    // registers only through the calls below.
    unsafe { &*pac::WATCHDOG::ptr() }
}

/// The skipped cases' mask.
fn skipped_mask() -> u32 {
    registers().scratch2().read().bits()
}

/// At boot: report a case the last boot did not finish (and its fault), carry its skip on, and start the watchdog.
pub fn start(report: &mut Report, mut watchdog: hal::Watchdog) {
    let scratch = registers();
    if scratch.scratch0().read().bits() == MAGIC {
        let running = scratch.scratch1().read().bits() as usize;
        if (1..=CASES.len()).contains(&running) {
            let name = CASES[running - 1];
            let pc = scratch.scratch3().read().bits();
            let fault = if pc == 0 {
                "no fault recorded: a hang".into()
            } else {
                format!("a fault at PC 0x{pc:08x}")
            };
            report.note(&format!(
                "guard: {name} did not finish on the last boot ({fault}): skipped"
            ));
            // SAFETY: plain writes of the scratch registers.
            unsafe {
                scratch
                    .scratch2()
                    .write(|w| w.bits(skipped_mask() | 1 << (running - 1)))
            };
        }
    } else {
        // SAFETY: as above.
        unsafe { scratch.scratch2().write(|w| w.bits(0)) };
    }
    // SAFETY: as above.
    unsafe {
        scratch.scratch0().write(|w| w.bits(MAGIC));
        scratch.scratch1().write(|w| w.bits(0));
        scratch.scratch3().write(|w| w.bits(0));
    }
    watchdog.start(fugit::MicrosDurationU32::micros(PERIOD_US));
    critical_section::with(|section| WATCHDOG.borrow_ref_mut(section).replace(watchdog));
}

/// Feed the watchdog.
pub fn feed() {
    critical_section::with(|section| {
        if let Some(watchdog) = WATCHDOG.borrow_ref(section).as_ref() {
            watchdog.feed();
        }
    });
}

/// Run case `index` under the crumb, or, when the last boot did not finish it, file it as skipped.
pub fn case(report: &mut Report, index: usize, body: impl FnOnce(&mut Report)) {
    let name = CASES[index];
    if skipped_mask() & (1 << index) != 0 {
        report.fact("guard", name, "skipped", "did not finish on an earlier boot");
        return;
    }
    feed();
    // SAFETY: a plain write of the scratch register.
    unsafe { registers().scratch1().write(|w| w.bits(index as u32 + 1)) };
    body(report);
    // SAFETY: as above.
    unsafe { registers().scratch1().write(|w| w.bits(0)) };
    feed();
}

/// The run is over: the crumb cleared (the next boot starts fresh) and the watchdog stopped.
pub fn finish() {
    // SAFETY: plain writes of the scratch registers.
    unsafe {
        registers().scratch0().write(|w| w.bits(0));
        registers().scratch2().write(|w| w.bits(0));
    }
    critical_section::with(|section| {
        if let Some(watchdog) = WATCHDOG.borrow_ref(section).as_ref() {
            watchdog.disable();
        }
    });
}

/// Before a reboot on purpose (a panic, which prints why; the host's 1200-baud touch, which a flash follows): the
/// crumb cleared, so the next boot -- most likely of another image -- starts fresh rather than skipping the case
/// that was running as a hang it never had.
pub fn abandon() {
    // SAFETY: a plain write of the scratch register.
    unsafe { registers().scratch0().write(|w| w.bits(0)) };
}

/// A fault: its PC into the crumb, then wait for the watchdog (fed no more) to reset the chip.
#[cortex_m_rt::exception]
unsafe fn HardFault(frame: &cortex_m_rt::ExceptionFrame) -> ! {
    // SAFETY: a plain write of the scratch register.
    unsafe { registers().scratch3().write(|w| w.bits(frame.pc())) };
    loop {
        cortex_m::asm::nop();
    }
}
