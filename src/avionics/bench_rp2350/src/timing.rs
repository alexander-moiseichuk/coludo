//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The timings a bare-metal loop has where the ESP32s have FreeRTOS's (doc/benches/coludo): no scheduler, so the
//! "task" is the main loop.
//!  * `isr_entry`: a software interrupt (SW0) pended, the cycles until its handler runs;
//!  * the timer-paced loop: TIMER0's alarm at 1 kHz, its ISR stamping the cycle counter and arming the next alarm on
//!    the grid, the main loop asleep in WFI between -- `timer_isr_to_loop`, `timer_1khz_lateness` against the grid, the
//!    wakes missed (named apart from the ESP runs' `gptimer_isr_to_task`: a loop's wake is no RTOS task switch, and the
//!    cross-check must not score one against the other);
//!  * `fifo_round_trip_cross_core`: a word to core 1 through the SIO FIFO and back;
//!  * an atomic add (LDREX/STREX), a critical section (interrupts off and the HAL's spin lock), the two clocks' reads.

use core::hint::black_box;
use core::sync::atomic::{AtomicU32, Ordering};

use coludo_bench::{Clock, Report, Samples, cost};
use cortex_m::peripheral::{DWT, NVIC};
use rp235x_hal as hal;

use hal::multicore::{Multicore, Stack};
use hal::pac::{self, interrupt};

use crate::console::micros;
use crate::guard;

/// The group every line here goes under.
const GROUP: &str = "timing";

/// The paced loop's wakes: 5 s at 1 kHz.
const WAKES: usize = 5_000;

/// The paced loop's period, µs.
const PERIOD_US: u32 = 1_000;

/// Round trips per FIFO case.
const ROUND_TRIPS: usize = 5_000;

/// The cycle counter as the spare interrupt's handler saw it.
static ENTRY: AtomicU32 = AtomicU32::new(0);

/// The cycle counter as the alarm's ISR saw it.
static ALARM_TICKS: AtomicU32 = AtomicU32::new(0);

/// The alarm time (TIMER0 µs, low 32 bits) that fired last.
static FIRED: AtomicU32 = AtomicU32::new(0);

/// Alarms so far.
static ALARMS: AtomicU32 = AtomicU32::new(0);

/// Core 1's stack, for the FIFO echo.
static CORE1_STACK: Stack<1024> = Stack::new();

/// Every timing case. Core 1 starts here (after the flash cases: it runs from flash).
pub fn run<C: Clock>(clock: &C, report: &mut Report, psm: pac::PSM, ppb: pac::PPB, sio: pac::SIO) {
    guard::case(report, 7, |report| isr_entry(clock, report));
    guard::case(report, 8, |report| pacing(clock, report));
    guard::case(report, 9, |report| fifo(clock, report, psm, ppb, sio));
    guard::case(report, 10, |report| costs(clock, report));
}

/// The SIO FIFO round trip to core 1, which echoes every word (core 1 starts here: after the flash cases, as it runs
/// from flash).
fn fifo<C: Clock>(clock: &C, report: &mut Report, psm: pac::PSM, ppb: pac::PPB, sio: pac::SIO) {
    let mut psm = psm;
    let mut ppb = ppb;
    let mut sio = hal::Sio::new(sio);
    let mut multicore = Multicore::new(&mut psm, &mut ppb, &mut sio.fifo);
    let cores = multicore.cores();
    let started = CORE1_STACK.take().is_some_and(|stack| {
        cores[1]
            .spawn(stack, || {
                // SAFETY: core 1 takes only the SIO's FIFO, its own end of it.
                let pac = unsafe { pac::Peripherals::steal() };
                let mut sio = hal::Sio::new(pac.SIO);
                loop {
                    let word = sio.fifo.read_blocking();
                    sio.fifo.write_blocking(word);
                }
            })
            .is_ok()
    });
    if started {
        let mut samples = Samples::new(clock.hertz(), ROUND_TRIPS);
        for round in 0..ROUND_TRIPS as u32 {
            let start = clock.ticks();
            sio.fifo.write_blocking(round);
            let _ = sio.fifo.read_blocking();
            samples.push(clock.ticks().wrapping_sub(start));
        }
        samples.report(report, GROUP, "fifo_round_trip_cross_core");
    } else {
        report.note("timing: core 1 did not start");
    }
}

/// An atomic add, a critical section, the two clocks' reads.
fn costs<C: Clock>(clock: &C, report: &mut Report) {
    let counter = AtomicU32::new(0);
    let add = cost(clock, || {
        counter.fetch_add(1, Ordering::Relaxed);
    });
    report.value(GROUP, "atomic_fetch_add", add, "ns");
    let section = cost(clock, || critical_section::with(|_| black_box(())));
    report.value(GROUP, "critical_section", section, "ns");
    let timer = cost(clock, || {
        black_box(micros());
    });
    report.value(GROUP, "timer_read", timer, "ns");
    let cycle = cost(clock, || {
        black_box(clock.ticks());
    });
    report.value(GROUP, "cycle_read", cycle, "ns");
}

#[interrupt]
fn SW0_IRQ() {
    ENTRY.store(DWT::cycle_count(), Ordering::Relaxed);
}

/// Cycles from pending a spare interrupt to its handler's first store.
fn isr_entry<C: Clock>(clock: &C, report: &mut Report) {
    // SAFETY: the handler only stores an atomic.
    unsafe { NVIC::unmask(pac::Interrupt::SW0_IRQ) };
    let mut samples = Samples::new(clock.hertz(), 1_000);
    for _ in 0..1_000 {
        ENTRY.store(0, Ordering::Relaxed);
        let start = DWT::cycle_count();
        NVIC::pend(pac::Interrupt::SW0_IRQ);
        while ENTRY.load(Ordering::Relaxed) == 0 {
            core::hint::spin_loop();
        }
        samples.push(ENTRY.load(Ordering::Relaxed).wrapping_sub(start));
    }
    NVIC::mask(pac::Interrupt::SW0_IRQ);
    samples.report(report, GROUP, "isr_entry");
}

#[interrupt]
fn TIMER0_IRQ_0() {
    ALARM_TICKS.store(DWT::cycle_count(), Ordering::Relaxed);
    // SAFETY: TIMER0's alarm 0 is this case's alone: its interrupt cleared, the next alarm armed on the grid.
    unsafe {
        let timer = &*pac::TIMER0::ptr();
        timer.intr().write(|w| w.bits(1));
        let fired = timer.alarm0().read().bits();
        timer.alarm0().write(|w| w.bits(fired.wrapping_add(PERIOD_US)));
        FIRED.store(fired, Ordering::Relaxed);
    }
    ALARMS.fetch_add(1, Ordering::Relaxed);
}

/// The 1 kHz alarm-paced loop: lateness against the grid (µs), ISR to loop (cycles), wakes missed.
fn pacing<C: Clock>(clock: &C, report: &mut Report) {
    // SAFETY: TIMER0's alarm 0 and its interrupt, used here only.
    unsafe {
        let timer = &*pac::TIMER0::ptr();
        timer.alarm0().write(|w| w.bits(micros().wrapping_add(10 * PERIOD_US)));
        timer.inte().modify(|read, w| w.bits(read.bits() | 1));
        NVIC::unmask(pac::Interrupt::TIMER0_IRQ_0);
    }
    let mut lateness = Samples::new(1_000_000, WAKES);
    let mut wake = Samples::new(clock.hertz(), WAKES);
    let (mut seen, mut missed) = (ALARMS.load(Ordering::Relaxed), 0u32);
    while lateness.len() < WAKES {
        guard::feed();
        cortex_m::asm::wfi();
        let count = ALARMS.load(Ordering::Relaxed);
        if count == seen {
            continue;
        }
        let woke = DWT::cycle_count();
        let now = micros();
        missed += count - seen - 1;
        seen = count;
        wake.push(woke.wrapping_sub(ALARM_TICKS.load(Ordering::Relaxed)));
        lateness.push(now.wrapping_sub(FIRED.load(Ordering::Relaxed)));
    }
    // SAFETY: as above.
    unsafe {
        let timer = &*pac::TIMER0::ptr();
        timer.inte().modify(|read, w| w.bits(read.bits() & !1));
        NVIC::mask(pac::Interrupt::TIMER0_IRQ_0);
    }
    lateness.report(report, GROUP, "timer_1khz_lateness");
    wake.report(report, GROUP, "timer_isr_to_loop");
    report.value(GROUP, "timer_1khz_missed", f64::from(missed), "wakes");
}
