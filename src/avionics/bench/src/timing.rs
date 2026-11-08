//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! Timings as the flight firmware meets them (doc/benches/avionics-20261005 B5, V5): the tick is a gptimer alarm
//! whose ISR notifies the control thread on its own core at priority 20 (D5), so the case is that loop at 1 kHz --
//! how late each wake is against the ideal grid, and how many the thread missed. Then the costs between threads:
//! a task-notify round trip on one core and (on the dual-core P4) across, an atomic add, a std Mutex, and the two
//! clocks' reads.

use core::hint::black_box;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc;
use std::time::Duration;

use coludo_bench::{Clock, Report, Samples, cost};
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::sys;

use crate::clock::micros;

/// The group every line here goes under.
const GROUP: &str = "timing";

/// The core the flight's control thread runs on: core 1 of the P4, the C6's only one.
#[cfg(bench_mcu = "esp32p4")]
const FLIGHT_CORE: Core = Core::Core1;
/// The core the flight's control thread runs on: core 1 of the P4, the C6's only one.
#[cfg(not(bench_mcu = "esp32p4"))]
const FLIGHT_CORE: Core = Core::Core0;

/// The paced loop's period, µs (1 kHz: the firmware's `pace` check).
const PERIOD_US: u64 = 1_000;

/// The paced loop's wakes: 5 s.
const WAKES: usize = 5_000;

/// Round trips per notify case.
const ROUND_TRIPS: usize = 5_000;

/// Every timing case.
pub fn run<C: Clock>(clock: &C, report: &mut Report) {
    pacing(report, clock.hertz());
    for (far, label) in cores() {
        let mut samples = notify_round_trips(clock, far, ROUND_TRIPS);
        samples.report(report, GROUP, &format!("notify_round_trip_{label}"));
    }
    let counter = AtomicU32::new(0);
    let add = cost(clock, || {
        counter.fetch_add(1, Ordering::Relaxed);
    });
    report.value(GROUP, "atomic_fetch_add", add, "ns");
    let lock = Mutex::new(0u32);
    let locked = cost(clock, || {
        if let Ok(mut guard) = lock.lock() {
            *guard += 1;
        }
    });
    report.value(GROUP, "mutex_lock_unlock", locked, "ns");
    let timer = cost(clock, || {
        black_box(micros());
    });
    report.value(GROUP, "esp_timer_read", timer, "ns");
    let cycle = cost(clock, || {
        black_box(clock.ticks());
    });
    report.value(GROUP, "cycle_read", cycle, "ns");
    ThreadSpawnConfiguration::default().set().ok();
}

/// The far cores a round trip goes to, each labelled.
fn cores() -> Vec<(Core, &'static str)> {
    #[cfg(bench_mcu = "esp32p4")]
    return vec![(Core::Core0, "same_core"), (Core::Core1, "cross_core")];
    #[cfg(not(bench_mcu = "esp32p4"))]
    vec![(Core::Core0, "same_core")]
}

/// Spawn the next std thread pinned to `core` at FreeRTOS `priority`.
fn pin_next_thread(core: Core, priority: u8) {
    let configuration = ThreadSpawnConfiguration {
        pin_to_core: Some(core),
        priority,
        ..Default::default()
    };
    configuration.set().ok();
}

/// The gptimer-paced loop on the flight core at the flight priority: lateness against the grid p50 .. max (the
/// drift and jitter of the wakes, µs), the latency from the ISR to the woken task (cycles, so sub-µs), and the wakes
/// missed.
fn pacing(report: &mut Report, hertz: u32) {
    pin_next_thread(FLIGHT_CORE, 20);
    let paced = std::thread::spawn(move || paced(PERIOD_US, WAKES, hertz));
    ThreadSpawnConfiguration::default().set().ok();
    match paced.join() {
        Ok(Ok(Paced {
            mut lateness,
            mut wake,
            missed,
        })) => {
            lateness.report(report, GROUP, "gptimer_1khz_lateness");
            wake.report(report, GROUP, "gptimer_isr_to_task");
            report.value(GROUP, "gptimer_1khz_missed", f64::from(missed), "wakes");
        }
        Ok(Err(error)) => report.note(&format!("timing: no gptimer ({error})")),
        Err(_) => report.note("timing: the paced thread panicked"),
    }
}

/// This task's FreeRTOS handle, as a plain number so it can cross threads.
fn current_task() -> usize {
    // SAFETY: a plain query of the scheduler.
    unsafe { sys::xTaskGetCurrentTaskHandle() as usize }
}

/// Give `task` one notification.
fn notify(task: usize) {
    // SAFETY: `task` is a live task handle for as long as the case runs.
    unsafe {
        sys::xTaskGenericNotify(
            task as sys::TaskHandle_t,
            0,
            0,
            sys::eNotifyAction_eIncrement,
            core::ptr::null_mut(),
        )
    };
}

/// Block until this task is notified; the notifications taken.
fn wait_notified() -> u32 {
    // SAFETY: waits on the calling task's own notification slot 0.
    unsafe { sys::ulTaskGenericNotifyTake(0, 1, u32::MAX) }
}

/// The cycle counter as the alarm ISR read it, for the woken task's ISR-to-task latency.
static ALARM_TICKS: AtomicU32 = AtomicU32::new(0);

/// The alarm ISR: stamp the cycle counter, notify the task whose handle is the context. Integer only, no lock.
unsafe extern "C" fn alarm(
    _timer: sys::gptimer_handle_t,
    _event: *const sys::gptimer_alarm_event_data_t,
    context: *mut core::ffi::c_void,
) -> bool {
    ALARM_TICKS.store(crate::clock::read(), Ordering::Relaxed);
    let mut woken: sys::BaseType_t = 0;
    // SAFETY: the context is the paced task's handle, alive while the timer runs.
    unsafe {
        sys::xTaskGenericNotifyFromISR(
            context as sys::TaskHandle_t,
            0,
            0,
            sys::eNotifyAction_eIncrement,
            core::ptr::null_mut(),
            &mut woken,
        )
    };
    woken != 0
}

/// What the paced loop measured.
struct Paced {
    /// Each wake's lateness against the grid anchored at the first, µs.
    lateness: Samples,
    /// Each wake's delay after its ISR, cycles.
    wake: Samples,
    /// The wakes missed (notifications that piled up).
    missed: u32,
}

/// `wakes` wakes of a gptimer alarm every `period_us` (created on this thread, so its interrupt is on this core), the
/// cycle counter running at `hertz`.
fn paced(period_us: u64, wakes: usize, hertz: u32) -> Result<Paced, sys::EspError> {
    let config = sys::gptimer_config_t {
        clk_src: sys::soc_periph_gptimer_clk_src_t_GPTIMER_CLK_SRC_DEFAULT,
        direction: sys::gptimer_count_direction_t_GPTIMER_COUNT_UP,
        resolution_hz: 1_000_000,
        ..Default::default()
    };
    let callbacks = sys::gptimer_event_callbacks_t { on_alarm: Some(alarm) };
    let mut alarm_config = sys::gptimer_alarm_config_t {
        alarm_count: period_us,
        ..Default::default()
    };
    alarm_config.flags.set_auto_reload_on_alarm(1);
    let mut timer: sys::gptimer_handle_t = core::ptr::null_mut();
    let context = current_task() as *mut core::ffi::c_void;
    // SAFETY: a filled config and a live output; the timer is stopped and deleted below, before the task ends.
    unsafe {
        sys::esp!(sys::gptimer_new_timer(&config, &mut timer))?;
        sys::esp!(sys::gptimer_register_event_callbacks(timer, &callbacks, context))?;
        sys::esp!(sys::gptimer_set_alarm_action(timer, &alarm_config))?;
        sys::esp!(sys::gptimer_enable(timer))?;
        sys::esp!(sys::gptimer_start(timer))?;
    }
    let mut lateness = Samples::new(1_000_000, wakes);
    let mut wake = Samples::new(hertz, wakes);
    let (mut first, mut count, mut missed) = (None, 0i64, 0u32);
    while lateness.len() < wakes {
        let pending = wait_notified();
        let woke = crate::clock::read();
        let now = micros();
        if pending == 0 {
            continue;
        }
        wake.push(woke.wrapping_sub(ALARM_TICKS.load(Ordering::Relaxed)));
        missed += pending - 1;
        count += i64::from(pending);
        let anchor: i64 = *first.get_or_insert(now);
        lateness.push((now - anchor - (count - 1) * period_us as i64).max(0) as u32);
    }
    // SAFETY: the timer created above, stopped and freed once.
    unsafe {
        sys::gptimer_stop(timer);
        sys::gptimer_disable(timer);
        sys::gptimer_del_timer(timer);
    }
    Ok(Paced { lateness, wake, missed })
}

/// Task-notification ping-pong between a measuring task on core 0 and an echo on `far`: cycles per round trip.
fn notify_round_trips<C: Clock>(clock: &C, far: Core, count: usize) -> Samples {
    let (echo_out, echo_in) = mpsc::channel::<usize>();
    let (near_out, near_in) = mpsc::channel::<usize>();
    pin_next_thread(far, 10);
    let echo = std::thread::spawn(move || {
        let _ = echo_out.send(current_task());
        let Ok(near) = near_in.recv() else {
            return;
        };
        for _ in 0..count {
            wait_notified();
            notify(near);
        }
    });
    pin_next_thread(Core::Core0, 10);
    let hertz = clock.hertz();
    let mut samples = Samples::new(hertz, count);
    let Ok(echo_task) = echo_in.recv() else {
        return samples;
    };
    let _ = near_out.send(current_task());
    std::thread::sleep(Duration::from_millis(10)); // let the echo block on its notification first
    for _ in 0..count {
        let start = clock.ticks();
        notify(echo_task);
        wait_notified();
        samples.push(clock.ticks().wrapping_sub(start));
    }
    let _ = echo.join();
    ThreadSpawnConfiguration::default().set().ok();
    samples
}
