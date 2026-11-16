//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! Timings as the flight firmware meets them (doc/benches/avionics-20261005 B5, V5): the tick is a gptimer alarm
//! whose ISR notifies the control thread on its own core at priority 20 (D5), so the cases are that loop --
//!  * empty at 1 kHz: how late each ISR enters against the alarm's grid (in cycles, the earliest at zero), the
//!    ISR-to-task latency, the wakes missed;
//!  * with the whole control tick in it (`control_<rate>hz`: coludo_bench's FlightLoop, TMS-8 held in GLIDING, armed,
//!    a SENSORS frame published every other tick) at TMS-8's 100 Hz and at 400 Hz: the wake, then the job's own work
//!    and the ISR-to-done latency, p50 to max, apart for the steps with a frame and those between, and the ticks
//!    missed -- how tight a control loop the board holds, the sensors aside.
//!
//! Then the costs between threads: a task-notify round trip on one core (two task switches and two notifies) and, on
//! the dual-core P4, S3 and S31, across; a yield with nothing else ready; an atomic add; a std Mutex; the two clocks'
//! reads.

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

/// The core the flight's control thread runs on: core 1 of the P4 (and of the dual-core S3 and S31, alike), the C5's or
/// the C6's only one.
#[cfg(any(bench_mcu = "esp32p4", bench_mcu = "esp32s3", bench_mcu = "esp32s31"))]
const FLIGHT_CORE: Core = Core::Core1;
/// The core the flight's control thread runs on: core 1 of the P4 (and of the dual-core S3 and S31, alike), the C5's or
/// the C6's only one.
#[cfg(not(any(bench_mcu = "esp32p4", bench_mcu = "esp32s3", bench_mcu = "esp32s31")))]
const FLIGHT_CORE: Core = Core::Core0;

/// The paced loop's period, µs (1 kHz: the firmware's `pace` check).
const PERIOD_US: u64 = 1_000;

/// The paced loop's wakes: 5 s.
const WAKES: usize = 5_000;

/// Round trips per notify case.
const ROUND_TRIPS: usize = 5_000;

/// The control loop's rates and wakes: TMS-8's tick for 10 s, and 400 Hz for 5 s.
const CONTROL_RATES: [(u64, usize); 2] = [(100, 1_000), (400, 2_000)];

/// The control loop thread's stack: the flight code's setup parses the config's JSON there.
const CONTROL_STACK: usize = 32 << 10;

/// Every timing case.
pub fn run<C: Clock>(clock: &C, report: &mut Report) {
    pacing(report, clock.hertz());
    for (rate, wakes) in CONTROL_RATES {
        control_loop(report, clock.hertz(), rate, wakes);
    }
    for (far, label) in cores() {
        let mut samples = notify_round_trips(clock, far, ROUND_TRIPS);
        samples.report(report, GROUP, &format!("notify_round_trip_{label}"));
    }
    let yielded = cost(clock, std::thread::yield_now);
    report.value(GROUP, "thread_yield", yielded, "ns");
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
    #[cfg(any(bench_mcu = "esp32p4", bench_mcu = "esp32s3", bench_mcu = "esp32s31"))]
    return vec![(Core::Core0, "same_core"), (Core::Core1, "cross_core")];
    #[cfg(not(any(bench_mcu = "esp32p4", bench_mcu = "esp32s3", bench_mcu = "esp32s31")))]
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

/// A gptimer alarm every `period_us` whose ISR stamps [`ALARM_TICKS`] and notifies the task that started it, created on
/// that task's core (its interrupt is allocated there); stopped and freed on drop.
struct Alarm(sys::gptimer_handle_t);

impl Alarm {
    /// The alarm, running, notifying the calling task.
    fn start(period_us: u64) -> Result<Alarm, sys::EspError> {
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
        // SAFETY: a filled config and a live output; the timer is stopped and deleted on drop, before the task ends.
        unsafe {
            sys::esp!(sys::gptimer_new_timer(&config, &mut timer))?;
            sys::esp!(sys::gptimer_register_event_callbacks(timer, &callbacks, context))?;
            sys::esp!(sys::gptimer_set_alarm_action(timer, &alarm_config))?;
            sys::esp!(sys::gptimer_enable(timer))?;
            sys::esp!(sys::gptimer_start(timer))?;
        }
        Ok(Alarm(timer))
    }
}

impl Drop for Alarm {
    fn drop(&mut self) {
        // SAFETY: the timer created in start, stopped and freed once.
        unsafe {
            sys::gptimer_stop(self.0);
            sys::gptimer_disable(self.0);
            sys::gptimer_del_timer(self.0);
        }
    }
}

/// What the paced loop measured.
struct Paced {
    /// Each ISR's entry against the alarm's grid, the earliest at zero, cycles.
    lateness: Samples,
    /// Each wake's delay after its ISR, cycles.
    wake: Samples,
    /// The wakes missed (notifications that piled up).
    missed: u32,
}

/// `wakes` wakes of a gptimer alarm every `period_us` (created on this thread, so its interrupt is on this core), the
/// cycle counter running at `hertz`. The lateness is each ISR's own stamp against the grid, in cycles: whole µs off
/// esp_timer, anchored at the first wake and floored at zero, reported 0 on every board, the first wake being the
/// slowest (cold) and so hiding every later one.
fn paced(period_us: u64, wakes: usize, hertz: u32) -> Result<Paced, sys::EspError> {
    let alarm = Alarm::start(period_us)?;
    let mut wake = Samples::new(hertz, wakes);
    // at each wake: the alarms since the first ISR, and the cycles since it
    let mut entries: Vec<(u32, u32)> = Vec::with_capacity(wakes);
    let (mut first, mut count, mut missed) = (None, 0u32, 0u32);
    while entries.len() < wakes {
        let pending = wait_notified();
        let woke = crate::clock::read();
        if pending == 0 {
            continue;
        }
        let stamp = ALARM_TICKS.load(Ordering::Relaxed);
        wake.push(woke.wrapping_sub(stamp));
        missed += pending - 1;
        count += pending;
        // alarms and cycles both from the first wake's own ISR (the first take may hold more than one alarm)
        let (first_stamp, first_count): (u32, u32) = *first.get_or_insert((stamp, count));
        entries.push((count - first_count, stamp.wrapping_sub(first_stamp)));
    }
    drop(alarm);
    Ok(Paced {
        lateness: lateness(&entries, hertz),
        wake,
        missed,
    })
}

/// Each ISR entry's lateness (`entries`: the alarms since the first ISR, the cycles since it) on the grid fitted to
/// them all, the earliest at zero, as samples at `hertz`. The grid's period is the run's own: the counter's
/// calibration is good to ~10 ppm, 50 µs over the 5 s, which would read as a lateness growing all run long.
fn lateness(entries: &[(u32, u32)], hertz: u32) -> Samples {
    let mut samples = Samples::new(hertz, entries.len());
    // the grid a least-squares line through every entry: a line through the first and the last made the first ISR's
    // own lateness (it is cold, the slowest) a ramp under all the others; here it is that one sample's
    let count = entries.len() as f64;
    let (alarms_mean, cycles_mean) = entries.iter().fold((0.0, 0.0), |(alarms, cycles), &(alarm, cycle)| {
        (alarms + f64::from(alarm) / count, cycles + f64::from(cycle) / count)
    });
    let (mut covariance, mut variance) = (0.0, 0.0);
    for &(alarm, cycle) in entries {
        let across = f64::from(alarm) - alarms_mean;
        covariance += across * (f64::from(cycle) - cycles_mean);
        variance += across * across;
    }
    if variance == 0.0 {
        return samples;
    }
    let period = covariance / variance;
    let offsets: Vec<f64> = entries
        .iter()
        .map(|&(alarms, cycles)| f64::from(cycles) - period * f64::from(alarms))
        .collect();
    let earliest = offsets.iter().copied().fold(f64::INFINITY, f64::min);
    for offset in offsets {
        samples.push((offset - earliest).round() as u32);
    }
    samples
}

/// What the control loop measured, each in cycles; the job and its total apart for the steps with a fresh frame (its
/// publish, and the tick the attitude filter steps on) and the steps between (the tick alone), as the flight group's
/// ticks are: one series over both put its p50 on the edge between them.
struct Controlled {
    /// From the ISR to the woken task.
    wake: Samples,
    /// The job on a step with a frame: the frame's publish and the control tick.
    frame_work: Samples,
    /// From the ISR to the end of a step with a frame.
    frame_total: Samples,
    /// The job on a step between frames: the control tick.
    between_work: Samples,
    /// From the ISR to the end of a step between frames.
    between_total: Samples,
    /// The wakes missed (notifications that piled up behind a long job).
    missed: u32,
}

/// The flight loop at `rate` Hz for `wakes` wakes on the flight core at the flight priority, its figures under
/// `control_<rate>hz_*`.
fn control_loop(report: &mut Report, hertz: u32, rate: u64, wakes: usize) {
    let configuration = ThreadSpawnConfiguration {
        pin_to_core: Some(FLIGHT_CORE),
        priority: 20,
        stack_size: CONTROL_STACK,
        ..Default::default()
    };
    configuration.set().ok();
    let spawned = std::thread::Builder::new()
        .stack_size(CONTROL_STACK)
        .spawn(move || controlled(rate, wakes, hertz));
    ThreadSpawnConfiguration::default().set().ok();
    let name = format!("control_{rate}hz");
    match spawned.map(std::thread::JoinHandle::join) {
        Ok(Ok(Ok(mut figures))) => {
            figures.wake.report(report, GROUP, &format!("{name}_wake"));
            figures.frame_work.report(report, GROUP, &format!("{name}_frame_work"));
            figures
                .frame_total
                .report(report, GROUP, &format!("{name}_frame_total"));
            figures
                .between_work
                .report(report, GROUP, &format!("{name}_between_work"));
            figures
                .between_total
                .report(report, GROUP, &format!("{name}_between_total"));
            report.value(GROUP, &format!("{name}_missed"), f64::from(figures.missed), "wakes");
        }
        Ok(Ok(Err(problem))) => report.note(&format!("timing: {name}: {problem}")),
        Ok(Err(_)) => report.note(&format!("timing: {name}: the thread panicked")),
        Err(error) => report.note(&format!("timing: {name}: no thread ({error})")),
    }
}

/// The control loop's body, on its own thread: the flight loop set up and held in GLIDING, then `wakes` paced steps.
fn controlled(rate: u64, wakes: usize, hertz: u32) -> Result<Controlled, String> {
    let mut flight = coludo_bench::flight::FlightLoop::new()?;
    flight.hold(coludo_bench::flight::Stage::Gliding)?;
    let alarm = Alarm::start(1_000_000 / rate).map_err(|error| error.to_string())?;
    let mut figures = Controlled {
        wake: Samples::new(hertz, wakes),
        frame_work: Samples::new(hertz, wakes / 2 + 1),
        frame_total: Samples::new(hertz, wakes / 2 + 1),
        between_work: Samples::new(hertz, wakes / 2 + 1),
        between_total: Samples::new(hertz, wakes / 2 + 1),
        missed: 0,
    };
    while figures.wake.len() < wakes {
        let pending = wait_notified();
        let woke = crate::clock::read();
        if pending == 0 {
            continue;
        }
        let stamp = ALARM_TICKS.load(Ordering::Relaxed);
        let fresh = flight.frame_due();
        flight.step();
        let done = crate::clock::read();
        figures.missed += pending - 1;
        figures.wake.push(woke.wrapping_sub(stamp));
        let (work, total) = if fresh {
            (&mut figures.frame_work, &mut figures.frame_total)
        } else {
            (&mut figures.between_work, &mut figures.between_total)
        };
        work.push(done.wrapping_sub(woke));
        total.push(done.wrapping_sub(stamp));
    }
    drop(alarm);
    Ok(figures)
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
