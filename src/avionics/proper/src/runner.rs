//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The runner (doc/specs/proper.md "Software", its third thread): the menu's actions one at a time, off the UI loop, so
//! a validate's seconds neither freeze the screen nor starve the UI loop's watchdog. The UI loop hands an action over
//! and draws on (the page the menu left says it runs); the action leaves its result page in the state.

use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use proper_ui::menu::{Action, Page};
use proper_ui::uart::{self, Listener};
use proper_ui::validate::{PressureTrace, TRACE_FULL};
use proper_ui::wiring::Bus;

use crate::field_log;
use crate::i2c_commands;
use crate::state::{Shared, lock};
use crate::test_bus::TestBus;

/// The runner's stack: the drivers and the result pages' text.
const STACK: usize = 16 << 10;

/// Starts the runner; the sender takes the menu's actions.
///
/// Errors: the thread could not start.
pub fn spawn(shared: Shared, test_bus: Arc<Mutex<TestBus>>, log: field_log::Shared) -> anyhow::Result<Sender<Action>> {
    let (sender, actions) = channel();
    std::thread::Builder::new()
        .name("runner".into())
        .stack_size(STACK)
        .spawn(move || {
            for action in actions {
                run(&shared, &test_bus, &log, action);
            }
        })?;
    Ok(sender)
}

/// How often the live view reads its parts.
const LIVE_PERIOD: Duration = Duration::from_millis(200);

/// The live view: the probe's parts on their flight drivers, set up, then read every [`LIVE_PERIOD`] while the live
/// page is shown; the page's lines from each round.
fn live(shared: &Shared, test_bus: &Mutex<TestBus>) {
    let parts =
        i2c_commands::targets(shared, test_bus, None, None).and_then(|targets| locked(test_bus).live_parts(&targets));
    let mut parts = match parts {
        Ok(parts) if !parts.is_empty() => parts,
        Ok(_) => return lock(shared).menu.live(vec!["no part set up".into()], None),
        Err(why) => return lock(shared).menu.live(vec!["no live view:".into(), why], None),
    };
    let mut trace = PressureTrace::default();
    while lock(shared).menu.page() == Page::Live {
        let (mut lines, pressure) = locked(test_bus)
            .live(&mut parts)
            .unwrap_or_else(|why| (vec!["the read failed:".into(), why], None));
        let bars = pressure.map(|pressure| {
            trace.push(pressure);
            lines.extend(trace.span_line());
            trace.bars()
        });
        lock(shared).menu.live(lines, bars);
        std::thread::sleep(LIVE_PERIOD);
    }
}

/// The field page's solution rate is counted over this window (a second's count jitters by one).
const RATE_WINDOW: Duration = Duration::from_secs(5);

/// How often the field page polls a u-blox's MON-HW (the antenna, the AGC, the noise, the jamming).
const HARDWARE_POLL: Duration = Duration::from_secs(2);

/// The GNSS field page (P7, the sky view): the sky every second asked of the module the probe named (RAM only), then
/// the module read every [`LIVE_PERIOD`] through the flight engine and the field page (proper_ui::field) while the
/// live page is shown, a u-blox's MON-HW polled every [`HARDWARE_POLL`]; the page's lines and a bar a satellite, the
/// solutions counted over each second.
fn uart_live(shared: &Shared, test_bus: &Mutex<TestBus>, log: &field_log::Shared) {
    let (module, ublox) = match locked(test_bus).uart_module() {
        Some(named) => named,
        None => {
            return lock(shared)
                .menu
                .live(vec!["no module named:".into(), "probe first".into()], None);
        }
    };
    let baud = locked(test_bus).uart_baud();
    // what waited in the buffer since validate (the result page's seconds) is not this page's
    if let Err(why) = locked(test_bus).uart(baud).map(|driver| driver.clear_rx()) {
        return lock(shared).menu.live(vec!["the uart failed:".into(), why], None);
    }
    for frame in uart::field_sky(&module) {
        if let Err(why) = locked(test_bus).uart_send(baud, &frame) {
            return lock(shared)
                .menu
                .live(vec!["the sky request failed:".into(), why], None);
        }
        std::thread::sleep(Duration::from_millis(80));
    }
    let started_us = crate::test_bus::now_us();
    let mut listener = Listener::for_field(started_us);
    let (mut second, mut per_second) = (std::time::Instant::now(), 0);
    // the solutions counted at each tick of the last RATE_WINDOW: the rate over it, smoother than a second's count
    let mut ticks: std::collections::VecDeque<(std::time::Instant, u32)> =
        std::collections::VecDeque::from([(second, 0)]);
    // the session's head in the log; a log that refuses (full) stops logging, never the page
    let mut logging = field_log::locked(log).as_mut().is_some_and(|log| {
        let head = format!(
            "# session: {module} at {baud} baud, proper up {} s\n{}\n",
            started_us / 1_000_000,
            proper_ui::field::LOG_HEADER
        );
        log.append(&head).is_ok()
    });
    let mut polled = std::time::Instant::now() - HARDWARE_POLL;
    while lock(shared).menu.page() == Page::Live {
        if ublox && polled.elapsed() >= HARDWARE_POLL {
            polled = std::time::Instant::now();
            let _ = locked(test_bus).uart_send(baud, &uart::hardware_poll());
        }
        let ms = LIVE_PERIOD.as_millis() as u32;
        if let Err(why) = locked(test_bus).uart_feed(&mut listener, ms) {
            return lock(shared).menu.live(vec!["the read failed:".into(), why], None);
        }
        // a steady second (not re-anchored at each 200 ms read, which skipped a row now and then); the rate over the
        // last RATE_WINDOW of ticks
        let tick = second.elapsed() >= Duration::from_secs(1);
        if tick {
            let now = std::time::Instant::now();
            let solutions = listener.heard().solutions();
            while ticks.len() > 1
                && ticks
                    .front()
                    .is_some_and(|(at, _)| now.duration_since(*at) > RATE_WINDOW)
            {
                ticks.pop_front();
            }
            if let Some((at, then)) = ticks.front() {
                let window = now.duration_since(*at).as_millis().max(1);
                per_second = (((solutions - then) as u128 * 1000 + window / 2) / window) as u32;
            }
            ticks.push_back((now, solutions));
            second += Duration::from_secs(1);
            if second.elapsed() >= Duration::from_secs(1) {
                second = std::time::Instant::now();
            }
        }
        let Some(field) = listener.field() else {
            return;
        };
        if tick && logging {
            let row = format!("{}\n", field.row(crate::test_bus::now_us(), per_second));
            logging = field_log::locked(log)
                .as_mut()
                .is_some_and(|log| log.append(&row).is_ok());
        }
        let now = crate::test_bus::now_us();
        let mut lines = vec![module.clone()];
        lines.extend(field.lines(now, per_second));
        lock(shared).menu.live(lines, Some(field.bars(TRACE_FULL)));
    }
}

/// The test bus, locked.
fn locked(test_bus: &Mutex<TestBus>) -> std::sync::MutexGuard<'_, TestBus> {
    test_bus.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Runs one action (the I2C probe, the straps, validate, tune, the live view); its result page after.
fn run(shared: &Shared, test_bus: &Mutex<TestBus>, log: &field_log::Shared, action: Action) {
    // an action runs on the bus it was asked on: one queued before a bus change does not run on the new bus's wires
    let bus = lock(shared).menu.bus();
    let fits = bus == Bus::I2c
        || (bus == Bus::Spi && matches!(action, Action::Probe | Action::Validate | Action::Tune))
        || (bus == Bus::Uart && matches!(action, Action::Probe | Action::Validate | Action::Live))
        || (bus == Bus::Servo && matches!(action, Action::Validate));
    if !fits {
        let lines = vec![format!("not on {}:", bus.name()), "nothing ran".into()];
        return lock(shared).menu.result(bus.name().into(), lines);
    }
    locked(test_bus).begin();
    match action {
        Action::Validate if bus == Bus::Spi => {
            let lines = match crate::spi_commands::validate_part(shared, test_bus, None) {
                Ok((page, _)) => page,
                Err(why) => vec!["validate failed:".into(), why],
            };
            lock(shared).menu.result("spi validate".into(), lines);
        }
        Action::Tune if bus == Bus::Spi => {
            let lines = match crate::spi_commands::tune_part(shared, test_bus, None, (1_000_000, 40_000_000)) {
                Ok((page, _)) => page,
                Err(why) => vec!["tune failed:".into(), why],
            };
            lock(shared).menu.result("spi tune".into(), lines);
        }
        Action::Validate if bus == Bus::Uart => {
            let validated = crate::uart_commands::validate_part(test_bus);
            let mut state = lock(shared);
            match validated {
                Ok((page, _)) => {
                    state.menu.result("uart validate".into(), page);
                    state.menu.offer_live();
                }
                Err(why) => state
                    .menu
                    .result("uart validate".into(), vec!["validate failed:".into(), why]),
            }
        }
        Action::Live if bus == Bus::Uart => uart_live(shared, test_bus, log),
        Action::Validate if bus == Bus::Servo => {
            let lines = match crate::servo_commands::validate_part(shared, None) {
                Ok((page, _)) => page,
                Err(why) => vec!["validate failed:".into(), why],
            };
            lock(shared).menu.result("servo validate".into(), lines);
        }
        Action::Probe if bus == Bus::Uart => {
            let probed = locked(test_bus).uart_probe();
            let lines = match probed {
                Ok(found) => {
                    let (lines, result) = crate::uart_commands::report(&mut lock(shared), &found);
                    crate::console::say(&result);
                    lines
                }
                Err(why) => vec!["the probe failed:".into(), why],
            };
            lock(shared).menu.result("uart probe".into(), lines);
        }
        Action::Probe if bus == Bus::Spi => {
            let lines = match crate::spi_commands::probe_found(shared, test_bus) {
                Ok(found) => {
                    let (lines, results) = crate::spi_commands::report(&mut lock(shared), &found);
                    i2c_commands::say_all(&results);
                    lines
                }
                Err(why) => vec!["the probe failed:".into(), why],
            };
            lock(shared).menu.result("spi probe".into(), lines);
        }
        Action::Probe => {
            let probed = locked(test_bus).probe();
            let lines = match probed {
                Ok(report) => {
                    let lines = i2c_commands::report(&mut lock(shared), &report);
                    i2c_commands::say_all(&report.result_lines());
                    lines
                }
                Err(why) => vec!["the probe failed:".into(), why],
            };
            lock(shared).menu.result("i2c probe".into(), lines);
        }
        Action::Straps => {
            let scanned = locked(test_bus).straps();
            let lines = match scanned {
                Ok((low, high)) => {
                    let (lines, verdict) = i2c_commands::straps(&mut lock(shared), &low, &high);
                    crate::console::say(&i2c_commands::straps_line(&verdict));
                    lines
                }
                Err(why) => vec!["the straps failed:".into(), why],
            };
            lock(shared).menu.result("i2c straps".into(), lines);
        }
        Action::Validate => {
            let validated = i2c_commands::validate_parts(shared, test_bus, None, None);
            let mut state = lock(shared);
            match validated {
                Ok((page, _)) => {
                    state.menu.result("i2c validate".into(), page);
                    state.menu.offer_live();
                }
                Err(why) => state
                    .menu
                    .result("i2c validate".into(), vec!["validate failed:".into(), why]),
            }
        }
        Action::Live => live(shared, test_bus),
        Action::Tune => {
            let lines = match i2c_commands::tune_parts(shared, test_bus, None, None, (100_000, 1_000_000)) {
                Ok((page, _)) => page,
                Err(why) => vec!["tune failed:".into(), why],
            };
            lock(shared).menu.result("i2c tune".into(), lines);
        }
    }
}
