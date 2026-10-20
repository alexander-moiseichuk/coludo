//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The runner (doc/specs/proper.md "Software", its third thread): the menu's actions one at a time, off the UI loop, so
//! a validate's seconds neither freeze the screen nor starve the UI loop's watchdog. The UI loop hands an action over
//! and draws on (the page the menu left says it runs); the action leaves its result page in the state.

use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use proper_ui::menu::{Action, Page};
use proper_ui::validate::PressureTrace;
use proper_ui::wiring::Bus;

use crate::i2c_commands;
use crate::state::{Shared, lock};
use crate::test_bus::TestBus;

/// The runner's stack: the drivers and the result pages' text.
const STACK: usize = 16 << 10;

/// Starts the runner; the sender takes the menu's actions.
///
/// Errors: the thread could not start.
pub fn spawn(shared: Shared, test_bus: Arc<Mutex<TestBus>>) -> anyhow::Result<Sender<Action>> {
    let (sender, actions) = channel();
    std::thread::Builder::new()
        .name("runner".into())
        .stack_size(STACK)
        .spawn(move || {
            for action in actions {
                run(&shared, &test_bus, action);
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

/// The test bus, locked.
fn locked(test_bus: &Mutex<TestBus>) -> std::sync::MutexGuard<'_, TestBus> {
    test_bus.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Runs one action (the I2C probe, the straps, validate, tune, the live view); its result page after.
fn run(shared: &Shared, test_bus: &Mutex<TestBus>, action: Action) {
    // an action runs on the bus it was asked on: one queued before a bus change does not run on the new bus's wires
    let bus = lock(shared).menu.bus();
    let fits = bus == Bus::I2c
        || (bus == Bus::Spi && matches!(action, Action::Probe | Action::Validate | Action::Tune))
        || (bus == Bus::Uart && matches!(action, Action::Probe | Action::Validate));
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
            let lines = match crate::uart_commands::validate_part(test_bus) {
                Ok((page, _)) => page,
                Err(why) => vec!["validate failed:".into(), why],
            };
            lock(shared).menu.result("uart validate".into(), lines);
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
