//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The runner (doc/specs/proper.md "Software", its third thread): the menu's actions one at a time, off the UI loop, so
//! a validate's seconds neither freeze the screen nor starve the UI loop's watchdog. The UI loop hands an action over
//! and draws on (the page the menu left says it runs); the action leaves its result page in the state.

use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};

use proper_ui::menu::Action;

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

/// The test bus, locked.
fn locked(test_bus: &Mutex<TestBus>) -> std::sync::MutexGuard<'_, TestBus> {
    test_bus.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Runs one action (the I2C probe, the straps' steps, validate, tune); its result page after.
fn run(shared: &Shared, test_bus: &Mutex<TestBus>, action: Action) {
    match action {
        Action::Probe => {
            let probed = locked(test_bus).probe();
            let mut state = lock(shared);
            let lines = match probed {
                Ok(report) => i2c_commands::report(&mut state, &report),
                Err(why) => vec!["the probe failed:".into(), why],
            };
            state.menu.result("i2c probe".into(), lines);
        }
        Action::StrapDrive(level) => {
            let driven = locked(test_bus).strap(Some(level));
            let mut state = lock(shared);
            let lines = match driven {
                Ok(()) => vec![
                    format!("sdo (wire 6) {}", if level { "high" } else { "low" }),
                    String::new(),
                    "unplug the part,".into(),
                    "plug it back in,".into(),
                    "then push".into(),
                ],
                Err(why) => vec!["sdo not driven:".into(), why],
            };
            state.menu.result("i2c straps".into(), lines);
            state.menu.awaiting_replug(Some(level));
        }
        Action::StrapScan(level) => {
            let scanned = {
                let mut bus = locked(test_bus);
                let scanned = bus.strap_scan(level);
                if level || scanned.is_err() {
                    let _ = bus.strap(None);
                }
                scanned
            };
            match scanned {
                Ok(None) => run(shared, test_bus, Action::StrapDrive(true)),
                Ok(Some((low, high))) => i2c_commands::straps(&mut lock(shared), &low, &high),
                Err(why) => lock(shared)
                    .menu
                    .result("i2c straps".into(), vec!["the scan failed:".into(), why]),
            }
        }
        Action::StrapRelease => {
            let _ = locked(test_bus).strap(None);
        }
        Action::Validate => {
            let lines = match i2c_commands::validate_parts(shared, test_bus, None, None) {
                Ok((page, _)) => page,
                Err(why) => vec!["validate failed:".into(), why],
            };
            lock(shared).menu.result("i2c validate".into(), lines);
        }
        Action::Tune => {
            let lines = match i2c_commands::tune_parts(shared, test_bus, None, None, (100_000, 1_000_000)) {
                Ok((page, _)) => page,
                Err(why) => vec!["tune failed:".into(), why],
            };
            lock(shared).menu.result("i2c tune".into(), lines);
        }
    }
}
