//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The servo commands (doc/specs/proper.md "Buses", P8), while the bus is `servo`: `servo move us=` (a 50 Hz pulse
//! on wire 9 and the current it then draws), `servo off` (the pulses stop: the servo goes limp), and the servo half of
//! `validate`: the flight drivers' probe sweep (proper_ui::servo) driven here, its power read from the power thread.
//! An ALERT stops a sweep: the power thread floated every wire already, and the servo let go.

use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};
use std::time::Duration;

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::servo::{self, PROBE_SAMPLE_MS, PROBE_SAMPLES, PROBE_SETTLE_MS, Sweep};
use proper_ui::wiring::Bus;

use crate::pins::Pins;
use crate::state::{Shared, lock};

/// The registering component.
const OWNER: &str = "servo";

/// A servo's signal: wire 9.
const SIGNAL: u8 = 9;

/// The rest current's wait with the pulses off, ms: the last move's tail gone.
const REST_MS: u64 = 300;

/// The pin layer the servo commands drive, set at registration (the pin commands' own).
static PINS: OnceLock<Arc<Mutex<Pins>>> = OnceLock::new();

/// `servo move`'s parameters.
const MOVE: &[Parameter] = &[Parameter {
    name: "us",
    kind: Kind::Integer { low: 500, high: 2500 },
    default: None,
    about: "the pulse width, us (1500: the middle)",
}];

/// A servo command: open, from anywhere.
fn command(words: &'static str, about: &'static str, parameters: &'static [Parameter], run: gcl::Run) -> Command {
    Command {
        owner: OWNER,
        words,
        about,
        gate: Gate::Open,
        reach: Reach::Everywhere,
        parameters,
        bare_words: &[],
        run,
    }
}

/// The pin layer, locked.
fn pins() -> Result<MutexGuard<'static, Pins>, String> {
    let pins = PINS.get().ok_or("the servo commands are not set up")?;
    Ok(pins.lock().unwrap_or_else(PoisonError::into_inner))
}

/// A command begins: refused unless the bus is `servo`.
fn begin(shared: &Shared) -> Result<(), String> {
    if lock(shared).menu.bus() != Bus::Servo {
        return Err("the wires are the bus's: bus servo hands them over".into());
    }
    Ok(())
}

/// The part's power now, mW: its true current times the 5 V; None before both are read.
fn power_mw(shared: &Shared) -> Option<i32> {
    let state = lock(shared);
    let (microamps, millivolts) = (state.power.part_ua()?, state.power.vbus_mv()?);
    Some((i64::from(microamps) * i64::from(millivolts) / 1_000_000) as i32)
}

/// The power at the shunt's top, mW: the INA226's saturated current (true) times the 5 V.
fn top_mw(shared: &Shared) -> Option<i32> {
    let state = lock(shared);
    let top_ua = state.power.calibration.current_ua(SHUNT_TOP_UA);
    Some((i64::from(top_ua) * i64::from(state.power.vbus_mv()?) / 1_000_000) as i32)
}

/// The INA226's reading where proper's 0.1 Ohm shunt saturates, uA (+81.92 mV).
const SHUNT_TOP_UA: i32 = 819_200;

/// The part's true current now, uA.
fn current_ua(shared: &Shared) -> Option<i32> {
    lock(shared).power.part_ua()
}

/// The ALERTs counted so far.
fn alerts(shared: &Shared) -> u32 {
    lock(shared).power.alerts
}

/// The flight drivers' probe sweep on the type `name` (proper_ui::servo): the rest current with the pulses off,
/// neutral and [`PROBE_SETTLE_MS`] for the baseline, then each stop sampled [`PROBE_SAMPLES`] times
/// [`PROBE_SAMPLE_MS`] apart; the pulses off after, whatever happened.
///
/// Errors: an unknown type, the pin layer refused, or an ALERT tripped during the sweep.
pub fn sweep(shared: &Shared, name: &str) -> Result<Sweep, String> {
    let driver = servo::servo(name).ok_or(format!("no servo type {name} ({})", servo::SERVOS.join(", ")))?;
    let stops = servo::stops(&driver);
    let started = alerts(shared);
    let measured = (|| -> Result<Sweep, String> {
        let _ = pins()?.pwm_off(SIGNAL);
        std::thread::sleep(Duration::from_millis(REST_MS));
        let mut sweep = Sweep {
            rest_ua: current_ua(shared),
            top_mw: top_mw(shared),
            ..Sweep::default()
        };
        let tripped = || {
            (alerts(shared) != started)
                .then(|| "the ALERT tripped: every wire floats, the servo let go (power limit ma=?)".to_string())
        };
        pins()?.servo(SIGNAL, stops[2].2 as u32)?;
        std::thread::sleep(Duration::from_millis(u64::from(PROBE_SETTLE_MS)));
        (sweep.baseline_mw, sweep.hold_ua) = (power_mw(shared), current_ua(shared));
        for (_, _, pulse_us) in stops {
            pins()?.servo(SIGNAL, pulse_us as u32)?;
            let mut samples = Vec::with_capacity(PROBE_SAMPLES as usize);
            for _ in 0..PROBE_SAMPLES {
                std::thread::sleep(Duration::from_millis(u64::from(PROBE_SAMPLE_MS)));
                if let Some(why) = tripped() {
                    return Err(why);
                }
                samples.extend(power_mw(shared));
            }
            sweep.samples_mw.push(samples);
        }
        Ok(sweep)
    })();
    if let Ok(mut pins) = pins() {
        let _ = pins.pwm_off(SIGNAL);
    }
    measured
}

/// validate on the servo bus: the sweep on the type `part` (the SG90 when none is named), one `result;validate;servo;...`
/// line; the page's lines and the console's figures.
///
/// Errors: not on the servo bus, or the sweep failed.
pub fn validate_part(shared: &Shared, part: Option<&str>) -> Result<crate::i2c_commands::Ran, String> {
    begin(shared)?;
    let name = part.unwrap_or("sg90");
    let validation = servo::validation(name, &sweep(shared, name)?);
    let verdict = validation.verdict.word();
    let why = if validation.reasons.is_empty() {
        validation.detail.clone()
    } else {
        validation.reasons.join(", ")
    };
    crate::console::say(&format!("result;validate;servo;{name};wire9;{verdict};{why}"));
    let figures = vec![
        (name.to_string(), verdict.to_string()),
        (format!("{name}_reads"), validation.detail),
        (format!("{name}_page"), validation.lines.join(" / ")),
    ];
    Ok((validation.lines, figures))
}

/// Registers the servo commands on the pin layer `layer` (the pin commands' own).
pub fn register(shared: &Shared, layer: &Arc<Mutex<Pins>>) {
    let _ = PINS.set(layer.clone());
    let state = shared.clone();
    let moved = command(
        "servo move",
        "a 50 Hz pulse of us= on wire 9, held; the current 300 ms after",
        MOVE,
        Box::new(move |arguments: &Arguments| {
            let us = arguments.integer("us") as u32;
            let moved = begin(&state).and_then(|()| pins()?.servo(SIGNAL, us));
            if let Err(why) = moved {
                return cc_protocol::build("err", &["refused", &why], &[]);
            }
            std::thread::sleep(Duration::from_millis(REST_MS));
            let current =
                current_ua(&state).map_or("?".to_string(), |microamps| format!("{:.1}", microamps as f32 / 1000.0));
            cc_protocol::build("ok", &["servo", "move"], &[("us", &us.to_string()), ("ma", &current)])
        }),
    );
    let state = shared.clone();
    let off = command(
        "servo off",
        "the pulses stop on wire 9: the servo goes limp",
        &[],
        Box::new(move |_| {
            let stopped = begin(&state).and_then(|()| pins()?.pwm_off(SIGNAL));
            match stopped {
                Ok(()) => cc_protocol::build("ok", &["servo", "off"], &[]),
                Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
            }
        }),
    );
    gcl::register(vec![moved, off]);
}
