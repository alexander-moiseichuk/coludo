//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The `pin` commands (doc/specs/proper.md "Pins", milestone P3), registered with crates/gcl: the six signal wires by
//! number while the bus is `pins` (`bus pins` hands them over; any other bus refuses them):
//!
//! - `pin set wire= level=0|1`, `pin float wire= pull=none|up|down`, `pin get wire=`;
//! - `pin pulse wire= level=0|1 us= count= gap_us=` (RMT, 1 us);
//! - `pin pwm wire= hz= duty=` (per mille) or `high_us=`, and `pin pwm wire= off` (LEDC);
//! - `pin count wire= ms= edge=rise|fall|both` (PCNT);
//! - `pin measure wire= ms=` (RMT, 12.5 ns, or 1 us for slow levels);
//! - `pin analog wire=8|9` (ADC1);
//! - `pin loop from= to=`: one jumper between two wires, every layer checked across it (P3's acceptance; a cable
//!   check after). `ok` when all pass, `err mismatch` with the same figures when one fails.

use std::sync::{Arc, Mutex, PoisonError};

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach, Word};
use proper_ui::pins::{analog_channel, pwm_plan, waveform};
use proper_ui::wiring::Bus;

use crate::pins::{Pins, Pull};
use crate::senses::Senses;
use crate::state::{Shared, lock};

/// The registering component.
const OWNER: &str = "pins";

/// The wire every pin command takes.
const WIRE: Parameter = Parameter {
    name: "wire",
    kind: Kind::Integer { low: 4, high: 9 },
    default: None,
    about: "the J1 signal wire, 4..9",
};

/// A level.
const LEVEL: Parameter = Parameter {
    name: "level",
    kind: Kind::Choice(&["0", "1"]),
    default: None,
    about: "low or high",
};

/// `pin set`'s parameters.
const SET: &[Parameter] = &[WIRE, LEVEL];

/// `pin float`'s parameters.
const FLOAT: &[Parameter] = &[
    WIRE,
    Parameter {
        name: "pull",
        kind: Kind::Choice(&["none", "up", "down"]),
        default: Some("none"),
        about: "the C6's 45 kOhm pull",
    },
];

/// `pin get`'s and `pin analog`'s parameter.
const ONLY_WIRE: &[Parameter] = &[WIRE];

/// `pin pulse`'s parameters.
const PULSE: &[Parameter] = &[
    WIRE,
    LEVEL,
    Parameter {
        name: "us",
        kind: Kind::Integer {
            low: 1,
            high: 1_000_000,
        },
        default: Some("10"),
        about: "each pulse's length",
    },
    Parameter {
        name: "count",
        kind: Kind::Integer { low: 1, high: 1000 },
        default: Some("1"),
        about: "how many pulses",
    },
    Parameter {
        name: "gap_us",
        kind: Kind::Integer {
            low: 1,
            high: 1_000_000,
        },
        default: Some("100"),
        about: "between the pulses",
    },
];

/// `pin pwm`'s parameters: hz with duty= or high_us=, or the word off.
const PWM: &[Parameter] = &[
    WIRE,
    Parameter {
        name: "hz",
        kind: Kind::Integer {
            low: 0,
            high: 10_000_000,
        },
        default: Some("0"),
        about: "the frequency, 5..10000000",
    },
    Parameter {
        name: "duty",
        kind: Kind::Integer { low: -1, high: 1000 },
        default: Some("-1"),
        about: "the high share, per mille",
    },
    Parameter {
        name: "high_us",
        kind: Kind::Integer { low: -1, high: 200_000 },
        default: Some("-1"),
        about: "or the high time, us",
    },
];

/// `pin pwm`'s word.
const OFF: &[Word] = &[Word {
    name: "off",
    about: "stop the PWM: the wire floats",
}];

/// `pin count`'s parameters.
const COUNT: &[Parameter] = &[
    WIRE,
    Parameter {
        name: "ms",
        kind: Kind::Integer { low: 1, high: 10_000 },
        default: Some("1000"),
        about: "for how long",
    },
    Parameter {
        name: "edge",
        kind: Kind::Choice(&["rise", "fall", "both"]),
        default: Some("rise"),
        about: "which edges",
    },
];

/// `pin measure`'s parameters.
const MEASURE: &[Parameter] = &[
    WIRE,
    Parameter {
        name: "ms",
        kind: Kind::Integer { low: 1, high: 2000 },
        default: Some("200"),
        about: "the longest wait for a reception",
    },
];

/// `pin loop`'s parameters.
const LOOP: &[Parameter] = &[
    Parameter {
        name: "from",
        kind: Kind::Integer { low: 4, high: 9 },
        default: None,
        about: "the wire driven",
    },
    Parameter {
        name: "to",
        kind: Kind::Integer { low: 4, high: 9 },
        default: None,
        about: "the wire the jumper joins it to, read",
    },
];

/// A pin command: open, from anywhere.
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

/// The answer to a pin command: refused unless the bus is `pins`, else `run`'s result as `ok pin <figures>` or
/// `err refused <why>`.
fn answer(shared: &Shared, run: impl FnOnce() -> Result<Vec<(&'static str, String)>, String>) -> String {
    if lock(shared).menu.bus() != Bus::Pins {
        return cc_protocol::build(
            "err",
            &["refused", "the wires are the bus's: bus pins hands them over"],
            &[],
        );
    }
    match run() {
        Ok(figures) => {
            let pairs: Vec<(&str, &str)> = figures.iter().map(|(key, value)| (*key, value.as_str())).collect();
            cc_protocol::build("ok", &["pin"], &pairs)
        }
        Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
    }
}

/// The pin layer, locked.
fn pins(pins: &Arc<Mutex<Pins>>) -> std::sync::MutexGuard<'_, Pins> {
    pins.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The wire argument (validated 4..9).
fn wire(arguments: &Arguments) -> u8 {
    arguments.integer("wire") as u8
}

/// Registers the pin commands.
pub fn register(shared: &Shared, layer: &Arc<Mutex<Pins>>, senses: &Arc<Mutex<Senses>>) {
    let (state, layer_set) = (shared.clone(), layer.clone());
    let mut commands = vec![command(
        "pin set",
        "drive the wire low or high",
        SET,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let level = arguments.text("level") == "1";
                pins(&layer_set).set(wire(arguments), level)?;
                Ok(vec![
                    ("wire", wire(arguments).to_string()),
                    ("level", u8::from(level).to_string()),
                ])
            })
        }),
    )];
    let (state, layer_float) = (shared.clone(), layer.clone());
    commands.push(command(
        "pin float",
        "the wire an input, with the C6's pull if asked",
        FLOAT,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let pull = match arguments.text("pull") {
                    "up" => Pull::Up,
                    "down" => Pull::Down,
                    _ => Pull::None,
                };
                pins(&layer_float).float(wire(arguments), pull)?;
                Ok(vec![
                    ("wire", wire(arguments).to_string()),
                    ("pull", arguments.text("pull").into()),
                ])
            })
        }),
    ));
    let (state, layer_get) = (shared.clone(), layer.clone());
    commands.push(command(
        "pin get",
        "the wire's level at the pad",
        ONLY_WIRE,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let level = pins(&layer_get).get(wire(arguments))?;
                Ok(vec![
                    ("wire", wire(arguments).to_string()),
                    ("level", u8::from(level).to_string()),
                ])
            })
        }),
    ));
    commands.extend([
        pulse(shared.clone(), layer.clone()),
        pwm(shared.clone(), layer.clone()),
        count(shared.clone(), layer.clone()),
        measure(shared.clone(), layer.clone()),
        analog(shared.clone(), layer.clone(), senses.clone()),
        loop_back(shared.clone(), layer.clone(), senses.clone()),
    ]);
    gcl::register(commands);
}

/// `pin pulse`.
fn pulse(state: Shared, layer: Arc<Mutex<Pins>>) -> Command {
    command(
        "pin pulse",
        "timed pulses on a floating wire (RMT, 1 us): a reset or XSHUT pulse, a wake-up",
        PULSE,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let level = arguments.text("level") == "1";
                let (us, count, gap) = (
                    arguments.integer("us") as u32,
                    arguments.integer("count") as u32,
                    arguments.integer("gap_us") as u32,
                );
                let train = pins(&layer).pulse(wire(arguments), level, us, count, gap)?;
                Ok(vec![
                    ("wire", wire(arguments).to_string()),
                    ("pulses", count.to_string()),
                    ("train_us", train.to_string()),
                ])
            })
        }),
    )
}

/// `pin pwm`.
fn pwm(state: Shared, layer: Arc<Mutex<Pins>>) -> Command {
    let mut command = command(
        "pin pwm",
        "a steady PWM (LEDC): hz= with duty= per mille or high_us=; off stops it",
        PWM,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let wire = wire(arguments);
                if arguments.word("off") {
                    pins(&layer).pwm_off(wire)?;
                    return Ok(vec![("wire", wire.to_string()), ("pwm", "off".into())]);
                }
                let given = |name: &str| u32::try_from(arguments.integer(name)).ok();
                let plan = pwm_plan(arguments.integer("hz") as u32, given("duty"), given("high_us"))?;
                pins(&layer).pwm(wire, plan)?;
                Ok(vec![
                    ("wire", wire.to_string()),
                    ("hz", plan.hz.to_string()),
                    ("bits", plan.bits.to_string()),
                    ("duty_counts", plan.duty.to_string()),
                ])
            })
        }),
    );
    command.bare_words = OFF;
    command
}

/// `pin count`.
fn count(state: Shared, layer: Arc<Mutex<Pins>>) -> Command {
    command(
        "pin count",
        "edges counted on a floating wire (PCNT): a data-ready rate, a PPS",
        COUNT,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let ms = arguments.integer("ms") as u32;
                let edges = pins(&layer).count(wire(arguments), ms, arguments.text("edge"))?;
                Ok(vec![
                    ("wire", wire(arguments).to_string()),
                    ("edges", edges.to_string()),
                    ("per_second", format!("{:.1}", edges as f64 * 1000.0 / f64::from(ms))),
                ])
            })
        }),
    )
}

/// `pin measure`.
fn measure(state: Shared, layer: Arc<Mutex<Pins>>) -> Command {
    command(
        "pin measure",
        "each high and low time on a floating wire (RMT): a PWM, a clock, a pulse train",
        MEASURE,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let (levels, tick_ns) = pins(&layer).measure(wire(arguments), arguments.integer("ms") as u32)?;
                let mut figures = vec![
                    ("wire", wire(arguments).to_string()),
                    ("levels", levels.len().to_string()),
                    ("tick_ns", tick_ns.to_string()),
                ];
                if let Some(wave) = waveform(&levels, tick_ns) {
                    figures.extend([
                        ("highs", wave.highs.to_string()),
                        ("high_ns", format!("{:.0}", wave.high_ns.0)),
                        ("lows", wave.lows.to_string()),
                        ("low_ns", format!("{:.0}", wave.low_ns.0)),
                    ]);
                    if let (Some(hz), Some(duty)) = (wave.frequency_hz(), wave.duty_permille()) {
                        figures.extend([("hz", format!("{hz:.1}")), ("duty", format!("{duty:.1}"))]);
                    }
                }
                Ok(figures)
            })
        }),
    )
}

/// `pin analog`.
fn analog(state: Shared, layer: Arc<Mutex<Pins>>, senses: Arc<Mutex<Senses>>) -> Command {
    command(
        "pin analog",
        "the voltage on wire 8 or 9 (ADC1)",
        ONLY_WIRE,
        Box::new(move |arguments: &Arguments| {
            answer(&state, || {
                let wire = wire(arguments);
                let channel = analog_channel(wire).ok_or("only wires 8 and 9 reach ADC1")?;
                let reading = pins(&layer).analog(wire, || {
                    senses.lock().unwrap_or_else(PoisonError::into_inner).analog_mv(channel)
                })?;
                let millivolts = reading
                    .map_err(|error| error.to_string())?
                    .ok_or("the ADC read failed")?;
                Ok(vec![("wire", wire.to_string()), ("mv", millivolts.to_string())])
            })
        }),
    )
}

/// `pin loop`.
fn loop_back(state: Shared, layer: Arc<Mutex<Pins>>, senses: Arc<Mutex<Senses>>) -> Command {
    command(
        "pin loop",
        "a jumper between two wires checked by every layer: level, PWM, count, fast PWM, pulses (analog on 8/9)",
        LOOP,
        Box::new(move |arguments: &Arguments| {
            if lock(&state).menu.bus() != Bus::Pins {
                return cc_protocol::build(
                    "err",
                    &["refused", "the wires are the bus's: bus pins hands them over"],
                    &[],
                );
            }
            let (from, to) = (arguments.integer("from") as u8, arguments.integer("to") as u8);
            let mut read = || {
                analog_channel(to).and_then(|channel| {
                    senses
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .analog_mv(channel)
                        .ok()
                        .flatten()
                })
            };
            let analog: Option<&mut dyn FnMut() -> Option<i32>> = if analog_channel(to).is_some() {
                Some(&mut read)
            } else {
                None
            };
            let checks = match pins(&layer).loop_back(from, to, analog) {
                Ok(checks) => checks,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            let failed = checks.iter().filter(|check| !check.pass).count();
            let mut figures: Vec<(&str, String)> = vec![
                ("from", from.to_string()),
                ("to", to.to_string()),
                ("passed", (checks.len() - failed).to_string()),
                ("failed", failed.to_string()),
            ];
            figures.extend(checks.iter().map(|check| {
                (
                    check.name,
                    format!("{}:{}", if check.pass { "pass" } else { "FAIL" }, check.seen),
                )
            }));
            let pairs: Vec<(&str, &str)> = figures.iter().map(|(key, value)| (*key, value.as_str())).collect();
            if failed == 0 {
                cc_protocol::build("ok", &["pin", "loop"], &pairs)
            } else {
                cc_protocol::build("err", &["mismatch", "pin loop"], &pairs)
            }
        }),
    )
}
