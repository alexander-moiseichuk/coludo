//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The I2C commands (doc/specs/proper.md "Actions", "Buses", P4), while the bus is `i2c`:
//!
//! - `scan`: one scan, every address that answered; `probe`: the lines, two scans and the id reads, the checklist's
//!   wires proven or refuted, one `result;...` line per address;
//! - `i2c speed hz=`, `i2c write address= bytes=`, `i2c read address= count= [bytes=] [expect=]` (`.` any nibble: a
//!   mismatch answers `err mismatch`), `i2c general-call`.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::probe::{Report, matches, pattern};
use proper_ui::wiring::Bus;

use crate::state::{Shared, State, lock};
use crate::test_bus::TestBus;

/// The registering component.
const OWNER: &str = "i2c";

/// An address in hex.
const ADDRESS: Parameter = Parameter {
    name: "address",
    kind: Kind::Hex { most: 1 },
    default: None,
    about: "the 7-bit address in hex (63)",
};

/// `i2c speed`'s parameter.
const SPEED: &[Parameter] = &[Parameter {
    name: "hz",
    kind: Kind::Integer {
        low: 10_000,
        high: 1_000_000,
    },
    default: None,
    about: "the clock (the C6 is specified to 400 kHz)",
}];

/// `i2c write`'s parameters.
const WRITE: &[Parameter] = &[
    ADDRESS,
    Parameter {
        name: "bytes",
        kind: Kind::Hex { most: 32 },
        default: None,
        about: "the bytes in hex (efc8)",
    },
];

/// `i2c read`'s parameters.
const READ: &[Parameter] = &[
    ADDRESS,
    Parameter {
        name: "count",
        kind: Kind::Integer { low: 1, high: 32 },
        default: Some("1"),
        about: "how many bytes to read",
    },
    Parameter {
        name: "bytes",
        kind: Kind::Hex { most: 32 },
        default: Some(""),
        about: "written first (a register), none for a plain read",
    },
    Parameter {
        name: "expect",
        kind: Kind::Text,
        default: Some(""),
        about: "the bytes it must read, hex with . for any nibble (..6c); a mismatch answers err mismatch",
    },
];

/// An I2C command: open, from anywhere.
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

/// The test bus, locked.
fn test_bus(bus: &Arc<Mutex<TestBus>>) -> MutexGuard<'_, TestBus> {
    bus.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Refused unless the bus is `i2c`.
fn on_i2c(shared: &Shared) -> Result<(), String> {
    if lock(shared).menu.bus() == Bus::I2c {
        Ok(())
    } else {
        Err("the wires are the bus's: bus i2c hands them over".into())
    }
}

/// An `ok` line from figures, or `err refused <why>`.
fn answer(words: &[&str], outcome: Result<Vec<(&'static str, String)>, String>) -> String {
    match outcome {
        Ok(figures) => {
            let pairs: Vec<(&str, &str)> = figures.iter().map(|(key, value)| (*key, value.as_str())).collect();
            cc_protocol::build("ok", words, &pairs)
        }
        Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
    }
}

/// Addresses as hex, comma-separated.
fn hex_list(addresses: &[u8]) -> String {
    let list: Vec<String> = addresses.iter().map(|address| format!("{address:02x}")).collect();
    if list.is_empty() { "none".into() } else { list.join(",") }
}

/// A probe's report carried into the state: the checklist proven or refuted (when it is the I2C one), the result
/// lines printed; the result page's lines.
pub fn report(state: &mut State, report: &Report) -> Vec<String> {
    if state.menu.checklist().bus() == Bus::I2c {
        for (wire, proof) in report.proofs() {
            match proof {
                Ok(evidence) => state.menu.checklist_mut().prove(wire, evidence),
                Err(hint) => state.menu.checklist_mut().refute(wire, hint),
            }
        }
    }
    for line in report.result_lines() {
        crate::console::say(&line);
    }
    report.lines()
}

/// Registers the I2C commands.
pub fn register(shared: &Shared, bus: &Arc<Mutex<TestBus>>) {
    let (state, port) = (shared.clone(), bus.clone());
    let mut commands = vec![command(
        "scan",
        "one scan of the test bus: every address that answered",
        &[],
        Box::new(move |_| {
            let outcome = on_i2c(&state)
                .and_then(|()| test_bus(&port).scan())
                .map(|found| vec![("found", hex_list(&found))]);
            answer(&["scan"], outcome)
        }),
    )];
    let (state, port) = (shared.clone(), bus.clone());
    commands.push(command(
        "probe",
        "the lines, two scans and each address identified; the checklist proven; result lines printed",
        &[],
        Box::new(move |_| {
            let found = match on_i2c(&state).and_then(|()| test_bus(&port).probe()) {
                Ok(found) => found,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            report(&mut lock(&state), &found);
            let mut figures: Vec<(String, String)> = vec![
                ("sda".into(), if found.sda_high { "high" } else { "low" }.into()),
                ("scl".into(), if found.scl_high { "high" } else { "low" }.into()),
                ("found".into(), hex_list(&found.found)),
                ("once_only".into(), hex_list(&found.ghosts)),
            ];
            figures.extend(found.identities.iter().map(|identity| {
                (
                    format!("0x{:02x}", identity.address),
                    format!("{}: {}", identity.part.unwrap_or("?"), identity.detail),
                )
            }));
            let pairs: Vec<(&str, &str)> = figures
                .iter()
                .map(|(key, value)| (key.as_str(), value.as_str()))
                .collect();
            cc_protocol::build("ok", &["probe"], &pairs)
        }),
    ));
    commands.extend([
        speed(shared.clone(), bus.clone()),
        write(shared.clone(), bus.clone()),
        read(shared.clone(), bus.clone()),
        general_call(shared.clone(), bus.clone()),
    ]);
    gcl::register(commands);
}

/// `i2c speed hz=`.
fn speed(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "i2c speed",
        "the test bus's clock for the transfers after",
        SPEED,
        Box::new(move |arguments: &Arguments| {
            let hz = arguments.integer("hz") as u32;
            let outcome = on_i2c(&state)
                .and_then(|()| test_bus(&port).speed(hz))
                .map(|()| vec![("hz", hz.to_string())]);
            answer(&["i2c", "speed"], outcome)
        }),
    )
}

/// `i2c write address= bytes=`.
fn write(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "i2c write",
        "one write to the address",
        WRITE,
        Box::new(move |arguments: &Arguments| {
            let (address, bytes) = (arguments.hex("address")[0], arguments.hex("bytes"));
            let outcome = on_i2c(&state).and_then(|()| {
                let mut bus = test_bus(&port);
                embedded_hal::i2c::I2c::write(bus.port()?, address, &bytes)
                    .map_err(|error| format!("0x{address:02x}: {error}"))?;
                Ok(vec![
                    ("address", format!("{address:02x}")),
                    ("written", bytes.len().to_string()),
                ])
            });
            answer(&["i2c", "write"], outcome)
        }),
    )
}

/// `i2c read address= count= [bytes=] [expect=]`.
fn read(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "i2c read",
        "a write of bytes= (a register) if given, then a read of count=; expect= checks them",
        READ,
        Box::new(move |arguments: &Arguments| {
            let address = arguments.hex("address")[0];
            let (register, expect) = (arguments.hex("bytes"), arguments.text("expect"));
            let wanted = if expect.is_empty() { None } else { Some(pattern(expect)) };
            if let Some(Err(why)) = &wanted {
                return cc_protocol::build("err", &["badargs", why], &[]);
            }
            let mut bytes = vec![0u8; arguments.integer("count") as usize];
            let outcome = on_i2c(&state).and_then(|()| {
                let mut bus = test_bus(&port);
                let port = bus.port()?;
                let read = if register.is_empty() {
                    embedded_hal::i2c::I2c::read(port, address, &mut bytes)
                } else {
                    embedded_hal::i2c::I2c::write_read(port, address, &register, &mut bytes)
                };
                read.map_err(|error| format!("0x{address:02x}: {error}"))
            });
            if let Err(why) = outcome {
                return cc_protocol::build("err", &["refused", &why], &[]);
            }
            let text: String = bytes.iter().map(|byte| format!("{byte:02x}")).collect();
            match wanted {
                Some(Ok(wanted)) if !matches(&wanted, &bytes) => {
                    cc_protocol::build("err", &["mismatch", &format!("read {text}, expected {expect}")], &[])
                }
                _ => cc_protocol::build(
                    "ok",
                    &["i2c", "read"],
                    &[("address", &format!("{address:02x}")), ("bytes", &text)],
                ),
            }
        }),
    )
}

/// `i2c general-call`.
fn general_call(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "i2c general-call",
        "the general call's software reset (00 06): every part that honours it resets",
        &[],
        Box::new(move |_| {
            let outcome = on_i2c(&state).and_then(|()| {
                let mut bus = test_bus(&port);
                bus.port()?
                    .general_call_reset()
                    .map_err(|error| format!("the general call: {error}"))?;
                Ok(vec![("sent", "00 06".to_string())])
            });
            answer(&["i2c", "general-call"], outcome)
        }),
    )
}
