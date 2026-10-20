//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The UART commands (doc/specs/proper.md "Buses", P7), while the bus is `uart`: `uart speed baud=`, `uart send
//! bytes=|text=`, `uart listen ms=` (everything received, its NMEA and UBX frames counted); and the UART half of
//! `probe`: the rate found by listening, the polls, the checklist's wires proven, one `result;...` line.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::uart::UartReport;
use proper_ui::wiring::Bus;

use crate::state::{Shared, State, lock};
use crate::test_bus::TestBus;

/// The registering component.
const OWNER: &str = "uart";

/// `uart speed`'s parameters.
const SPEED: &[Parameter] = &[Parameter {
    name: "baud",
    kind: Kind::Integer {
        low: 1200,
        high: 921_600,
    },
    default: None,
    about: "the rate",
}];

/// `uart send`'s parameters.
const SEND: &[Parameter] = &[
    Parameter {
        name: "bytes",
        kind: Kind::Hex { most: 64 },
        default: Some(""),
        about: "the bytes in hex (b5620a040000 0e34: a u-blox MON-VER poll)",
    },
    Parameter {
        name: "text",
        kind: Kind::Text,
        default: Some(""),
        about: "an NMEA body, framed with its checksum and CR LF ($ and *hh added: PCAS06,0)",
    },
];

/// `uart listen`'s parameters.
const LISTEN: &[Parameter] = &[Parameter {
    name: "ms",
    kind: Kind::Integer { low: 10, high: 10_000 },
    default: Some("1200"),
    about: "how long",
}];

/// A UART command: open, from anywhere.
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
fn test_bus(bus: &Mutex<TestBus>) -> MutexGuard<'_, TestBus> {
    bus.lock().unwrap_or_else(PoisonError::into_inner)
}

/// A command begins on the test bus: refused unless the bus is `uart`.
pub(crate) fn begin(shared: &Shared, bus: &Mutex<TestBus>) -> Result<(), String> {
    if lock(shared).menu.bus() != Bus::Uart {
        return Err("the wires are the bus's: bus uart hands them over".into());
    }
    test_bus(bus).begin();
    Ok(())
}

/// The UART probe's finding carried into the state: the checklist proven (when it is the UART one); the result page's
/// lines and the result line, printed by the caller once the state is unlocked.
pub fn report(state: &mut State, found: &UartReport) -> (Vec<String>, String) {
    if state.menu.checklist().bus() == Bus::Uart {
        for (wire, proof) in found.proofs() {
            match proof {
                Ok(evidence) => state.menu.checklist_mut().prove(wire, evidence),
                Err(hint) => state.menu.checklist_mut().refute(wire, hint),
            }
        }
    }
    (found.lines(), found.result_line())
}

/// `probe` on the UART bus: the rate by listening, the polls, the checklist, the result line; the console's answer.
pub fn probe(state: &Shared, port: &Mutex<TestBus>) -> String {
    let found = match begin(state, port).and_then(|()| test_bus(port).uart_probe()) {
        Ok(found) => found,
        Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
    };
    let (_, result) = report(&mut lock(state), &found);
    crate::console::say(&result);
    let rate = found.rate.map_or("none".to_string(), |rate| rate.to_string());
    let module = found.module().unwrap_or_else(|| "none".into());
    let (verdict, _) = found.verdict();
    // a u-blox's MON-VER and MON-HW as read, to tell one module from another
    let version = found.polled.version.as_ref().map_or(Default::default(), |version| {
        (
            version.software.clone(),
            version.hardware.clone(),
            version.extensions.join("|"),
        )
    });
    let hardware = found.polled.hardware.map_or(String::new(), |hardware| {
        format!(
            "antenna {} power {} safe_boot {} agc {} noise {} jam {}",
            hardware.antenna_name(),
            hardware.antenna_power,
            hardware.safe_boot,
            hardware.agc_count,
            hardware.noise_per_ms,
            hardware.jam_indicator.map_or("-".to_string(), |jam| jam.to_string())
        )
    });
    cc_protocol::build(
        "ok",
        &["probe"],
        &[
            ("bus", "uart"),
            ("rate", &rate),
            ("module", &module),
            ("verdict", verdict),
            ("nmea", &found.listened.sentences.to_string()),
            ("ubx", &found.listened.frames.to_string()),
            ("texts", &found.polled.texts.join("|")),
            ("software", &version.0),
            ("hardware", &version.1),
            ("extensions", &version.2),
            ("hw", &hardware),
            ("id", found.polled.unique_id.as_deref().unwrap_or("none")),
        ],
    )
}

/// validate on the UART ([`TestBus::uart_validate`]): one `result;validate;uart;...` line; the page's lines and the
/// console's figures.
///
/// Errors: nothing to validate, or the bus failed.
pub fn validate_part(bus: &Mutex<TestBus>) -> Result<crate::i2c_commands::Ran, String> {
    let (module, validation) = test_bus(bus).uart_validate()?;
    let verdict = validation.verdict.word();
    let why = if validation.reasons.is_empty() {
        validation.detail.clone()
    } else {
        validation.reasons.join(", ")
    };
    crate::console::say(&format!("result;validate;uart;{module};;{verdict};{why}"));
    // a figure's key is one word: "u-blox m8" has a space
    let key = module.replace(' ', "_");
    let figures = vec![
        (key.clone(), verdict.to_string()),
        (format!("{key}_reads"), validation.detail),
        (format!("{key}_page"), validation.lines.join(" / ")),
    ];
    Ok((validation.lines, figures))
}

/// Registers the UART commands.
pub fn register(shared: &Shared, bus: &Arc<Mutex<TestBus>>) {
    let (state, port) = (shared.clone(), bus.clone());
    let speed = command(
        "uart speed",
        "the UART rate for the sends and listens after",
        SPEED,
        Box::new(move |arguments: &Arguments| {
            let baud = arguments.integer("baud") as u32;
            match begin(&state, &port) {
                Ok(()) => {
                    test_bus(&port).uart_speed(baud);
                    cc_protocol::build("ok", &["uart", "speed"], &[("baud", &baud.to_string())])
                }
                Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
            }
        }),
    );
    let (state, port) = (shared.clone(), bus.clone());
    let send = command(
        "uart send",
        "bytes (hex) or an NMEA body (text, framed) out on wire 4",
        SEND,
        Box::new(move |arguments: &Arguments| {
            let (bytes, text) = (arguments.hex("bytes"), arguments.text("text"));
            let frame = if text.is_empty() { bytes } else { gnss::nmea(text) };
            if frame.is_empty() {
                return cc_protocol::build("err", &["badargs", "bytes= or text= is needed"], &[]);
            }
            let sent = begin(&state, &port).and_then(|()| {
                let mut test = test_bus(&port);
                let baud = test.uart_baud();
                test.uart_send(baud, &frame)
            });
            match sent {
                Ok(()) => cc_protocol::build("ok", &["uart", "send"], &[("sent", &frame.len().to_string())]),
                Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
            }
        }),
    );
    let (state, port) = (shared.clone(), bus.clone());
    let listen = command(
        "uart listen",
        "everything received on wire 5 for ms=, its checksum-valid NMEA and UBX counted; the text as received",
        LISTEN,
        Box::new(move |arguments: &Arguments| {
            let ms = arguments.integer("ms") as u32;
            let heard = begin(&state, &port).and_then(|()| {
                let mut test = test_bus(&port);
                let baud = test.uart_baud();
                test.uart_listen(baud, ms, false).map(|heard| (baud, heard))
            });
            let (baud, (heard, bytes)) = match heard {
                Ok(heard) => heard,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            let kinds: Vec<String> = heard
                .kinds
                .iter()
                .map(|(kind, count)| format!("{kind}:{count}"))
                .collect();
            let kinds = kinds.join(" ");
            let text: String = bytes
                .iter()
                .take(600)
                .map(|byte| match byte {
                    b'\r' => String::new(),
                    b'\n' => "|".into(),
                    0x20..=0x7E => char::from(*byte).to_string(),
                    _ => format!("<{byte:02x}>"),
                })
                .collect();
            cc_protocol::build(
                "ok",
                &["uart", "listen"],
                &[
                    ("baud", &baud.to_string()),
                    ("bytes", &heard.bytes.to_string()),
                    ("nmea", &heard.sentences.to_string()),
                    ("ubx", &heard.frames.to_string()),
                    ("talkers", &heard.talkers.join(" ")),
                    ("kinds", &kinds),
                    ("text", &text),
                ],
            )
        }),
    );
    gcl::register(vec![speed, send, listen]);
}
