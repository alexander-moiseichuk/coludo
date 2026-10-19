//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The SPI commands (doc/specs/proper.md "Buses", P6), while the bus is `spi`: `spi speed hz= mode=`, `spi transfer
//! bytes= [expect=]` (one full-duplex frame under CS, wire 7); and the SPI half of `probe`: the id reads, the
//! checklist's wires proven or refuted, one `result;...` line.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::probe::{SpiReport, matches, pattern};
use proper_ui::wiring::Bus;

use crate::state::{Shared, State, lock};
use crate::test_bus::TestBus;

/// The registering component.
const OWNER: &str = "spi";

/// `spi speed`'s parameters.
const SPEED: &[Parameter] = &[
    Parameter {
        name: "hz",
        kind: Kind::Integer {
            low: 100_000,
            high: 40_000_000,
        },
        default: None,
        about: "the clock (40 MHz is the GPIO matrix's limit)",
    },
    Parameter {
        name: "mode",
        kind: Kind::Integer { low: 0, high: 3 },
        default: Some("3"),
        about: "the SPI mode: polarity the high bit, phase the low",
    },
];

/// `spi transfer`'s parameters.
const TRANSFER: &[Parameter] = &[
    Parameter {
        name: "bytes",
        kind: Kind::Hex { most: 32 },
        default: None,
        about: "the frame in hex (8f00: the LSM6DSO32's WHO_AM_I)",
    },
    Parameter {
        name: "expect",
        kind: Kind::Text,
        default: Some(""),
        about: "the bytes it must read back, hex with . for any nibble (..6c); a mismatch answers err mismatch",
    },
];

/// `spi watch`'s parameters.
const WATCH: &[Parameter] = &[
    Parameter {
        name: "line",
        kind: Kind::Choice(&["sck", "mosi", "cs"]),
        default: None,
        about: "the line recorded (12.5 ns ticks) while the frame runs",
    },
    Parameter {
        name: "bytes",
        kind: Kind::Hex { most: 32 },
        default: Some("8f00"),
        about: "the frame in hex",
    },
];

/// An SPI command: open, from anywhere.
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

/// A command begins on the test bus: refused unless the bus is `spi`.
fn begin(shared: &Shared, bus: &Mutex<TestBus>) -> Result<(), String> {
    if lock(shared).menu.bus() != Bus::Spi {
        return Err("the wires are the bus's: bus spi hands them over".into());
    }
    test_bus(bus).begin();
    Ok(())
}

/// The SPI probe's report carried into the state: the checklist proven or refuted (when it is the SPI one); the result
/// page's lines. The caller prints `report.result_lines()` once the state is unlocked.
pub fn report(state: &mut State, report: &SpiReport) -> Vec<String> {
    if state.menu.checklist().bus() == Bus::Spi {
        for (wire, proof) in report.proofs() {
            match proof {
                Ok(evidence) => state.menu.checklist_mut().prove(wire, evidence),
                Err(hint) => state.menu.checklist_mut().refute(wire, hint),
            }
        }
    }
    report.lines()
}

/// `probe` on the SPI bus: the id reads, the checklist, the result line; the console's answer.
pub fn probe(state: &Shared, port: &Mutex<TestBus>) -> String {
    let found = match begin(state, port).and_then(|()| test_bus(port).spi_probe()) {
        Ok(found) => found,
        Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
    };
    report(&mut lock(state), &found);
    crate::i2c_commands::say_all(&found.result_lines());
    let reads: Vec<String> = found
        .answers
        .iter()
        .map(|answer| answer.map_or("failed".to_string(), |byte| format!("{byte:02x}")))
        .collect();
    cc_protocol::build(
        "ok",
        &["probe"],
        &[
            ("bus", "spi"),
            ("part", found.part.unwrap_or("none")),
            ("reads", &reads.join(",")),
        ],
    )
}

/// Registers the SPI commands.
pub fn register(shared: &Shared, bus: &Arc<Mutex<TestBus>>) {
    let (state, port) = (shared.clone(), bus.clone());
    let speed = command(
        "spi speed",
        "the SPI clock and mode for the transfers after",
        SPEED,
        Box::new(move |arguments: &Arguments| {
            let (hz, mode) = (arguments.integer("hz") as u32, arguments.integer("mode") as u8);
            match begin(&state, &port) {
                Ok(()) => {
                    test_bus(&port).spi_speed(hz, mode);
                    cc_protocol::build(
                        "ok",
                        &["spi", "speed"],
                        &[("hz", &hz.to_string()), ("mode", &mode.to_string())],
                    )
                }
                Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
            }
        }),
    );
    let (state, port) = (shared.clone(), bus.clone());
    let transfer = command(
        "spi transfer",
        "one full-duplex frame under CS (wire 7): the bytes read back; expect= checks them",
        TRANSFER,
        Box::new(move |arguments: &Arguments| {
            let expect = arguments.text("expect");
            let wanted = if expect.is_empty() { None } else { Some(pattern(expect)) };
            if let Some(Err(why)) = &wanted {
                return cc_protocol::build("err", &["badargs", why], &[]);
            }
            let read = match begin(&state, &port).and_then(|()| test_bus(&port).spi_transfer(&arguments.hex("bytes"))) {
                Ok(read) => read,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            let text: String = read.iter().map(|byte| format!("{byte:02x}")).collect();
            match wanted {
                Some(Ok(wanted)) if !matches(&wanted, &read) => {
                    cc_protocol::build("err", &["mismatch", &format!("read {text}, expected {expect}")], &[])
                }
                _ => cc_protocol::build("ok", &["spi", "transfer"], &[("bytes", &text)]),
            }
        }),
    );
    let (state, port) = (shared.clone(), bus.clone());
    let watch = command(
        "spi watch",
        "one frame with an RMT receiver on sck, mosi or cs: that line's edges and levels, and the bytes read back",
        WATCH,
        Box::new(move |arguments: &Arguments| {
            let line = arguments.text("line");
            let watched = begin(&state, &port).and_then(|()| test_bus(&port).spi_watch(line, &arguments.hex("bytes")));
            let (levels, read) = match watched {
                Ok(watched) => watched,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            let text: String = read.iter().map(|byte| format!("{byte:02x}")).collect();
            let shown: Vec<String> = levels
                .iter()
                .take(24)
                .map(|(level, ticks)| format!("{}{}", if *level { "h" } else { "l" }, ticks))
                .collect();
            let hz = proper_ui::pins::clock_hz(&levels, 12.5).map_or("none".to_string(), |hz| format!("{hz:.0}"));
            cc_protocol::build(
                "ok",
                &["spi", "watch"],
                &[
                    ("line", line),
                    ("levels", &levels.len().to_string()),
                    ("clock_hz", &hz),
                    ("first", &shown.join(",")),
                    ("bytes", &text),
                ],
            )
        }),
    );
    gcl::register(vec![speed, transfer, watch]);
}
