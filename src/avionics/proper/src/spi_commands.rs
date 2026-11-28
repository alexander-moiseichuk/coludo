//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The SPI commands (doc/specs/proper.md "Buses", P6), while the bus is `spi`: `spi speed hz= mode=`, `spi transfer
//! bytes= [expect=]` (one full-duplex frame under CS, wire 7); and the SPI half of `probe`: the id reads, the
//! checklist's wires proven or refuted, one `result;...` line.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::probe::{SpiReport, matches, pattern};
use proper_ui::sd::Card;
use proper_ui::validate::{SPI_PARTS, SPI_STEPS_HZ};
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
pub(crate) fn begin(shared: &Shared, bus: &Mutex<TestBus>) -> Result<(), String> {
    if lock(shared).menu.bus() != Bus::Spi {
        return Err("the wires are the bus's: bus spi hands them over".into());
    }
    test_bus(bus).begin();
    Ok(())
}

/// The SD card's name as validate's `part=` takes it.
const CARD: &str = "sdcard";

/// What the SPI probe found on CS wire 7: a sensor by its id read, else (every read 0x00 or 0xFF, the spec's step 3)
/// an SD card, else nothing, with why no card answered.
pub enum SpiFound {
    /// A sensor's id read (or a part of nobody's: the report says).
    Sensor(SpiReport),
    /// An SD card's init.
    Card(Card),
    /// Nothing: the id reads, and why no card answered.
    Nothing(SpiReport, String),
}

/// The SPI probe on the test bus: the id reads, then the card when they read nothing. A card that answered since the
/// part was plugged in is asked first: once initialised it stays in SPI mode until its unplug and answers the id reads
/// with its own bytes; any other part meets an SD command only after every id read was silent (an SD command is a
/// register write on a sensor).
///
/// Errors: a release since the action began, or the driver refused.
pub fn probe_found(state: &Shared, bus: &Mutex<TestBus>) -> Result<SpiFound, String> {
    let plug = lock(state).power.meter.plugged_at();
    let mut test = test_bus(bus);
    if test.card_seen(plug)
        && let Ok(card) = test.sd_identify(plug)
    {
        return Ok(SpiFound::Card(card));
    }
    let silent = |report: &SpiReport| report.answers.iter().all(|answer| matches!(answer, Some(0x00 | 0xFF)));
    let mut report = test.spi_probe()?;
    if report.part.is_none() && !silent(&report) {
        // a card left in SPI mode by an earlier init (proper restarted under it) answers one round with its own bytes,
        // the next with silence; a part of nobody's answers the same again, and still meets no SD command
        report = test.spi_probe()?;
    }
    if report.part.is_some() || !silent(&report) {
        return Ok(SpiFound::Sensor(report));
    }
    Ok(match test.sd_identify(plug) {
        Ok(card) => SpiFound::Card(card),
        Err(why) => SpiFound::Nothing(report, why),
    })
}

/// The SPI probe's finding carried into the state: the checklist proven or refuted (when it is the SPI one); the result
/// page's lines and the result lines, printed by the caller once the state is unlocked.
pub fn report(state: &mut State, found: &SpiFound) -> (Vec<String>, Vec<String>) {
    let (proofs, lines, results) = match found {
        SpiFound::Sensor(report) => (report.proofs(), report.lines(), report.result_lines()),
        SpiFound::Card(card) => (Card::proofs(), card.lines(), vec![card.result_line()]),
        SpiFound::Nothing(report, why) => {
            let mut lines = report.lines();
            lines.push("no sd card:".into());
            lines.push(why.clone());
            (report.proofs(), lines, report.result_lines())
        }
    };
    if state.menu.checklist().bus() == Bus::Spi {
        for (wire, proof) in proofs {
            match proof {
                Ok(evidence) => state.menu.checklist_mut().prove(wire, evidence),
                Err(hint) => state.menu.checklist_mut().refute(wire, hint),
            }
        }
    }
    (lines, results)
}

/// `probe` on the SPI bus: the id reads (the card when they read nothing), the checklist, the result line; the
/// console's answer.
pub fn probe(state: &Shared, port: &Mutex<TestBus>) -> String {
    let found = match begin(state, port).and_then(|()| probe_found(state, port)) {
        Ok(found) => found,
        Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
    };
    let (_, results) = report(&mut lock(state), &found);
    crate::i2c_commands::say_all(&results);
    let figures: Vec<(String, String)> = match &found {
        SpiFound::Sensor(report) => vec![("part".into(), report.part.unwrap_or("none").into())],
        SpiFound::Card(card) => vec![
            ("part".into(), CARD.into()),
            ("name".into(), card.name.clone()),
            ("bytes".into(), card.bytes.to_string()),
            ("khz".into(), card.khz.to_string()),
        ],
        SpiFound::Nothing(_, why) => vec![("part".into(), "none".into()), ("card".into(), why.clone())],
    };
    let mut pairs: Vec<(&str, &str)> = vec![("bus", "spi")];
    pairs.extend(figures.iter().map(|(key, value)| (key.as_str(), value.as_str())));
    cc_protocol::build("ok", &["probe"], &pairs)
}

/// The SPI part validate and tune run on: `part` when named, else the SPI probe's (its report carried into the state).
fn target(state: &Shared, bus: &Mutex<TestBus>, part: Option<&str>) -> Result<&'static str, String> {
    let known = || format!("no spi part with a driver here ({}, {CARD})", SPI_PARTS.join(", "));
    if let Some(name) = part {
        if name == CARD {
            return Ok(CARD);
        }
        return SPI_PARTS.iter().copied().find(|known| *known == name).ok_or_else(known);
    }
    let found = probe_found(state, bus)?;
    let (_, results) = report(&mut lock(state), &found);
    crate::i2c_commands::say_all(&results);
    match found {
        SpiFound::Card(_) => Ok(CARD),
        SpiFound::Sensor(report) => report.part.filter(|part| SPI_PARTS.contains(part)).ok_or_else(known),
        SpiFound::Nothing(..) => Err(known()),
    }
}

/// validate on the SPI part ([`target`]): one `result;validate;spi;...` line; the page's lines and the console's
/// figures.
///
/// Errors: no part to run, or the bus failed.
pub fn validate_part(
    state: &Shared,
    bus: &Mutex<TestBus>,
    part: Option<&str>,
) -> Result<crate::i2c_commands::Ran, String> {
    let name = target(state, bus, part)?;
    let validation = if name == CARD {
        proper_ui::sd::validation(&test_bus(bus).sd_check()?)
    } else {
        let supply_mv = lock(state).power.supply_mv;
        test_bus(bus).validate_spi(name, supply_mv)?
    };
    let verdict = validation.verdict.word();
    let why = if validation.reasons.is_empty() {
        validation.detail.clone()
    } else {
        validation.reasons.join(", ")
    };
    crate::console::say(&format!("result;validate;spi;{name};cs7;{verdict};{why}"));
    let figures = vec![
        (name.to_string(), verdict.to_string()),
        (format!("{name}_reads"), validation.detail),
        (format!("{name}_page"), validation.lines.join(" / ")),
    ];
    Ok((validation.lines, figures))
}

/// tune on the SPI part ([`target`]) over the steps from `low_hz` to `high_hz`: a `step;tune;spi;...` line a step,
/// one `result;tune;spi;...` line; the page's lines and the console's figures.
///
/// Errors: no part to run, no step in the range, or the bus failed.
pub fn tune_part(
    state: &Shared,
    bus: &Mutex<TestBus>,
    part: Option<&str>,
    (low_hz, high_hz): (u32, u32),
) -> Result<crate::i2c_commands::Ran, String> {
    let steps: Vec<u32> = SPI_STEPS_HZ
        .iter()
        .copied()
        .filter(|step| (low_hz..=high_hz).contains(step))
        .collect();
    if steps.is_empty() {
        return Err(format!("no spi step from {low_hz} to {high_hz} Hz"));
    }
    let name = target(state, bus, part)?;
    if name == CARD {
        return tune_card(bus, &steps);
    }
    let tuned = test_bus(bus).tune_spi(name, &steps)?;
    for step in &tuned.steps {
        let measured = step.measured_hz.map_or("?".to_string(), |hz| hz.to_string());
        crate::console::say(&format!(
            "step;tune;spi;{name};cs7;{};measured {measured};{}",
            step.clock_hz,
            step.tally.text()
        ));
    }
    let verdict = tuned.verdict.word();
    crate::console::say(&format!("result;tune;spi;{name};cs7;{verdict};{}", tuned.reason));
    let mut lines = tuned.lines;
    lines.insert(1.min(lines.len()), format!("{name} cs 7"));
    let figures = vec![
        (name.to_string(), verdict.to_string()),
        (format!("{name}_why"), tuned.reason),
    ];
    Ok((lines, figures))
}

/// The card ladder over `steps`: a `step;tune;spi;sdcard;...` line a step (its real clock, its chunks, its rates),
/// one `result;tune;spi;sdcard;...` line; the page's lines and the console's figures.
///
/// Errors: the reference could not be written, or the bus failed.
fn tune_card(bus: &Mutex<TestBus>, steps: &[u32]) -> Result<crate::i2c_commands::Ran, String> {
    let rungs = test_bus(bus).sd_ladder(steps)?;
    let kbs = |rate: Option<u32>| rate.map_or("-".to_string(), |rate| rate.to_string());
    for rung in &rungs {
        let real = rung.real_hz.map_or("?".to_string(), |hz| hz.to_string());
        crate::console::say(&format!(
            "step;tune;spi;{CARD};cs7;{};real {real};{};read {} KB/s;write {} KB/s",
            rung.clock_hz,
            rung.tally.text(),
            kbs(rung.read_kbs),
            kbs(rung.write_kbs)
        ));
    }
    let ran: Vec<proper_ui::validate::Step> = rungs
        .into_iter()
        .map(|rung| proper_ui::validate::Step {
            clock_hz: rung.clock_hz,
            tally: rung.tally,
            wedges: 0,
            measured_hz: rung.real_hz,
        })
        .collect();
    let (verdict, reason, mut lines) = proper_ui::sd::ladder_report(&ran);
    crate::console::say(&format!("result;tune;spi;{CARD};cs7;{};{reason}", verdict.word()));
    lines.insert(1.min(lines.len()), format!("{CARD} cs 7"));
    let figures = vec![
        (CARD.to_string(), verdict.word().to_string()),
        (format!("{CARD}_why"), reason),
    ];
    Ok((lines, figures))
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
