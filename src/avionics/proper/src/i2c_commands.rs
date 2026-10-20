//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The I2C commands (doc/specs/proper.md "Actions", "Buses", P4), while the bus is `i2c`:
//!
//! - `scan`: one scan, every address that answered; `probe`: the lines, two scans and the id reads, the checklist's
//!   wires proven or refuted, one `result;...` line per address;
//! - `i2c speed hz=`, `i2c write address= bytes=`, `i2c read address= count= [bytes=] [expect=]` (`.` any nibble: a
//!   mismatch answers `err mismatch`), `i2c general-call`, `i2c strap sdo=`, `i2c straps` (the menu's straps), `i2c
//!   watch` (a register read many
//!   times: when it changed, the gaps between changes -- a part's real conversion cadence);
//! - `validate [part=] [address=]` and `tune [part=] [address=] [low=] [high=]` (P5): the parts on their flight
//!   drivers, one `result;...` line each (tune also a `step;...` line per clock step); the menu's validate and tune
//!   run the same functions ([`validate_parts`], [`tune_parts`]).

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::probe::{Report, matches, pattern, strap_report};
use proper_ui::validate::{PARTS, Part, STEPS_HZ};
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

/// `i2c watch`'s parameters.
const WATCH: &[Parameter] = &[
    ADDRESS,
    Parameter {
        name: "bytes",
        kind: Kind::Hex { most: 32 },
        default: Some(""),
        about: "written before each read (a register), none for a plain read",
    },
    Parameter {
        name: "count",
        kind: Kind::Integer { low: 1, high: 32 },
        default: Some("1"),
        about: "how many bytes each read takes",
    },
    Parameter {
        name: "reads",
        kind: Kind::Integer { low: 2, high: 5000 },
        default: Some("1000"),
        about: "how many reads",
    },
    Parameter {
        name: "period_us",
        kind: Kind::Integer { low: 0, high: 100_000 },
        default: Some("0"),
        about: "the wait after each read (0: back to back)",
    },
];

/// The gaps `i2c watch` lists one by one.
const WATCH_LISTED: usize = 16;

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
fn test_bus(bus: &Mutex<TestBus>) -> MutexGuard<'_, TestBus> {
    bus.lock().unwrap_or_else(PoisonError::into_inner)
}

/// A command begins on the test bus ([`TestBus::begin`]): refused unless the bus is `i2c`.
fn begin(shared: &Shared, bus: &Mutex<TestBus>) -> Result<(), String> {
    on_i2c(shared)?;
    test_bus(bus).begin();
    Ok(())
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

/// A probe's report carried into the state: the checklist proven or refuted (when it is the I2C one); the result
/// page's lines. The caller prints `report.result_lines()` once the state is unlocked ([`say_all`]).
pub fn report(state: &mut State, report: &Report) -> Vec<String> {
    if state.menu.checklist().bus() == Bus::I2c {
        for (wire, proof) in report.proofs() {
            match proof {
                Ok(evidence) => state.menu.checklist_mut().prove(wire, evidence),
                Err(hint) => state.menu.checklist_mut().refute(wire, hint),
            }
        }
    }
    report.lines()
}

/// Lines printed on the console: never under the state's lock (a host not reading holds each write 200 ms).
pub fn say_all(lines: &[String]) {
    for line in lines {
        crate::console::say(line);
    }
}

/// The straps' verdict carried into the state: wire 6 proven or refuted on the I2C checklist; the result page's lines
/// and the verdict (its result line: [`straps_line`], printed once the state is unlocked).
pub fn straps(state: &mut State, low: &[u8], high: &[u8]) -> (Vec<String>, Result<String, String>) {
    let (lines, verdict) = strap_report(low, high);
    if state.menu.checklist().bus() == Bus::I2c {
        match &verdict {
            Ok(evidence) => state.menu.checklist_mut().prove(6, evidence.clone()),
            Err(hint) => state.menu.checklist_mut().refute(6, hint.clone()),
        }
    }
    (lines, verdict)
}

/// The straps' result line.
pub fn straps_line(verdict: &Result<String, String>) -> String {
    match verdict {
        Ok(evidence) => format!("result;straps;i2c;;;pass;{evidence}"),
        Err(hint) => format!("result;straps;i2c;;;reject;{hint}"),
    }
}

/// The parts validate and tune run on: `part` (at `address`, or its driver's default) when named, else every part the
/// probe identifies that has a flight driver here (the probe's report carried into the state, as `probe`'s).
pub fn targets(
    shared: &Shared,
    bus: &Mutex<TestBus>,
    part: Option<&str>,
    address: Option<u8>,
) -> Result<Vec<(&'static str, u8)>, String> {
    if let Some(name) = part {
        let name = PARTS
            .iter()
            .copied()
            .find(|known| *known == name)
            .ok_or(format!("no driver for {name} here"))?;
        let address = address
            .or(Part::default_address(name))
            .ok_or(format!("no address for {name}"))?;
        return Ok(vec![(name, address)]);
    }
    let found = test_bus(bus).probe()?;
    report(&mut lock(shared), &found);
    say_all(&found.result_lines());
    let targets: Vec<(&'static str, u8)> = found
        .identities
        .iter()
        .filter_map(|identity| {
            identity
                .part
                .filter(|part| PARTS.contains(part))
                .map(|part| (part, identity.address))
        })
        .collect();
    if targets.is_empty() {
        Err(format!("no part with a driver here ({})", PARTS.join(", ")))
    } else {
        Ok(targets)
    }
}

/// What validate or tune ran: the result page's lines and the console's figures.
pub type Ran = (Vec<String>, Vec<(String, String)>);

/// The result pages of several parts, one after the other, a blank line between.
fn append(page: &mut Vec<String>, lines: Vec<String>) {
    if !page.is_empty() {
        page.push(String::new());
    }
    page.extend(lines);
}

/// validate on the parts ([`targets`]): one `result;validate;...` line each; the page's lines and the console's
/// figures (each part's verdict and its reads).
///
/// Errors: no part to run, or the port failed.
pub fn validate_parts(
    shared: &Shared,
    bus: &Mutex<TestBus>,
    part: Option<&str>,
    address: Option<u8>,
) -> Result<Ran, String> {
    let (mut page, mut figures) = (Vec::new(), Vec::new());
    for (name, address) in targets(shared, bus, part, address)? {
        let supply_mv = lock(shared).power.supply_mv;
        let validation = test_bus(bus).validate(name, address, supply_mv)?;
        let verdict = validation.verdict.word();
        let why = if validation.reasons.is_empty() {
            validation.detail.clone()
        } else {
            validation.reasons.join(", ")
        };
        crate::console::say(&format!("result;validate;i2c;{name};0x{address:02x};{verdict};{why}"));
        figures.push((name.to_string(), verdict.to_string()));
        figures.push((format!("{name}_reads"), validation.detail));
        figures.push((format!("{name}_page"), validation.lines.join(" / ")));
        append(&mut page, validation.lines);
    }
    Ok((page, figures))
}

/// tune on the parts ([`targets`]) over the steps from `low_hz` to `high_hz`: a `step;tune;...` line per step and one
/// `result;tune;...` line each; the page's lines and the console's figures.
///
/// Errors: no part to run, no step in the range, or the port failed.
pub fn tune_parts(
    shared: &Shared,
    bus: &Mutex<TestBus>,
    part: Option<&str>,
    address: Option<u8>,
    (low_hz, high_hz): (u32, u32),
) -> Result<Ran, String> {
    let steps: Vec<u32> = STEPS_HZ
        .iter()
        .copied()
        .filter(|step| (low_hz..=high_hz).contains(step))
        .collect();
    if steps.is_empty() {
        return Err(format!("no step from {low_hz} to {high_hz} Hz"));
    }
    let (mut page, mut figures) = (Vec::new(), Vec::new());
    for (name, address) in targets(shared, bus, part, address)? {
        let tuned = test_bus(bus).tune(name, address, &steps)?;
        for step in &tuned.steps {
            let measured = step.measured_hz.map_or("?".to_string(), |hz| hz.to_string());
            crate::console::say(&format!(
                "step;tune;i2c;{name};0x{address:02x};{};measured {measured};{};wedges {}",
                step.clock_hz,
                step.tally.text(),
                step.wedges
            ));
        }
        let verdict = tuned.verdict.word();
        crate::console::say(&format!(
            "result;tune;i2c;{name};0x{address:02x};{verdict};{}",
            tuned.reason
        ));
        figures.push((name.to_string(), verdict.to_string()));
        figures.push((format!("{name}_why"), tuned.reason));
        let mut lines = tuned.lines;
        lines.insert(1.min(lines.len()), format!("{name} 0x{address:02x}"));
        append(&mut page, lines);
    }
    Ok((page, figures))
}

/// The part `validate` and `tune` run on (`any`: the probe's).
const PART: Parameter = Parameter {
    name: "part",
    // proper_ui::validate::PARTS, and `any`
    kind: Kind::Choice(&[
        "any",
        "bmi323",
        "bmm350",
        "bmp280",
        "bmp581",
        "bno055",
        "icp10111",
        "lsm6dso32",
        "sdcard",
    ]),
    default: Some("any"),
    about: "the part: any runs every part the probe identifies; a name skips the identification",
};

/// The address of the part `validate` and `tune` run on.
const PART_ADDRESS: Parameter = Parameter {
    name: "address",
    kind: Kind::Hex { most: 1 },
    default: Some(""),
    about: "the part's 7-bit address in hex (its driver's default when none)",
};

/// `validate`'s parameters: the target.
const TARGET: &[Parameter] = &[PART, PART_ADDRESS];

/// `tune`'s parameters: the target, then the ladder's range.
const TUNE: &[Parameter] = &[
    PART,
    PART_ADDRESS,
    Parameter {
        name: "low",
        kind: Kind::Integer {
            low: 100_000,
            high: 40_000_000,
        },
        default: Some("100000"),
        about: "the lowest clock step, Hz",
    },
    Parameter {
        name: "high",
        kind: Kind::Integer {
            low: 100_000,
            high: 40_000_000,
        },
        default: Some("40000000"),
        about: "the highest clock step, Hz (i2c's ladder ends at 1 MHz, spi's at 40)",
    },
];

/// The target the arguments name: the part (None for `any`) and the address (None for its driver's).
fn target(arguments: &Arguments) -> (Option<String>, Option<u8>) {
    let part = Some(arguments.text("part").to_string()).filter(|part| part != "any");
    (part, arguments.hex("address").first().copied())
}

/// An `ok` line from owned figures, or `err refused <why>`.
fn answer_owned(words: &[&str], outcome: Result<Vec<(String, String)>, String>) -> String {
    match outcome {
        Ok(figures) => {
            let pairs: Vec<(&str, &str)> = figures
                .iter()
                .map(|(key, value)| (key.as_str(), value.as_str()))
                .collect();
            cc_protocol::build("ok", words, &pairs)
        }
        Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
    }
}

/// `i2c strap`'s parameter.
const STRAP: &[Parameter] = &[Parameter {
    name: "sdo",
    kind: Kind::Choice(&["low", "high", "float"]),
    default: None,
    about: "wire 6: the dual-mode parts' address strap (read at every transaction)",
}];

/// Registers the I2C commands.
pub fn register(shared: &Shared, bus: &Arc<Mutex<TestBus>>) {
    let (state, port) = (shared.clone(), bus.clone());
    let mut commands = vec![command(
        "scan",
        "one scan of the test bus: every address that answered",
        &[],
        Box::new(move |_| {
            let outcome = begin(&state, &port)
                .and_then(|()| test_bus(&port).scan())
                .map(|found| vec![("found", hex_list(&found))]);
            answer(&["scan"], outcome)
        }),
    )];
    let (state, port) = (shared.clone(), bus.clone());
    commands.push(command(
        "probe",
        "i2c: the lines, two scans and each address identified; spi: the id reads on cs 7; uart: the rate by \
         listening, then the polls; the checklist proven",
        &[],
        Box::new(move |_| {
            // the bus read and the lock let go before the probe: a match on the guard would hold it throughout
            let bus = lock(&state).menu.bus();
            match bus {
                Bus::Spi => return crate::spi_commands::probe(&state, &port),
                Bus::Uart => return crate::uart_commands::probe(&state, &port),
                _ => {}
            }
            let found = match begin(&state, &port).and_then(|()| test_bus(&port).probe()) {
                Ok(found) => found,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            report(&mut lock(&state), &found);
            say_all(&found.result_lines());
            let mut figures: Vec<(String, String)> = vec![
                ("sda".into(), if found.sda_high { "high" } else { "low" }.into()),
                ("scl".into(), if found.scl_high { "high" } else { "low" }.into()),
                ("found".into(), hex_list(&found.found)),
                ("once_only".into(), hex_list(&found.ghosts)),
            ];
            if !found.crossed.is_empty() {
                figures.push(("crossed".into(), hex_list(&found.crossed)));
            }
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
        strap(shared.clone(), bus.clone()),
        strap_test(shared.clone(), bus.clone()),
        watch(shared.clone(), bus.clone()),
        validate(shared.clone(), bus.clone()),
        tune(shared.clone(), bus.clone()),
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
            let outcome = begin(&state, &port)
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
            let outcome = begin(&state, &port).and_then(|()| {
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
            let outcome = begin(&state, &port).and_then(|()| {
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
            let outcome = begin(&state, &port).and_then(|()| {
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

/// `i2c strap sdo=`.
fn strap(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "i2c strap",
        "drive wire 6 (SDO) low or high, or let it float; then scan or probe",
        STRAP,
        Box::new(move |arguments: &Arguments| {
            let level = match arguments.text("sdo") {
                "low" => Some(false),
                "high" => Some(true),
                _ => None,
            };
            let outcome = begin(&state, &port)
                .and_then(|()| test_bus(&port).strap(level))
                .map(|()| vec![("sdo", arguments.text("sdo").to_string())]);
            answer(&["i2c", "strap"], outcome)
        }),
    )
}

/// `validate [part=] [address=]`.
fn validate(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "validate",
        "the part on its flight driver: setup, self-test, 200 reads at the fleet's clock; a result line each",
        TARGET,
        Box::new(move |arguments: &Arguments| {
            let (part, address) = target(arguments);
            let bus = lock(&state).menu.bus();
            let outcome = if bus == Bus::Spi {
                crate::spi_commands::begin(&state, &port)
                    .and_then(|()| crate::spi_commands::validate_part(&state, &port, part.as_deref()))
            } else if bus == Bus::Uart {
                crate::uart_commands::begin(&state, &port).and_then(|()| crate::uart_commands::validate_part(&port))
            } else if bus == Bus::Servo {
                crate::servo_commands::validate_part(&state, part.as_deref())
            } else {
                begin(&state, &port).and_then(|()| validate_parts(&state, &port, part.as_deref(), address))
            };
            answer_owned(&["validate"], outcome.map(|(_, figures)| figures))
        }),
    )
}

/// `tune [part=] [address=] [low=] [high=]`.
fn tune(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "tune",
        "the part's driver reads up the clock ladder: faults per step, the highest clean step and the advice",
        TUNE,
        Box::new(move |arguments: &Arguments| {
            let (part, address) = target(arguments);
            let range = (arguments.integer("low") as u32, arguments.integer("high") as u32);
            let outcome = if lock(&state).menu.bus() == Bus::Spi {
                crate::spi_commands::begin(&state, &port)
                    .and_then(|()| crate::spi_commands::tune_part(&state, &port, part.as_deref(), range))
            } else {
                begin(&state, &port).and_then(|()| tune_parts(&state, &port, part.as_deref(), address, range))
            };
            answer_owned(&["tune"], outcome.map(|(_, figures)| figures))
        }),
    )
}

/// The microsecond clock.
fn now_us() -> i64 {
    // SAFETY: a plain read of IDF's microsecond timer.
    unsafe { esp_idf_svc::sys::esp_timer_get_time() }
}

/// `i2c watch address= [bytes=] [count=] [reads=] [period_us=]`.
fn watch(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "i2c watch",
        "a register read many times: how often it changed and the gaps between changes (a conversion's cadence)",
        WATCH,
        Box::new(move |arguments: &Arguments| {
            let address = arguments.hex("address")[0];
            let register = arguments.hex("bytes");
            let (count, reads) = (arguments.integer("count") as usize, arguments.integer("reads"));
            let period_us = arguments.integer("period_us") as u32;
            let watched = begin(&state, &port).and_then(|()| {
                let mut bus = test_bus(&port);
                let port = bus.port()?;
                let (mut last, mut changes, mut errors) = (None::<Vec<u8>>, Vec::new(), 0u32);
                let started = now_us();
                for _ in 0..reads {
                    let mut bytes = vec![0u8; count];
                    let read = if register.is_empty() {
                        embedded_hal::i2c::I2c::read(port, address, &mut bytes)
                    } else {
                        embedded_hal::i2c::I2c::write_read(port, address, &register, &mut bytes)
                    };
                    match read {
                        Ok(()) if last.as_ref() != Some(&bytes) => {
                            changes.push(now_us());
                            last = Some(bytes);
                        }
                        Ok(()) => {}
                        Err(_) => errors += 1,
                    }
                    if period_us >= 1000 {
                        std::thread::sleep(std::time::Duration::from_micros(u64::from(period_us)));
                    } else if period_us > 0 {
                        // SAFETY: a ROM busy-wait.
                        unsafe { esp_idf_svc::sys::esp_rom_delay_us(period_us) };
                    }
                }
                Ok((changes, errors, now_us() - started))
            });
            let (changes, errors, span_us) = match watched {
                Ok(watched) => watched,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            // the first change is the first read: the gaps start after it
            let gaps: Vec<i64> = changes.windows(2).map(|pair| pair[1] - pair[0]).collect();
            let mut sorted = gaps.clone();
            sorted.sort_unstable();
            let at = |share: usize| sorted.get((sorted.len() * share / 100).min(sorted.len().saturating_sub(1)));
            let text = |gap: Option<&i64>| gap.map_or("none".to_string(), i64::to_string);
            let listed: Vec<String> = gaps.iter().take(WATCH_LISTED).map(i64::to_string).collect();
            cc_protocol::build(
                "ok",
                &["i2c", "watch"],
                &[
                    ("reads", &reads.to_string()),
                    ("span_ms", &(span_us / 1000).to_string()),
                    ("changes", &gaps.len().to_string()),
                    ("errors", &errors.to_string()),
                    ("gap_min_us", &text(sorted.first())),
                    ("gap_p50_us", &text(at(50))),
                    ("gap_p90_us", &text(at(90))),
                    ("gap_max_us", &text(sorted.last())),
                    ("gaps_us", &listed.join(",")),
                ],
            )
        }),
    )
}

/// `i2c straps`: the menu's straps.
fn strap_test(state: Shared, port: Arc<Mutex<TestBus>>) -> Command {
    command(
        "i2c straps",
        "wire 6 (SDO) driven low then high, two scans at each, then floating; wire 6 proven by a pair's two addresses",
        &[],
        Box::new(move |_| {
            let scanned = match begin(&state, &port).and_then(|()| test_bus(&port).straps()) {
                Ok(scanned) => scanned,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            let (low, high) = scanned;
            let (_, verdict) = straps(&mut lock(&state), &low, &high);
            crate::console::say(&straps_line(&verdict));
            let (outcome, reason) = match verdict {
                Ok(evidence) => ("pass", evidence),
                Err(hint) => ("reject", hint),
            };
            cc_protocol::build(
                "ok",
                &["i2c", "straps"],
                &[
                    ("low", &hex_list(&low)),
                    ("high", &hex_list(&high)),
                    ("verdict", outcome),
                    ("why", &reason),
                ],
            )
        }),
    )
}
