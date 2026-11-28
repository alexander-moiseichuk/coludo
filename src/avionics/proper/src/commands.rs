//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's console commands (doc/specs/proper.md "Actions", "Power"), registered with crates/gcl, each answering one
//! CC line; the display follows what they change:
//!
//! - `status`: the bus, the page, the part's current and supply, USB or the cell and its volts, the last verdict;
//! - `bus auto|i2c|spi|uart|servo|pins`: that bus's wiring checklist, fresh;
//! - `wiring [part=any]`: the checklist with its states, as JSON; `wiring confirm` stands for the push;
//! - `ui`: the screen's text, as the display draws it (each line cut to its width), as JSON; `ui press key=` stands
//!   for a turn, a push or a hold, through the menu the knob drives;
//! - `cable`: the cable's colours; `cable colour wire=<n> name=<text>` names one, kept in NVS;
//! - `power`: the part's figures; `power watch` one figures line per period; `power limit ma=` the ALERT's limit;
//!   `power zero` the INA226's offset (J1 empty); `power trim` a divider's trim from a meter (`vbus_mv=`, `cell_mv=`)
//!   or the current's from a measured load (`ohms=`), each kept in NVS.

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::input::Event;
use proper_ui::menu::{PARTS, Page};
use proper_ui::power::{PPM, RESOLVED_UA, current_trim, voltage_trim};
use proper_ui::screen::COLUMNS;
use proper_ui::settings::Item;
use proper_ui::wiring::{Bus, state_text};
use serde_json::json;

use crate::calibration;
use crate::settings::{MOST_COLOUR, Settings};
use crate::state::{Shared, State, lock};

/// How long `power zero` and `power trim ohms=` wait, so every reading they average came after the command: the
/// recent readings' span and a margin.
const SETTLE: Duration = Duration::from_millis(700);

/// The registering component.
const OWNER: &str = "proper";

/// The `bus` subcommands, in [`Bus::ALL`]'s order.
const BUS_WORDS: [&str; 6] = ["bus auto", "bus i2c", "bus spi", "bus uart", "bus servo", "bus pins"];

/// `wiring`'s parameter.
const WIRING: &[Parameter] = &[Parameter {
    name: "part",
    kind: Kind::Choice(&PARTS),
    default: Some("any"),
    about: "the part on the cable (known parts arrive with P4)",
}];

/// `cable colour`'s parameters.
const COLOUR: &[Parameter] = &[
    Parameter {
        name: "wire",
        kind: Kind::Integer { low: 1, high: 9 },
        default: None,
        about: "the J1 wire",
    },
    Parameter {
        name: "name",
        kind: Kind::Text,
        default: None,
        about: "its colour on the cable (up to 15 bytes)",
    },
];

/// `power watch`'s parameters.
const WATCH: &[Parameter] = &[
    Parameter {
        name: "period_ms",
        kind: Kind::Integer { low: 50, high: 10_000 },
        default: Some("1000"),
        about: "one figures line per period",
    },
    Parameter {
        name: "seconds",
        kind: Kind::Integer { low: 1, high: 600 },
        default: Some("10"),
        about: "for this long",
    },
];

/// `power limit`'s parameter.
const LIMIT: &[Parameter] = &[Parameter {
    name: "ma",
    kind: Kind::Integer { low: 1, high: 1000 },
    default: None,
    about: "the ALERT's limit for this bus, true mA (default 150; 1000 for a servo)",
}];

/// `power trim`'s parameters: one of the first three.
const TRIM: &[Parameter] = &[
    Parameter {
        name: "vbus_mv",
        kind: Kind::Integer { low: 0, high: 6000 },
        default: Some("0"),
        about: "a meter's reading of J1-1 (the USB 5 V)",
    },
    Parameter {
        name: "cell_mv",
        kind: Kind::Integer { low: 0, high: 4500 },
        default: Some("0"),
        about: "a meter's reading of the cell at BAT+",
    },
    Parameter {
        name: "ohms",
        kind: Kind::Text,
        default: Some(""),
        about: "a measured load's resistance, on the rail= wire (at least 2 mA through it)",
    },
    Parameter {
        name: "rail",
        kind: Kind::Choice(&["3v3", "5v"]),
        default: Some("3v3"),
        about: "the load's rail: J1-3 (3v3) or J1-1 (5v)",
    },
];

/// `settings set`'s parameters.
const SETTING: &[Parameter] = &[
    Parameter {
        name: "key",
        kind: Kind::Choice(&["zero_ua", "current_ppm", "vbus_ppm", "cell_ppm", "limit_ma"]),
        default: None,
        about: "the setting",
    },
    Parameter {
        name: "value",
        kind: Kind::Integer {
            low: -1_000_000_000,
            high: 1_000_000_000,
        },
        default: None,
        about: "its value, within its bounds (settings lists them)",
    },
];

/// A command any origin may run at any time (proper has no stages).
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

/// A page's name on the console.
fn page_name(page: Page) -> &'static str {
    match page {
        Page::Buses => "buses",
        Page::Parts => "parts",
        Page::Wiring => "wiring",
        Page::Actions => "actions",
        Page::Power => "power",
        Page::NotYet => "not-yet",
        Page::Alert => "alert",
        Page::Settings => "settings",
        Page::Result => "result",
        Page::Live => "live",
    }
}

/// A reading, or `none` when there is none.
fn figure(value: Option<i32>) -> String {
    value.map_or("none".into(), |value| value.to_string())
}

/// Registers the commands over the shared state and the settings.
pub fn register(shared: &Shared, settings: &Arc<Mutex<Settings>>) {
    let mut commands = vec![
        status(shared.clone()),
        wiring(shared.clone()),
        wiring_confirm(shared.clone()),
        ui(shared.clone()),
        ui_press(shared.clone()),
        cable(shared.clone()),
        cable_colour(shared.clone(), settings.clone()),
        power(shared.clone()),
        power_watch(shared.clone()),
        power_limit(shared.clone()),
        power_zero(shared.clone(), settings.clone()),
        power_trim(shared.clone(), settings.clone()),
        settings_list(shared.clone()),
        settings_set(shared.clone(), settings.clone()),
    ];
    for (words, bus) in BUS_WORDS.into_iter().zip(Bus::ALL) {
        debug_assert_eq!(words, format!("bus {}", bus.name()));
        commands.push(choose_bus(words, bus, shared.clone()));
    }
    gcl::register(commands);
}

/// `status`.
fn status(shared: Shared) -> Command {
    command(
        "status",
        "the bus, the page, the part's current and supply, USB or the cell, the last verdict, the uptime and the last reset",
        &[],
        Box::new(move |_| {
            let state = lock(&shared);
            let power = &state.power;
            let bus = state.menu.bus();
            cc_protocol::build(
                "ok",
                &["status"],
                &[
                    ("bus", bus.name()),
                    ("page", page_name(state.menu.page())),
                    ("part_ua", &figure(power.part_ua())),
                    ("supply_mv", &figure(power.part_mv(bus))),
                    ("power", if power.on_usb() { "usb" } else { "battery" }),
                    ("vbus_mv", &figure(power.vbus_mv())),
                    ("cell_mv", &figure(power.cell_mv())),
                    ("alerts", &power.alerts.to_string()),
                    ("verdict", "none"),
                    ("usb_rx", &crate::console::RECEIVED.load(Ordering::Relaxed).to_string()),
                    ("usb_tx", &crate::console::SENT.load(Ordering::Relaxed).to_string()),
                    ("uptime_s", &(crate::now_ms() / 1000).to_string()),
                    ("reset", crate::reset_reason()),
                ],
            )
        }),
    )
}

/// `bus <name>`.
fn choose_bus(words: &'static str, bus: Bus, shared: Shared) -> Command {
    command(
        words,
        "select what the wires are: that bus's wiring checklist, fresh (the display follows)",
        &[],
        Box::new(move |_| {
            let mut state = lock(&shared);
            state.menu.choose_bus(bus);
            state.settle_bus();
            cc_protocol::build("ok", &["bus", bus.name()], &[])
        }),
    )
}

/// `wiring [part=]`.
fn wiring(shared: Shared) -> Command {
    command(
        "wiring",
        "the wiring checklist with its states, as on the display",
        WIRING,
        Box::new(move |arguments: &Arguments| {
            let state = lock(&shared);
            let checklist = state.menu.checklist();
            let wires: Vec<_> = checklist
                .entries()
                .map(|(wire, wire_state)| {
                    json!({"wire": wire.number, "role": wire.role, "required": wire.required,
                           "colour": state.colours.get(wire.number), "state": state_text(wire, wire_state)})
                })
                .collect();
            let body = json!({"bus": checklist.bus().name(), "part": arguments.text("part"),
                              "confirmed": checklist.confirmed(), "all_proven": checklist.all_proven(),
                              "wires": wires});
            cc_protocol::build("ok", &[&body.to_string()], &[])
        }),
    )
}

/// `ui press`'s parameter.
const PRESS: &[Parameter] = &[Parameter {
    name: "key",
    kind: Kind::Choice(&["next", "previous", "select", "back"]),
    default: None,
    about: "next and previous are the knob's turns, select its push, back its hold",
}];

/// A screen line as the display draws it: cut to its width.
fn drawn(line: &str) -> String {
    line.chars().take(COLUMNS).collect()
}

/// `ui`.
fn ui(shared: Shared) -> Command {
    command(
        "ui",
        "the screen's text as the display draws it: status, title, body (and the selected line), hints",
        &[],
        Box::new(move |_| {
            let state = lock(&shared);
            let text = crate::screen_text(&state);
            let body: Vec<String> = text.body.iter().map(|line| drawn(line)).collect();
            let screen = json!({"page": page_name(state.menu.page()), "status": drawn(&text.status),
                                "title": drawn(&text.title), "body": body, "selected": text.selected,
                                "hints": drawn(text.hints)});
            cc_protocol::build("ok", &[&screen.to_string()], &[])
        }),
    )
}

/// `ui press key=`.
fn ui_press(shared: Shared) -> Command {
    command(
        "ui press",
        "a turn (next, previous), a push (select) or a hold (back), as the knob gives it to the menu",
        PRESS,
        Box::new(move |arguments: &Arguments| {
            let event = match arguments.text("key") {
                "next" => Event::Next,
                "previous" => Event::Previous,
                "select" => Event::Select,
                _ => Event::Back,
            };
            let mut state = lock(&shared);
            state.menu.handle(event);
            state.settle_bus();
            let page = page_name(state.menu.page());
            cc_protocol::build(
                "ok",
                &["ui", "press"],
                &[("key", arguments.text("key")), ("page", page)],
            )
        }),
    )
}

/// `wiring confirm`.
fn wiring_confirm(shared: Shared) -> Command {
    command(
        "wiring confirm",
        "the push: the checklist confirmed, the actions next",
        &[],
        Box::new(move |_| {
            let mut state = lock(&shared);
            if state.menu.page() != Page::Wiring {
                let why = "no checklist on the display (bus <name> opens one)";
                return cc_protocol::build("err", &["refused", why], &[]);
            }
            state.menu.confirm_wiring();
            cc_protocol::build("ok", &["wiring", "confirmed"], &[])
        }),
    )
}

/// `cable`.
fn cable(shared: Shared) -> Command {
    command(
        "cable",
        "the cable's colours, wire by wire",
        &[],
        Box::new(move |_| {
            let state = lock(&shared);
            let names: Vec<(String, String)> = (1..=9)
                .filter(|wire| !state.colours.get(*wire).is_empty())
                .map(|wire| (format!("wire{wire}"), state.colours.get(wire).to_string()))
                .collect();
            let named: Vec<(&str, &str)> = names
                .iter()
                .map(|(key, value)| (key.as_str(), value.as_str()))
                .collect();
            cc_protocol::build("ok", &["cable"], &named)
        }),
    )
}

/// `cable colour wire= name=`.
fn cable_colour(shared: Shared, settings: Arc<Mutex<Settings>>) -> Command {
    command(
        "cable colour",
        "name a J1 wire's colour on the cable, kept in NVS; the checklist shows it",
        COLOUR,
        Box::new(move |arguments: &Arguments| {
            let wire = arguments.integer("wire") as u8;
            let name = arguments.text("name");
            if name.len() > MOST_COLOUR {
                return cc_protocol::build("err", &["badargs", "name= takes up to 15 bytes"], &[]);
            }
            let saved = settings
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .set_colour(wire, name);
            if let Err(error) = saved {
                return cc_protocol::build("err", &["internal", &format!("not saved: {error}")], &[]);
            }
            lock(&shared).colours.set(wire, name);
            cc_protocol::build(
                "ok",
                &["cable", "colour"],
                &[("wire", &wire.to_string()), ("name", name)],
            )
        }),
    )
}

/// Milliamps from microamps, two decimals.
fn milliamps(microamps: i32) -> String {
    format!("{:.2}", f64::from(microamps) / 1000.0)
}

/// `power`'s figures line: the part's current, volts and power now, then its figures since the plug-in, the ALERT's
/// limit and count, and the senses.
fn figures_line(state: &State) -> String {
    let bus = state.menu.bus();
    let power = &state.power;
    let (part_ua, part_mv) = (power.part_ua(), power.part_mv(bus));
    let milliwatts = match (part_ua, part_mv) {
        (Some(microamps), Some(millivolts)) => format!("{:.1}", f64::from(microamps) * f64::from(millivolts) / 1e6),
        _ => "none".into(),
    };
    let yes = |flag: bool| if flag { "yes" } else { "no" }.to_string();
    let mut named = vec![
        ("ma", part_ua.map_or("none".into(), milliamps)),
        ("mv", figure(part_mv)),
        ("mw", milliwatts),
        (
            "resolved",
            yes(part_ua.is_some_and(|microamps| microamps >= RESOLVED_UA)),
        ),
        ("plugged", yes(power.meter.plugged())),
    ];
    if let Some(figures) = power.meter.figures() {
        named.extend([
            ("min_ma", milliamps(figures.min_ua)),
            ("avg_ma", milliamps(figures.average_ua)),
            ("max_ma", milliamps(figures.max_ua)),
            ("peak_ma", milliamps(figures.peak_ua)),
            ("mah", format!("{:.4}", figures.charge_nah as f64 / 1e6)),
            ("mj", format!("{:.1}", figures.energy_uj as f64 / 1000.0)),
            ("seconds", format!("{:.1}", figures.elapsed_ms as f64 / 1000.0)),
        ]);
    }
    named.extend([
        ("limit_ma", power.limit_ma(bus).to_string()),
        ("alerts", power.alerts.to_string()),
        ("vbus_mv", figure(power.vbus_mv())),
        ("cell_mv", figure(power.cell_mv())),
    ]);
    let pairs: Vec<(&str, &str)> = named.iter().map(|(key, value)| (*key, value.as_str())).collect();
    cc_protocol::build("ok", &["power"], &pairs)
}

/// `power`.
fn power(shared: Shared) -> Command {
    command(
        "power",
        "the part's figures: now, since its plug-in, the ALERT's limit, the senses",
        &[],
        Box::new(move |_| figures_line(&lock(&shared))),
    )
}

/// `power watch period_ms= seconds=`.
fn power_watch(shared: Shared) -> Command {
    command(
        "power watch",
        "one figures line per period, for a while; the console answers nothing else meanwhile",
        WATCH,
        Box::new(move |arguments: &Arguments| {
            let period = Duration::from_millis(arguments.integer("period_ms") as u64);
            let lines = arguments.integer("seconds") * 1000 / arguments.integer("period_ms");
            for _ in 0..lines {
                std::thread::sleep(period);
                crate::console::say(&figures_line(&lock(&shared)));
            }
            cc_protocol::build("ok", &["power", "watch"], &[("lines", &lines.to_string())])
        }),
    )
}

/// `power limit ma=`.
fn power_limit(shared: Shared) -> Command {
    command(
        "power limit",
        "the ALERT's limit for the bus chosen now (a bus change puts its own back)",
        LIMIT,
        Box::new(move |arguments: &Arguments| {
            let limit = arguments.integer("ma");
            let mut state = lock(&shared);
            state.power.limit_ma = Some(limit);
            let raw = state.power.calibration.raw_ma(limit);
            let pairs = [("ma", limit.to_string()), ("ina226_ma", raw.to_string())];
            let pairs: Vec<(&str, &str)> = pairs.iter().map(|(key, value)| (*key, value.as_str())).collect();
            cc_protocol::build("ok", &["power", "limit"], &pairs)
        }),
    )
}

/// `power zero`.
fn power_zero(shared: Shared, settings: Arc<Mutex<Settings>>) -> Command {
    command(
        "power zero",
        "with J1 empty: the INA226's own reading, kept in NVS and taken off every reading after",
        &[],
        Box::new(move |_| {
            std::thread::sleep(SETTLE);
            let mut state = lock(&shared);
            match calibration::re_zero(&mut state, &settings) {
                Ok(_) => {
                    let offset = state.power.calibration.zero_ua.to_string();
                    cc_protocol::build("ok", &["power", "zero"], &[("ua", &offset)])
                }
                Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
            }
        }),
    )
}

/// `power trim vbus_mv= | cell_mv= | ohms= [rail=]`.
fn power_trim(shared: Shared, settings: Arc<Mutex<Settings>>) -> Command {
    command(
        "power trim",
        "a divider's trim from a meter's reading (vbus_mv=, cell_mv=) or the current's from a measured load (ohms=)",
        TRIM,
        Box::new(move |arguments: &Arguments| {
            let (vbus, cell, ohms) = (
                arguments.integer("vbus_mv"),
                arguments.integer("cell_mv"),
                arguments.text("ohms"),
            );
            let given = [vbus > 0, cell > 0, !ohms.is_empty()];
            if given.iter().filter(|given| **given).count() != 1 {
                let why = "power trim takes one of vbus_mv=, cell_mv=, ohms=";
                return cc_protocol::build("err", &["badargs", why], &[]);
            }
            let trim = if vbus > 0 {
                trim_divider(&shared, "vbus_ppm", vbus as i32)
            } else if cell > 0 {
                trim_divider(&shared, "cell_ppm", cell as i32)
            } else {
                trim_current(&shared, ohms, arguments.text("rail"))
            };
            let (key, ppm) = match trim {
                Ok(trim) => trim,
                Err(why) => return cc_protocol::build("err", &["refused", &why], &[]),
            };
            let item = Item::from_key(key).unwrap_or(Item::Current);
            if let Err(why) = calibration::apply(&mut lock(&shared), &settings, item, ppm) {
                return cc_protocol::build("err", &["refused", &why], &[]);
            }
            let factor = format!("{:.4}", ppm as f64 / PPM as f64);
            cc_protocol::build(
                "ok",
                &["power", "trim"],
                &[(key, &ppm.to_string()), ("factor", &factor)],
            )
        }),
    )
}

/// A divider's trim from a meter's reading: its key and ppm.
fn trim_divider(shared: &Shared, key: &'static str, meter_mv: i32) -> Result<(&'static str, i64), String> {
    let state = lock(shared);
    let untrimmed = if key == "vbus_ppm" {
        state.power.vbus_untrimmed_mv
    } else {
        state.power.cell_untrimmed_mv
    };
    voltage_trim(meter_mv, untrimmed.unwrap_or(0)).map(|ppm| (key, ppm))
}

/// The current's trim from a measured load on `rail`: its key and ppm.
fn trim_current(shared: &Shared, ohms: &str, rail: &str) -> Result<(&'static str, i64), String> {
    let ohms: f64 = ohms
        .parse()
        .map_err(|_| format!("ohms= takes a number (357.4), not {ohms}"))?;
    std::thread::sleep(SETTLE);
    let state = lock(shared);
    let power = &state.power;
    let rail_mv = if rail == "5v" { power.vbus_mv() } else { power.supply_mv };
    let (Some(rail_mv), Some(mean)) = (rail_mv, power.recent_mean_ua()) else {
        return Err("no reading of the rail or the current yet".into());
    };
    current_trim(ohms, rail_mv, mean, power.calibration.zero_ua).map(|ppm| ("current_ppm", ppm))
}

/// `settings`.
fn settings_list(shared: Shared) -> Command {
    command(
        "settings",
        "the calibration as the settings page shows it, each with its bounds",
        &[],
        Box::new(move |_| {
            let values = calibration::values(&lock(&shared));
            let named: Vec<(String, String)> = Item::ALL
                .iter()
                .flat_map(|item| {
                    let (low, high) = item.bounds();
                    [
                        (item.key().to_string(), values.get(*item).to_string()),
                        (format!("{}_bounds", item.key()), format!("{low}..{high}")),
                    ]
                })
                .collect();
            let pairs: Vec<(&str, &str)> = named
                .iter()
                .map(|(key, value)| (key.as_str(), value.as_str()))
                .collect();
            cc_protocol::build("ok", &["settings"], &pairs)
        }),
    )
}

/// `settings set key= value=`.
fn settings_set(shared: Shared, settings: Arc<Mutex<Settings>>) -> Command {
    command(
        "settings set",
        "one setting, as the page's knob sets it: held to its bounds, kept in NVS (the limit only until the bus changes)",
        SETTING,
        Box::new(move |arguments: &Arguments| {
            let item = Item::from_key(arguments.text("key")).unwrap_or(Item::Limit);
            match calibration::apply(&mut lock(&shared), &settings, item, arguments.integer("value")) {
                Ok(kept) => cc_protocol::build(
                    "ok",
                    &["settings", "set"],
                    &[(item.key(), &arguments.integer("value").to_string()), ("kept", &kept)],
                ),
                Err(why) => cc_protocol::build("err", &["refused", &why], &[]),
            }
        }),
    )
}
