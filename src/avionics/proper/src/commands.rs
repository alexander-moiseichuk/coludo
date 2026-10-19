//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's console commands at P1 (doc/specs/proper.md "Actions"), registered with crates/gcl, each answering one CC
//! line; the display follows what they change:
//!
//! - `status`: the bus, the page, the part's current and supply, USB or the cell and its volts, the last verdict;
//! - `bus auto|i2c|spi|uart|servo|pins`: that bus's wiring checklist, fresh;
//! - `wiring [part=any]`: the checklist with its states, as JSON; `wiring confirm` stands for the push;
//! - `cable`: the cable's colours; `cable colour wire=<n> name=<text>` names one, kept in NVS.

use std::sync::{Arc, Mutex, PoisonError};

use gcl::{Arguments, Command, Gate, Kind, Parameter, Reach};
use proper_ui::menu::{PARTS, Page};
use proper_ui::wiring::{Bus, state_text};
use serde_json::json;

use crate::settings::{MOST_COLOUR, Settings};
use crate::state::{Shared, lock};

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
        Page::NotYet => "not-yet",
    }
}

/// A reading, or `none` when there is none.
fn figure(value: Option<i32>) -> String {
    value.map_or("none".into(), |value| value.to_string())
}

/// Registers P1's commands over the shared state and the settings.
pub fn register(shared: &Shared, settings: &Arc<Mutex<Settings>>) {
    let mut commands = vec![
        status(shared.clone()),
        wiring(shared.clone()),
        wiring_confirm(shared.clone()),
        cable(shared.clone()),
        cable_colour(shared.clone(), settings.clone()),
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
        "the bus, the page, the part's current and supply, USB or the cell, the last verdict",
        &[],
        Box::new(move |_| {
            let state = lock(&shared);
            let readings = state.readings;
            let bus = state.menu.bus();
            cc_protocol::build(
                "ok",
                &["status"],
                &[
                    ("bus", bus.name()),
                    ("page", page_name(state.menu.page())),
                    ("part_ua", &figure(readings.part_ua)),
                    ("supply_mv", &figure(readings.supply_for(bus))),
                    ("power", if readings.on_usb() { "usb" } else { "battery" }),
                    ("vbus_mv", &figure(readings.vbus_mv)),
                    ("cell_mv", &figure(readings.cell_mv)),
                    ("verdict", "none"),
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
            lock(&shared).menu.choose_bus(bus);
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
