//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's menu (doc/specs/proper.md "User interface"): Bus -> Part -> the wiring checklist -> Action. A turn picks
//! the next or the previous item, a push selects, a hold goes back. The console's `bus` jumps straight to a bus's
//! checklist (the display follows the console).
//!
//! The screen is 16 lines: the top one is the status (the bus, the part's current and supply, the cell when there is
//! no USB), then the page's title, its body, and at the bottom what a turn, a push and a hold do. The power action
//! (P2) has its page, the trace over [`TRACE_LINES`] lines and the figures under it; the other actions and the known
//! parts arrive with their milestones (P4..P10), and until then an action says which milestone brings it.
//!
//! **An ALERT** (the part past its current limit) takes the screen from any page: proper has let every wire float,
//! and the page says to unplug the part. A push or a hold then opens the bus's checklist afresh, the supply wires
//! first (doc/specs/proper.md "The wiring checklist").
//!
//! **The settings page** is the bus list's last entry: the calibration, edited by the knob (crate::settings). What a
//! push there asks for (a zero, a value kept) waits in [`Menu::take_request`] for the firmware, which answers with
//! [`Menu::notice`].

use crate::input::Event;
use crate::power::current_text;
use crate::screen::LINES;
use crate::settings::{Editor, Request, Values};
use crate::wiring::{Bus, Checklist, Colours, volts};

/// The actions, in the menu's order, with the milestone that brings each.
pub const ACTIONS: [(&str, &str); 6] = [
    ("probe", "p4..p8"),
    ("straps", "i2c only"),
    ("validate", "p5..p8"),
    ("tune", "p9"),
    ("power", "p2"),
    ("scripts", "p10"),
];

/// The parts a bus offers: `any` until the part tables arrive (P4).
pub const PARTS: [&str; 1] = ["any"];

/// Where the menu is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Page {
    /// The bus list.
    Buses,
    /// The part list of the chosen bus.
    Parts,
    /// The wiring checklist.
    Wiring,
    /// The action list.
    Actions,
    /// The power page: the part's current over time and its figures.
    Power,
    /// An action this firmware does not have yet.
    NotYet,
    /// The part went past its current limit.
    Alert,
    /// The calibration.
    Settings,
    /// An action's result (the probe's).
    Result,
    /// The live view after a validate: the parts read again and again.
    Live,
}

/// An action the firmware runs when the menu asks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// The bus's probe.
    Probe,
    /// The straps: SDO (wire 6) driven low then high, two scans at each, SDO floating after.
    Straps,
    /// The probe, then validate on every part it identified that has a flight driver here.
    Validate,
    /// The probe, then tune on every part it identified that has a flight driver here.
    Tune,
    /// The live view: the parts set up and read every refresh while the live page is shown.
    Live,
}

/// The probe's index in [`ACTIONS`].
const PROBE_ACTION: usize = 0;

/// The bus list's entries: the buses, then the settings.
const TOP_ENTRIES: usize = Bus::ALL.len() + 1;

/// The settings' entry on the bus list.
const SETTINGS_ENTRY: usize = Bus::ALL.len();

/// The body lines the power page leaves blank at its top for the trace.
pub const TRACE_LINES: usize = 6;

/// The body lines the live page leaves blank at its top for a barometer's pressure trace.
pub const LIVE_TRACE_LINES: usize = 4;

/// The power action's index in [`ACTIONS`].
const POWER_ACTION: usize = 4;

/// The straps action's index in [`ACTIONS`].
const STRAPS_ACTION: usize = 1;

/// The validate action's index in [`ACTIONS`].
const VALIDATE_ACTION: usize = 2;

/// The tune action's index in [`ACTIONS`].
const TUNE_ACTION: usize = 3;

/// The body lines a page has under its title: the screen less the status, title and hint lines.
const BODY: usize = LINES - 3;

/// The menu's state.
pub struct Menu {
    /// The page shown.
    page: Page,
    /// The chosen bus, an index into [`Bus::ALL`].
    bus: usize,
    /// The bus list's cursor: a bus, or [`SETTINGS_ENTRY`].
    top: usize,
    /// The settings page's cursor and edit.
    editor: Editor,
    /// The settings shown, as the firmware last handed them ([`Menu::update`]).
    values: Values,
    /// What the settings page asks of the firmware.
    request: Option<Request>,
    /// The firmware's answer to it, shown on the page.
    notice: String,
    /// The action the menu asks the firmware to run.
    action_request: Option<Action>,
    /// The result page's title and lines.
    result: (String, Vec<String>),
    /// The result's screenful shown (a turn moves it).
    result_page: usize,
    /// The result offers the live view (a push opens it).
    live_offer: bool,
    /// The live view's pressure trace's bars, when a barometer is among its parts.
    live_trace: Option<Vec<i32>>,
    /// The chosen part, an index into [`PARTS`].
    part: usize,
    /// The chosen action, an index into [`ACTIONS`].
    action: usize,
    /// The current limit an ALERT reported, mA.
    alert_ma: i64,
    /// The chosen bus's checklist.
    checklist: Checklist,
}

impl Default for Menu {
    fn default() -> Menu {
        Menu::new()
    }
}

impl Menu {
    /// The bus list, AUTO first.
    pub fn new() -> Menu {
        Menu {
            page: Page::Buses,
            bus: 0,
            top: 0,
            editor: Editor::default(),
            values: Values::default(),
            request: None,
            notice: String::new(),
            action_request: None,
            result: (String::new(), Vec::new()),
            result_page: 0,
            live_offer: false,
            live_trace: None,
            part: 0,
            action: 0,
            alert_ma: 0,
            checklist: Checklist::new(Bus::ALL[0]),
        }
    }

    /// The page shown.
    pub fn page(&self) -> Page {
        self.page
    }

    /// The chosen bus.
    pub fn bus(&self) -> Bus {
        Bus::ALL[self.bus]
    }

    /// The chosen bus's checklist.
    pub fn checklist(&self) -> &Checklist {
        &self.checklist
    }

    /// The checklist, to hand it readings or the console's confirm.
    pub fn checklist_mut(&mut self) -> &mut Checklist {
        &mut self.checklist
    }

    /// The settings as they are now: the page shows them, and an edit starts from them.
    pub fn update(&mut self, values: Values) {
        self.values = values;
    }

    /// What the settings page asks for, once.
    pub fn take_request(&mut self) -> Option<Request> {
        self.request.take()
    }

    /// The firmware's answer to a request, shown on the settings page.
    pub fn notice(&mut self, text: String) {
        self.notice = text;
    }

    /// The action the menu asks for, once.
    pub fn take_action(&mut self) -> Option<Action> {
        self.action_request.take()
    }

    /// An action's result: its page, when the menu is where the action left it (its result page, or the actions after a
    /// hold); a late result never covers an ALERT or a checklist put up meanwhile (the text is kept, unshown).
    pub fn result(&mut self, title: String, lines: Vec<String>) {
        self.result = (title, lines);
        self.result_page = 0;
        self.live_offer = false;
        if matches!(self.page, Page::Result | Page::Actions) {
            self.page = Page::Result;
        }
    }

    /// The result just shown offers the live view: a push opens it.
    pub fn offer_live(&mut self) {
        self.live_offer = true;
    }

    /// The live view's lines and a barometer's pressure trace, when the live page is still shown (a late refresh never
    /// takes the page back).
    pub fn live(&mut self, lines: Vec<String>, trace: Option<Vec<i32>>) {
        if self.page == Page::Live {
            self.result.1 = lines;
            self.live_trace = trace;
        }
    }

    /// The live page's pressure trace, for the screen to draw over its first [`LIVE_TRACE_LINES`] lines.
    pub fn live_trace(&self) -> Option<&[i32]> {
        (self.page == Page::Live)
            .then_some(self.live_trace.as_deref())
            .flatten()
    }

    /// The result's screenfuls.
    fn result_pages(&self) -> usize {
        self.result.1.len().div_ceil(BODY).max(1)
    }

    /// An action asked of the firmware, its result page saying it runs.
    fn run(&mut self, action: Action, title: &str, running: &str) {
        self.action_request = Some(action);
        self.result(title.into(), vec![running.into()]);
    }

    /// The console's `bus`: that bus's checklist, fresh.
    pub fn choose_bus(&mut self, bus: Bus) {
        self.bus = Bus::ALL.iter().position(|known| *known == bus).unwrap_or(0);
        self.top = self.bus;
        self.part = 0;
        self.open_checklist();
    }

    /// The wiring checklist's push (the console's `wiring confirm` too): the list confirmed, the actions next -- unless
    /// a wire is shown wrong, when the list stays (the action waits for the wire).
    pub fn confirm_wiring(&mut self) {
        self.checklist.confirm();
        if self.checklist.refuted() {
            return;
        }
        self.page = Page::Actions;
        self.action = 0;
    }

    /// The INA226's ALERT: the part went past `limit_ma`; the alert page from whatever page was shown.
    pub fn alert(&mut self, limit_ma: i64) {
        self.alert_ma = limit_ma;
        self.page = Page::Alert;
    }

    /// One event from the controls.
    pub fn handle(&mut self, event: Event) {
        match (self.page, event) {
            (Page::Buses, Event::Next | Event::Previous) => {
                self.top = step(self.top, TOP_ENTRIES, event);
                if self.top < Bus::ALL.len() {
                    self.bus = self.top;
                }
            }
            (Page::Buses, Event::Select) if self.top == SETTINGS_ENTRY => {
                self.editor = Editor::default();
                self.notice.clear();
                self.page = Page::Settings;
            }
            (Page::Buses, Event::Select) => {
                self.part = 0;
                self.page = Page::Parts;
            }
            (Page::Buses, Event::Back) => {}
            (Page::Parts, Event::Next | Event::Previous) => self.part = step(self.part, PARTS.len(), event),
            (Page::Parts, Event::Select) => self.open_checklist(),
            (Page::Parts, Event::Back) => self.page = Page::Buses,
            (Page::Wiring, Event::Select) => self.confirm_wiring(),
            (Page::Wiring, Event::Back) => self.page = Page::Parts,
            (Page::Wiring, Event::Next | Event::Previous) => {}
            (Page::Actions, Event::Next | Event::Previous) => self.action = step(self.action, ACTIONS.len(), event),
            (Page::Actions, Event::Select) if self.action == POWER_ACTION => self.page = Page::Power,
            (Page::Actions, Event::Select)
                if self.action == PROBE_ACTION && matches!(self.bus(), Bus::I2c | Bus::Spi | Bus::Uart) =>
            {
                let title = format!("{} probe", self.bus().name());
                self.run(Action::Probe, &title, "probing...");
            }
            (Page::Actions, Event::Select) if self.action == STRAPS_ACTION && self.bus() == Bus::I2c => {
                self.run(Action::Straps, "i2c straps", "driving sdo...");
            }
            (Page::Actions, Event::Select)
                if self.action == VALIDATE_ACTION
                    && matches!(self.bus(), Bus::I2c | Bus::Spi | Bus::Uart | Bus::Servo) =>
            {
                let title = format!("{} validate", self.bus().name());
                self.run(Action::Validate, &title, "validating...");
            }
            (Page::Actions, Event::Select)
                if self.action == TUNE_ACTION && matches!(self.bus(), Bus::I2c | Bus::Spi) =>
            {
                let title = format!("{} tune", self.bus().name());
                self.run(Action::Tune, &title, "tuning...");
            }
            (Page::Result, Event::Select) if self.live_offer => {
                self.live_trace = None;
                self.action_request = Some(Action::Live);
                self.result = (format!("{} live", self.bus().name()), vec!["reading...".into()]);
                self.result_page = 0;
                self.page = Page::Live;
            }
            (Page::Live, Event::Select | Event::Back) => self.page = Page::Actions,
            (Page::Live, Event::Next | Event::Previous) => {}
            (Page::Result, Event::Next) => self.result_page = (self.result_page + 1).min(self.result_pages() - 1),
            (Page::Result, Event::Previous) => self.result_page = self.result_page.saturating_sub(1),
            (Page::Actions, Event::Select) => self.page = Page::NotYet,
            // back to a fresh list: the part may have been replugged meanwhile
            (Page::Actions, Event::Back) => self.open_checklist(),
            (Page::NotYet | Page::Power | Page::Result, Event::Select | Event::Back) => self.page = Page::Actions,
            (Page::NotYet | Page::Power, Event::Next | Event::Previous) => {}
            (Page::Alert, Event::Select | Event::Back) => self.open_checklist(),
            (Page::Alert, Event::Next | Event::Previous) => {}
            (Page::Settings, Event::Next) => self.editor.turn(1),
            (Page::Settings, Event::Previous) => self.editor.turn(-1),
            (Page::Settings, Event::Select) => {
                self.notice.clear();
                self.request = self.editor.push(&self.values);
            }
            (Page::Settings, Event::Back) => {
                if !self.editor.cancel() {
                    self.page = Page::Buses;
                }
            }
        }
    }

    /// The chosen bus's checklist, fresh.
    fn open_checklist(&mut self) {
        self.checklist = Checklist::new(self.bus());
        self.page = Page::Wiring;
    }

    /// The page's title, body lines (at most [`LINES`] - 3) and the body line shown selected, if any. `power` is the
    /// power page's figure lines (crate::power::page_lines), shown under the trace's blank lines.
    pub fn body(&self, colours: &Colours, power: &[String]) -> (String, Vec<String>, Option<usize>) {
        let bus = self.bus().name();
        match self.page {
            Page::Buses => (
                "bus".into(),
                Bus::ALL
                    .iter()
                    .map(|bus| bus.name().to_string())
                    .chain(["settings".to_string()])
                    .collect(),
                Some(self.top),
            ),
            Page::Live if self.live_trace.is_some() => {
                let mut lines = vec![String::new(); LIVE_TRACE_LINES];
                lines.extend(self.result.1.iter().cloned());
                lines.truncate(BODY);
                (self.result.0.clone(), lines, None)
            }
            Page::Result | Page::Live => {
                let lines = self
                    .result
                    .1
                    .iter()
                    .skip(self.result_page * BODY)
                    .take(BODY)
                    .cloned()
                    .collect();
                let pages = self.result_pages();
                let title = if pages > 1 {
                    format!("{} {}/{pages}", self.result.0, self.result_page + 1)
                } else {
                    self.result.0.clone()
                };
                (title, lines, None)
            }
            Page::Settings => {
                let (mut lines, cursor) = self.editor.lines(&self.values);
                lines.push(String::new());
                lines.push(self.notice.clone());
                ("settings".into(), lines, Some(cursor))
            }
            Page::Parts => (
                format!("{bus} part"),
                PARTS.iter().map(|part| part.to_string()).collect(),
                Some(self.part),
            ),
            Page::Wiring => {
                let mut lines = self.checklist.rows(colours);
                lines.push(String::new());
                lines.push(if self.checklist.refuted() {
                    "fix the wire shown no".into()
                } else if self.checklist.all_proven() {
                    "all proven: push=run".into()
                } else {
                    "push: confirm all".into()
                });
                lines.truncate(BODY);
                (format!("{bus} wiring"), lines, None)
            }
            Page::Actions => (
                format!("{bus} action"),
                ACTIONS.iter().map(|(action, _)| action.to_string()).collect(),
                Some(self.action),
            ),
            Page::Power => {
                let mut lines = vec![String::new(); TRACE_LINES];
                lines.extend(power.iter().cloned());
                lines.truncate(BODY);
                (format!("{bus} power"), lines, None)
            }
            Page::Alert => (
                "alert".into(),
                vec![
                    format!("over {}mA: cut off", self.alert_ma),
                    "every wire floats".into(),
                    String::new(),
                    "unplug the part,".into(),
                    "then push".into(),
                ],
                None,
            ),
            Page::NotYet => {
                let (action, milestone) = ACTIONS[self.action];
                (
                    format!("{bus} {action}"),
                    vec![
                        "not in this firmware".into(),
                        format!("yet: milestone {milestone}"),
                        "(doc/specs/proper.md)".into(),
                    ],
                    None,
                )
            }
        }
    }

    /// What a turn, a push and a hold do on this page: the screen's bottom line.
    pub fn hints(&self) -> &'static str {
        match self.page {
            Page::Buses => "turn:pick push:select",
            Page::Parts | Page::Actions => "turn:pick push:ok hold:bk",
            Page::Wiring => "push:confirm hold:back",
            Page::Result if self.live_offer => "push:live hold:back",
            Page::Result if self.result_pages() > 1 => "turn:page push/hold:back",
            Page::Live => "push/hold: stop",
            Page::NotYet | Page::Power | Page::Result => "push/hold: back",
            Page::Alert => "push: wiring again",
            Page::Settings if self.editor.editing.is_some() => "turn:edit push:keep hold:x",
            Page::Settings => "turn:pick push:edit hold:bk",
        }
    }
}

/// `index` moved one item by a turn, around the list.
fn step(index: usize, count: usize, event: Event) -> usize {
    match event {
        Event::Next => (index + 1) % count,
        Event::Previous => (index + count - 1) % count,
        Event::Select | Event::Back => index,
    }
}

/// The status line on top of every screen: the bus, the part's current, its supply's volts, and the cell when proper
/// runs on it (no USB): `i2c   1.8mA 3.29V`, `servo 150mA 5.02V`, `i2c   0.12mA 3.29V b3.62V`. A reading not had yet
/// shows as `--`.
pub fn status_line(bus: Bus, current_ua: Option<i32>, supply_mv: Option<i32>, cell_mv: Option<i32>) -> String {
    let current = current_ua.map_or("--".into(), current_text);
    let supply = supply_mv.map_or("--".into(), volts);
    let mut line = format!("{:<5} {current} {supply}", bus.name());
    if let Some(cell) = cell_mv {
        line.push_str(&format!(" b{}", volts(cell)));
    }
    line
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::screen::COLUMNS;

    /// The menu after these events.
    fn after(events: &[Event]) -> Menu {
        let mut menu = Menu::new();
        for event in events {
            menu.handle(*event);
        }
        menu
    }

    #[test]
    fn turns_pick_a_bus_around_the_list() {
        assert_eq!(after(&[]).bus(), Bus::Auto);
        assert_eq!(after(&[Event::Next]).bus(), Bus::I2c);
        assert_eq!(
            after(&[Event::Previous]).bus(),
            Bus::Auto,
            "left of the first is the settings: no bus"
        );
        assert_eq!(after(&[Event::Previous, Event::Previous]).bus(), Bus::Pins);
        assert_eq!(after(&[Event::Next; 7]).bus(), Bus::Auto, "around, past the settings");
    }

    #[test]
    fn select_goes_in_and_back_comes_out() {
        let mut menu = after(&[Event::Next, Event::Select]);
        assert_eq!(menu.page(), Page::Parts);
        menu.handle(Event::Select);
        assert_eq!(menu.page(), Page::Wiring);
        assert_eq!(menu.checklist().bus(), Bus::I2c);
        menu.handle(Event::Select);
        assert_eq!(menu.page(), Page::Actions);
        assert!(menu.checklist().confirmed(), "the push confirmed the list");
        menu.handle(Event::Previous);
        menu.handle(Event::Select);
        assert_eq!(menu.page(), Page::NotYet);
        assert_eq!(menu.body(&Colours::default(), &[]).0, "i2c scripts");
        for page in [Page::Actions, Page::Wiring, Page::Parts, Page::Buses, Page::Buses] {
            menu.handle(Event::Back);
            assert_eq!(menu.page(), page);
        }
        assert_eq!(menu.bus(), Bus::I2c, "back keeps the bus chosen");
    }

    #[test]
    fn back_from_the_actions_opens_a_fresh_checklist() {
        let mut menu = after(&[Event::Select, Event::Select]);
        menu.checklist_mut().observe(1000, 3300);
        menu.handle(Event::Select);
        assert!(menu.checklist().confirmed());
        menu.handle(Event::Back);
        assert_eq!(menu.page(), Page::Wiring);
        assert!(
            !menu.checklist().confirmed(),
            "replugged meanwhile: everything is checked again"
        );
    }

    #[test]
    fn turns_on_the_checklist_and_the_note_change_nothing() {
        // NEGATIVE: a turn must not confirm or leave a page that has no list to pick from
        let mut menu = after(&[Event::Select, Event::Select]);
        menu.handle(Event::Next);
        menu.handle(Event::Previous);
        assert_eq!(menu.page(), Page::Wiring);
        assert!(!menu.checklist().confirmed());
        menu.handle(Event::Select);
        menu.handle(Event::Select);
        menu.handle(Event::Next);
        assert_eq!(menu.page(), Page::NotYet);
    }

    #[test]
    fn the_console_s_bus_opens_its_checklist_from_anywhere() {
        let mut menu = after(&[Event::Select, Event::Select, Event::Select]);
        menu.choose_bus(Bus::Servo);
        assert_eq!(menu.page(), Page::Wiring);
        assert_eq!(menu.bus(), Bus::Servo);
        assert_eq!(menu.checklist().bus(), Bus::Servo);
        menu.handle(Event::Back);
        menu.handle(Event::Back);
        assert_eq!(menu.page(), Page::Buses);
        assert_eq!(
            menu.body(&Colours::default(), &[]).2,
            Some(4),
            "servo stays highlighted"
        );
        assert_eq!(
            menu.body(&Colours::default(), &[]).1.last().map(String::as_str),
            Some("settings")
        );
    }

    #[test]
    fn every_page_fits_the_screen() {
        let mut menu = Menu::new();
        let mut pages = Vec::new();
        for events in [
            &[][..],
            &[Event::Select],
            &[Event::Select],
            &[Event::Select],
            &[Event::Select],
        ] {
            for event in events {
                menu.handle(*event);
            }
            pages.push(menu.page());
            let (title, lines, selected) = menu.body(&Colours::default(), &[]);
            assert!(title.chars().count() <= COLUMNS, "{title}");
            assert!(lines.len() <= LINES - 3, "{lines:?}");
            assert!(lines.iter().all(|line| line.chars().count() <= COLUMNS), "{lines:?}");
            assert!(selected.is_none_or(|index| index < lines.len()));
            assert!(menu.hints().chars().count() <= COLUMNS, "{}", menu.hints());
        }
        assert_eq!(
            pages,
            [Page::Buses, Page::Parts, Page::Wiring, Page::Actions, Page::NotYet]
        );
        // the longest checklist (I2C, AUTO, PINS: 8 wires) with its footer
        menu.choose_bus(Bus::Pins);
        assert_eq!(menu.body(&Colours::default(), &[]).1.len(), 10);
    }

    #[test]
    fn the_wiring_footer_says_whether_a_push_is_needed() {
        let mut menu = Menu::new();
        menu.choose_bus(Bus::Pins);
        assert_eq!(
            menu.body(&Colours::default(), &[]).1.last().map(String::as_str),
            Some("push: confirm all")
        );
        menu.checklist_mut().observe(300, 3300);
        assert_eq!(
            menu.body(&Colours::default(), &[]).1.last().map(String::as_str),
            Some("all proven: push=run")
        );
    }

    #[test]
    fn the_power_action_opens_its_page_with_room_for_the_trace() {
        let mut menu = after(&[Event::Next, Event::Select, Event::Select, Event::Select]);
        assert_eq!(menu.page(), Page::Actions);
        for _ in 0..POWER_ACTION {
            menu.handle(Event::Next);
        }
        menu.handle(Event::Select);
        assert_eq!(menu.page(), Page::Power);
        let figures = ["now 9.2mA 3.29V 30.2mW".to_string(), "limit 150mA alerts 0".to_string()];
        let (title, lines, selected) = menu.body(&Colours::default(), &figures);
        assert_eq!(title, "i2c power");
        assert_eq!(selected, None);
        assert!(lines[..TRACE_LINES].iter().all(String::is_empty), "the trace's lines");
        assert_eq!(lines[TRACE_LINES..], figures);
        assert!(lines.len() <= LINES - 3);
        menu.handle(Event::Next);
        assert_eq!(menu.page(), Page::Power, "a turn changes nothing");
        menu.handle(Event::Back);
        assert_eq!(menu.page(), Page::Actions);
    }

    #[test]
    fn an_alert_takes_any_page_and_a_push_opens_the_checklist_afresh() {
        for events in [
            &[][..],
            &[Event::Select, Event::Select],
            &[Event::Select, Event::Select, Event::Select],
        ] {
            let mut menu = after(events);
            menu.checklist_mut().observe(5_000, 3300);
            menu.alert(5);
            assert_eq!(menu.page(), Page::Alert);
            let (title, lines, _) = menu.body(&Colours::default(), &[]);
            assert_eq!(title, "alert");
            assert_eq!(lines[0], "over 5mA: cut off");
            assert!(lines.iter().all(|line| line.chars().count() <= COLUMNS));
            // NEGATIVE: a turn does not leave the alert
            menu.handle(Event::Next);
            assert_eq!(menu.page(), Page::Alert);
            menu.handle(Event::Select);
            assert_eq!(menu.page(), Page::Wiring);
            assert!(
                menu.checklist()
                    .entries()
                    .all(|(_, state)| *state == crate::wiring::State::Unproven)
            );
        }
    }

    #[test]
    fn the_settings_page_edits_a_value_and_asks_the_firmware_to_keep_it() {
        use crate::settings::Item;
        let mut menu = after(&[Event::Previous]);
        menu.update(Values {
            zero_ua: -19,
            current_ppm: 879_606,
            vbus_ppm: 997_376,
            cell_ppm: 980_887,
            limit_ma: 150,
            ..Values::default()
        });
        menu.handle(Event::Select);
        assert_eq!(menu.page(), Page::Settings);
        assert_eq!(menu.body(&Colours::default(), &[]).0, "settings");
        // the 5 V trim: two items down, a push to edit, three clicks down, a push to keep
        menu.handle(Event::Next);
        menu.handle(Event::Next);
        menu.handle(Event::Select);
        assert_eq!(menu.hints(), "turn:edit push:keep hold:x");
        for _ in 0..3 {
            menu.handle(Event::Previous);
        }
        menu.handle(Event::Select);
        assert_eq!(menu.take_request(), Some(Request::Set(Item::Vbus, 997_076)));
        assert_eq!(menu.take_request(), None, "asked once");
        menu.notice("kept x0.9971".into());
        let (_, lines, selected) = menu.body(&Colours::default(), &[]);
        assert_eq!(lines.last().map(String::as_str), Some("kept x0.9971"));
        assert_eq!(selected, Some(2));
        assert!(lines.iter().all(|line| line.chars().count() <= COLUMNS), "{lines:?}");
        // a hold while editing drops the edit; a hold after leaves the page
        menu.handle(Event::Select);
        menu.handle(Event::Next);
        menu.handle(Event::Back);
        assert_eq!(menu.page(), Page::Settings);
        assert_eq!(menu.take_request(), None, "a dropped edit asks nothing");
        menu.handle(Event::Back);
        assert_eq!(menu.page(), Page::Buses);
        assert_eq!(menu.bus(), Bus::Auto, "the settings never changed the bus");
    }

    #[test]
    fn the_zero_entry_asks_for_a_re_zero() {
        let mut menu = after(&[Event::Previous, Event::Select]);
        menu.handle(Event::Select);
        assert_eq!(menu.take_request(), Some(Request::Zero));
        assert_eq!(menu.page(), Page::Settings);
    }

    #[test]
    fn the_i2c_probe_is_asked_of_the_firmware_and_its_result_shown() {
        let mut menu = after(&[Event::Next, Event::Select, Event::Select, Event::Select]);
        assert_eq!((menu.page(), menu.bus()), (Page::Actions, Bus::I2c));
        menu.handle(Event::Select);
        assert_eq!(menu.take_action(), Some(Action::Probe));
        assert_eq!(menu.take_action(), None, "asked once");
        assert_eq!(menu.body(&Colours::default(), &[]).1, ["probing..."]);
        menu.result("i2c probe".into(), vec!["0x63 icp10111".into()]);
        assert_eq!(menu.page(), Page::Result);
        assert_eq!(menu.body(&Colours::default(), &[]).1, ["0x63 icp10111"]);
        menu.handle(Event::Back);
        assert_eq!(menu.page(), Page::Actions);
        // the uart probe is here (P7): asked of the firmware
        let mut uart = after(&[
            Event::Next,
            Event::Next,
            Event::Next,
            Event::Select,
            Event::Select,
            Event::Select,
            Event::Select,
        ]);
        assert_eq!(uart.take_action(), Some(Action::Probe));
        // NEGATIVE: on a bus whose probe is not here yet (the servos, P8), the note says when
        let mut servo = after(&[
            Event::Next,
            Event::Next,
            Event::Next,
            Event::Next,
            Event::Select,
            Event::Select,
            Event::Select,
            Event::Select,
        ]);
        assert_eq!(servo.take_action(), None);
        assert_eq!(servo.page(), Page::NotYet);
        // the spi probe is here: asked of the firmware under its own title
        let mut spi = after(&[Event::Next, Event::Next, Event::Select, Event::Select, Event::Select]);
        spi.handle(Event::Select);
        assert_eq!(spi.take_action(), Some(Action::Probe));
        assert_eq!(spi.body(&Colours::default(), &[]).0, "spi probe");
    }

    #[test]
    fn validate_and_tune_are_asked_of_the_firmware_and_their_pages_turn() {
        let actions = [
            Event::Next,
            Event::Select,
            Event::Select,
            Event::Select,
            Event::Next,
            Event::Next,
        ];
        let mut menu = after(&actions);
        menu.handle(Event::Select);
        assert_eq!(menu.take_action(), Some(Action::Validate));
        assert_eq!(menu.body(&Colours::default(), &[]).1, ["validating..."]);
        let lines: Vec<String> = (0..BODY + 3).map(|index| format!("line {index}")).collect();
        menu.result("i2c validate".into(), lines);
        let (title, body, _) = menu.body(&Colours::default(), &[]);
        assert_eq!((title.as_str(), body.len()), ("i2c validate 1/2", BODY));
        assert_eq!(menu.hints(), "turn:page push/hold:back");
        menu.handle(Event::Next);
        let (title, body, _) = menu.body(&Colours::default(), &[]);
        assert_eq!(title, "i2c validate 2/2");
        assert_eq!(body, ["line 13", "line 14", "line 15"]);
        // NEGATIVE: no turn past the last page or before the first
        menu.handle(Event::Next);
        assert_eq!(menu.body(&Colours::default(), &[]).0, "i2c validate 2/2");
        menu.handle(Event::Previous);
        menu.handle(Event::Previous);
        assert_eq!(menu.body(&Colours::default(), &[]).0, "i2c validate 1/2");
        menu.handle(Event::Back);
        menu.handle(Event::Next);
        menu.handle(Event::Select);
        assert_eq!(menu.take_action(), Some(Action::Tune));
        // NEGATIVE: one screenful has no page number and no turn hint
        menu.result("i2c tune".into(), vec!["pass".into()]);
        assert_eq!(menu.body(&Colours::default(), &[]).0, "i2c tune");
        assert_eq!(menu.hints(), "push/hold: back");
    }

    #[test]
    fn a_validate_s_result_offers_the_live_view_until_a_push_or_hold_stops_it() {
        let mut menu = after(&[
            Event::Next,
            Event::Select,
            Event::Select,
            Event::Select,
            Event::Next,
            Event::Next,
        ]);
        menu.handle(Event::Select);
        assert_eq!(menu.take_action(), Some(Action::Validate));
        menu.result("i2c validate".into(), vec!["pass".into()]);
        menu.offer_live();
        assert_eq!(menu.hints(), "push:live hold:back");
        menu.handle(Event::Select);
        assert_eq!((menu.page(), menu.take_action()), (Page::Live, Some(Action::Live)));
        menu.live(vec!["lsm6dso32 fresh".into()], None);
        assert_eq!(
            menu.body(&Colours::default(), &[]),
            ("i2c live".into(), vec!["lsm6dso32 fresh".into()], None)
        );
        assert_eq!(menu.hints(), "push/hold: stop");
        menu.handle(Event::Back);
        assert_eq!(menu.page(), Page::Actions);
        // NEGATIVE: a refresh after the stop does not bring the page back; a plain result offers nothing
        menu.live(vec!["late".into()], None);
        assert_eq!(menu.page(), Page::Actions);
        menu.result("i2c probe".into(), vec!["0x6a".into()]);
        menu.handle(Event::Select);
        assert_eq!((menu.page(), menu.take_action()), (Page::Actions, None));
    }

    #[test]
    fn a_late_result_never_covers_an_alert_or_a_checklist() {
        let mut menu = after(&[
            Event::Next,
            Event::Select,
            Event::Select,
            Event::Select,
            Event::Next,
            Event::Next,
        ]);
        menu.handle(Event::Select);
        assert_eq!(menu.take_action(), Some(Action::Validate));
        menu.alert(150);
        menu.result("i2c validate".into(), vec!["pass".into()]);
        assert_eq!(menu.page(), Page::Alert, "the unplug warning stays");
        menu.handle(Event::Select);
        assert_eq!(
            menu.page(),
            Page::Wiring,
            "a push after the alert opens the checklist afresh"
        );
        menu.result("i2c validate".into(), vec!["pass".into()]);
        assert_eq!(menu.page(), Page::Wiring);
        // NEGATIVE: a result after a hold back to the actions is shown
        menu.handle(Event::Select);
        menu.result("i2c probe".into(), vec!["0x6a".into()]);
        assert_eq!(menu.page(), Page::Result);
    }

    #[test]
    fn the_straps_are_one_action_with_no_replug() {
        let mut menu = after(&[Event::Next, Event::Select, Event::Select, Event::Select, Event::Next]);
        menu.handle(Event::Select);
        assert_eq!(menu.take_action(), Some(Action::Straps));
        assert_eq!(menu.body(&Colours::default(), &[]).1, ["driving sdo..."]);
        menu.result("i2c straps".into(), vec!["lsm6dso32: sdo proven".into()]);
        assert_eq!(menu.hints(), "push/hold: back");
        // NEGATIVE: the result's push asks nothing more of the firmware
        menu.handle(Event::Select);
        assert_eq!(menu.take_action(), None);
        assert_eq!(menu.page(), Page::Actions);
    }

    #[test]
    fn a_wire_shown_wrong_holds_the_checklist() {
        let mut menu = after(&[Event::Next, Event::Select, Event::Select]);
        menu.checklist_mut().refute(4, "sda low".into());
        menu.handle(Event::Select);
        assert_eq!(menu.page(), Page::Wiring, "the action waits for the wire");
        assert_eq!(
            menu.body(&Colours::default(), &[]).1.last().map(String::as_str),
            Some("fix the wire shown no")
        );
    }

    #[test]
    fn the_status_line_shows_the_bus_the_part_and_the_cell() {
        assert_eq!(status_line(Bus::I2c, Some(1799), Some(3286), None), "i2c   1.8mA 3.29V");
        assert_eq!(
            status_line(Bus::Servo, Some(150_000), Some(5021), None),
            "servo 150mA 5.02V"
        );
        let battery = status_line(Bus::Spi, Some(124), Some(3286), Some(3618));
        assert_eq!(battery, "spi   0.12mA 3.29V b3.62V");
        assert!(battery.chars().count() <= COLUMNS);
        // NEGATIVE: no reading yet is shown as such, never as 0
        assert_eq!(status_line(Bus::Auto, None, None, None), "auto  -- --");
        // NEGATIVE: under the resolution is not a number
        assert_eq!(
            status_line(Bus::Pins, Some(14), Some(3286), None),
            "pins  <0.10mA 3.29V"
        );
    }
}
