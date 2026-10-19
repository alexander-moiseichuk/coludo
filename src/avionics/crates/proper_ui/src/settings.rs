//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's settings page (the operator's ask, 2026-10-19): the calibration the board keeps in NVS, visible and
//! editable on the screen as on the console (`settings`, `settings set`). Each value has its bounds here, so the knob,
//! the console and a corrupt NVS key are held to the same ones.
//!
//! - **the zero** (`zero_ua`): the INA226's own reading with J1 empty; a push re-zeroes from the last readings;
//! - **the current trim** (`current_ppm`), **the 5 V and cell trims** (`vbus_ppm`, `cell_ppm`): a push edits, each
//!   turn a step of [`TRIM_STEP_PPM`] (0.01 %), the corrected reading shown live beside it so the operator turns until
//!   proper agrees with a meter; a push saves, a hold cancels;
//! - **the ALERT's limit** (this bus's, `power limit`): edited the same way in steps of [`LIMIT_STEP_MA`], kept until
//!   the bus changes (not in NVS: it belongs to the part on the cable).

use crate::power::{CURRENT_TRIM_MOST, PPM, VOLTAGE_TRIM_MOST, ZERO_MOST_UA};
use crate::wiring::volts;

/// A trim's step per click, ppm (0.01 %).
pub const TRIM_STEP_PPM: i64 = 100;

/// The limit's step per click, mA.
pub const LIMIT_STEP_MA: i64 = 5;

/// One setting on the page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Item {
    /// The INA226's zero.
    Zero,
    /// The current's trim.
    Current,
    /// The 5 V divider's trim.
    Vbus,
    /// The cell divider's trim.
    Cell,
    /// The ALERT's limit on the bus chosen now.
    Limit,
}

impl Item {
    /// The page's items, in order.
    pub const ALL: [Item; 5] = [Item::Zero, Item::Current, Item::Vbus, Item::Cell, Item::Limit];

    /// Its key: NVS's and the console's.
    pub fn key(self) -> &'static str {
        match self {
            Item::Zero => "zero_ua",
            Item::Current => "current_ppm",
            Item::Vbus => "vbus_ppm",
            Item::Cell => "cell_ppm",
            Item::Limit => "limit_ma",
        }
    }

    /// The item a key names.
    pub fn from_key(key: &str) -> Option<Item> {
        Item::ALL.into_iter().find(|item| item.key() == key)
    }

    /// The values it takes, both ends included.
    pub fn bounds(self) -> (i64, i64) {
        match self {
            Item::Zero => (-i64::from(ZERO_MOST_UA), i64::from(ZERO_MOST_UA)),
            Item::Current => (PPM - CURRENT_TRIM_MOST, PPM + CURRENT_TRIM_MOST),
            Item::Vbus | Item::Cell => (PPM - VOLTAGE_TRIM_MOST, PPM + VOLTAGE_TRIM_MOST),
            Item::Limit => (1, 1000),
        }
    }

    /// One click's step; the zero is re-measured, never turned.
    pub fn step(self) -> i64 {
        match self {
            Item::Zero => 0,
            Item::Limit => LIMIT_STEP_MA,
            _ => TRIM_STEP_PPM,
        }
    }

    /// `value` if inside the bounds.
    ///
    /// Errors: outside, named with the bounds.
    pub fn check(self, value: i64) -> Result<i64, String> {
        let (low, high) = self.bounds();
        if (low..=high).contains(&value) {
            Ok(value)
        } else {
            Err(format!("{} takes {low}..{high}, not {value}", self.key()))
        }
    }
}

/// The values the page shows, and the raw readings the live corrected values are made from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Values {
    /// The zero, uA.
    pub zero_ua: i32,
    /// The current trim, ppm.
    pub current_ppm: i64,
    /// The 5 V trim, ppm.
    pub vbus_ppm: i64,
    /// The cell trim, ppm.
    pub cell_ppm: i64,
    /// The ALERT's limit on this bus, mA.
    pub limit_ma: i64,
    /// The INA226's reading now, uncorrected, uA.
    pub raw_ua: Option<i32>,
    /// The 5 V sense now, untrimmed, mV.
    pub vbus_untrimmed_mv: Option<i32>,
    /// The cell sense now, untrimmed, mV.
    pub cell_untrimmed_mv: Option<i32>,
}

impl Values {
    /// An item's value.
    pub fn get(&self, item: Item) -> i64 {
        match item {
            Item::Zero => i64::from(self.zero_ua),
            Item::Current => self.current_ppm,
            Item::Vbus => self.vbus_ppm,
            Item::Cell => self.cell_ppm,
            Item::Limit => self.limit_ma,
        }
    }

    /// An item's page line with `value` in place of its own (the value being edited): the value, and what it makes
    /// of the reading now.
    pub fn line(&self, item: Item, value: i64) -> String {
        let factor = |ppm: i64| format!("x{:.4}", ppm as f64 / PPM as f64);
        let scaled = |reading: Option<i32>, ppm: i64| {
            reading.map_or("--".into(), |millivolts| {
                volts((i64::from(millivolts) * ppm / PPM) as i32)
            })
        };
        match item {
            Item::Zero => format!("zero    {value}uA"),
            Item::Current => {
                let now = self.raw_ua.map_or("--".into(), |raw| {
                    crate::power::current_text((i64::from(raw - self.zero_ua) * value / PPM) as i32)
                });
                format!("current {} {now}", factor(value))
            }
            Item::Vbus => format!("5V      {} {}", factor(value), scaled(self.vbus_untrimmed_mv, value)),
            Item::Cell => format!("cell    {} {}", factor(value), scaled(self.cell_untrimmed_mv, value)),
            Item::Limit => format!("limit   {value}mA"),
        }
    }
}

/// What the page asks the firmware to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// Re-measure the zero (J1 empty).
    Zero,
    /// Keep `value` for the item.
    Set(Item, i64),
}

/// The page's cursor and the value being edited.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Editor {
    /// The item under the cursor, an index into [`Item::ALL`].
    pub cursor: usize,
    /// The value being edited, if one is.
    pub editing: Option<i64>,
}

impl Editor {
    /// The item under the cursor.
    pub fn item(&self) -> Item {
        Item::ALL[self.cursor]
    }

    /// A turn: the next or the previous item, or while editing the value a step (held to the bounds).
    pub fn turn(&mut self, clicks: i64) {
        match self.editing {
            Some(value) => {
                let (low, high) = self.item().bounds();
                self.editing = Some((value + clicks * self.item().step()).clamp(low, high));
            }
            None => {
                let count = Item::ALL.len() as i64;
                self.cursor = (self.cursor as i64 + clicks).rem_euclid(count) as usize;
            }
        }
    }

    /// A push: the zero re-measured, an edit started (from `values`), or the edit kept.
    pub fn push(&mut self, values: &Values) -> Option<Request> {
        match (self.item(), self.editing.take()) {
            (Item::Zero, _) => Some(Request::Zero),
            (item, Some(value)) => Some(Request::Set(item, value)),
            (item, None) => {
                self.editing = Some(values.get(item));
                None
            }
        }
    }

    /// A hold while editing: the edit dropped; true when there was one (else the hold leaves the page).
    pub fn cancel(&mut self) -> bool {
        self.editing.take().is_some()
    }

    /// The page's lines, with the edited value in place (marked `*`) and the item under the cursor selected.
    pub fn lines(&self, values: &Values) -> (Vec<String>, usize) {
        let lines = Item::ALL
            .iter()
            .enumerate()
            .map(|(index, item)| {
                let value = match self.editing {
                    Some(edited) if index == self.cursor => edited,
                    _ => values.get(*item),
                };
                let line = values.line(*item, value);
                if self.editing.is_some() && index == self.cursor {
                    format!("*{line}")
                } else {
                    line
                }
            })
            .collect();
        (lines, self.cursor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::screen::COLUMNS;

    /// The first board's values (2026-10-19) and readings with the 358 Ohm in.
    fn board() -> Values {
        Values {
            zero_ua: -19,
            current_ppm: 879_606,
            vbus_ppm: 997_376,
            cell_ppm: 980_887,
            limit_ma: 150,
            raw_ua: Some(10_409),
            vbus_untrimmed_mv: Some(5_335),
            cell_untrimmed_mv: Some(3_689),
        }
    }

    #[test]
    fn every_item_has_a_key_that_finds_it_and_bounds_its_value() {
        for item in Item::ALL {
            assert_eq!(Item::from_key(item.key()), Some(item));
            let (low, high) = item.bounds();
            assert_eq!(item.check(low), Ok(low));
            assert_eq!(item.check(high), Ok(high));
            // NEGATIVE: one past either end
            assert!(item.check(low - 1).is_err());
            assert!(item.check(high + 1).expect_err("past").contains(item.key()));
        }
        assert_eq!(Item::from_key("current"), None);
        assert!(
            Item::Current.check(879_606).is_ok(),
            "the first board's x0.88 is inside"
        );
        assert!(Item::Vbus.check(879_606).is_err(), "a divider's trim is held to 5 %");
    }

    #[test]
    fn the_lines_show_each_value_and_what_it_makes_of_the_reading() {
        let values = board();
        let (lines, cursor) = Editor::default().lines(&values);
        assert_eq!(cursor, 0);
        assert_eq!(lines[0], "zero    -19uA");
        assert_eq!(lines[1], "current x0.8796 9.2mA");
        assert_eq!(lines[2], "5V      x0.9974 5.32V");
        assert_eq!(lines[3], "cell    x0.9809 3.62V");
        assert_eq!(lines[4], "limit   150mA");
        // the longest a line gets: the current under the resolution, being edited
        let mut idle = values;
        idle.raw_ua = Some(-19);
        let editing = Editor {
            cursor: 1,
            editing: Some(879_606),
        };
        let longest = &editing.lines(&idle).0[1];
        assert_eq!(longest, "*current x0.8796 <0.10mA");
        assert!(
            lines
                .iter()
                .chain([longest])
                .all(|line| line.chars().count() <= COLUMNS),
            "{lines:?}"
        );
    }

    #[test]
    fn a_trim_is_turned_live_and_kept_by_a_push() {
        let values = board();
        let mut editor = Editor::default();
        editor.turn(2);
        assert_eq!(editor.item(), Item::Vbus);
        assert_eq!(editor.push(&values), None, "the first push starts the edit");
        editor.turn(-26);
        let (lines, _) = editor.lines(&values);
        assert_eq!(
            lines[2], "*5V      x0.9948 5.31V",
            "the reading follows the turned trim"
        );
        assert_eq!(editor.push(&values), Some(Request::Set(Item::Vbus, 994_776)));
        assert_eq!(editor.editing, None);
    }

    #[test]
    fn a_hold_drops_the_edit_and_the_bounds_hold_the_turn() {
        let values = board();
        let mut editor = Editor {
            cursor: 4,
            editing: None,
        };
        editor.push(&values);
        editor.turn(-1000);
        assert_eq!(editor.editing, Some(1), "the limit stops at 1 mA");
        editor.turn(1000);
        assert_eq!(editor.editing, Some(1000));
        assert!(editor.cancel(), "the hold drops the edit");
        assert!(!editor.cancel(), "a second hold leaves the page");
        // NEGATIVE: a trim turned far is held to its bounds, never past
        let mut editor = Editor {
            cursor: 1,
            editing: None,
        };
        editor.push(&values);
        editor.turn(100_000);
        assert_eq!(editor.editing, Some(PPM + CURRENT_TRIM_MOST));
    }

    #[test]
    fn the_zero_is_re_measured_and_turns_move_the_cursor_around() {
        let values = board();
        let mut editor = Editor::default();
        assert_eq!(editor.push(&values), Some(Request::Zero));
        assert_eq!(editor.editing, None, "the zero is never turned");
        editor.turn(-1);
        assert_eq!(editor.item(), Item::Limit, "left of the first is the last");
        editor.turn(1);
        assert_eq!(editor.item(), Item::Zero);
    }
}
