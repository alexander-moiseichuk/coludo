//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's controls (doc/specs/proper.md "User interface"): the KY-040's turns and push, and the XIAO's BOOT button
//! as the fallback, as the menu's four [`Event`]s. The firmware reads the hardware (the pulse counter's running count,
//! the encoder's two lines, the buttons' levels); this is the arithmetic.
//!
//! - **Turn**: one click is one full quadrature cycle of the KY-040 (CLK falls and rises once), which the pulse
//!   counter, counting every edge of both lines, sees as [`COUNTS_PER_CLICK`]. A click counts once the count moved
//!   3/4 of the way, so a knob resting on a contact's edge (one line chattering) never steps; whenever both lines
//!   read high the knob sits on a click, and the count is taken as exact there.
//! - **Push** (< [`SHORT_MS`]) selects; **hold** (>= [`HOLD_MS`]) goes back, at the moment it is reached, not on the
//!   release; a press in between does nothing. BOOT: a click is the next item, a hold selects.

/// What the operator asked of the menu.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// The next item (a turn right, or a BOOT click).
    Next,
    /// The previous item (a turn left).
    Previous,
    /// Select (an encoder push, or a BOOT hold).
    Select,
    /// Back (an encoder hold).
    Back,
}

/// The pulse counter's counts per click.
pub const COUNTS_PER_CLICK: i32 = 4;

/// How far past the last click the count must move for the next one: 3/4 of a click.
const CLICK_THRESHOLD: i32 = 3;

/// The turns, from the pulse counter's running count.
pub struct Clicks {
    /// The count at the last click.
    last: i32,
}

impl Clicks {
    /// Starts at the counter's `count` (the knob at rest on a click).
    pub fn new(count: i32) -> Clicks {
        Clicks { last: count }
    }

    /// The clicks since the last call, right positive. `resting` says both lines read high: the knob sits on a
    /// click, so the count is a whole number of clicks from the last one (the nearest, if an edge was missed).
    pub fn turned(&mut self, count: i32, resting: bool) -> i32 {
        let moved = count.wrapping_sub(self.last);
        let clicks = if resting {
            (moved + moved.signum() * COUNTS_PER_CLICK / 2) / COUNTS_PER_CLICK
        } else if moved >= CLICK_THRESHOLD {
            (moved - CLICK_THRESHOLD) / COUNTS_PER_CLICK + 1
        } else if moved <= -CLICK_THRESHOLD {
            (moved + CLICK_THRESHOLD) / COUNTS_PER_CLICK - 1
        } else {
            0
        };
        self.last = if resting {
            count
        } else {
            self.last.wrapping_add(clicks * COUNTS_PER_CLICK)
        };
        clicks
    }
}

/// A press shorter than this selects, ms.
pub const SHORT_MS: u32 = 400;

/// A press held this long goes back, ms.
pub const HOLD_MS: u32 = 700;

/// A level must hold this long to count (contact bounce), ms.
pub const DEBOUNCE_MS: u32 = 20;

/// What a button did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Press {
    /// Pressed and released within [`SHORT_MS`].
    Short,
    /// Held for [`HOLD_MS`] (reported once, while still down).
    Hold,
}

/// One push button, debounced and timed.
#[derive(Default)]
pub struct Button {
    /// The debounced level: pressed.
    down: bool,
    /// When the debounced level last changed, ms.
    since: u32,
    /// The level last read.
    raw: bool,
    /// When the read level last changed, ms.
    raw_since: u32,
    /// This press already reported its hold.
    held: bool,
}

impl Button {
    /// A released button.
    pub fn new() -> Button {
        Button::default()
    }

    /// The button read `pressed` at `now_ms` (a free-running millisecond clock); what it did, if anything.
    pub fn update(&mut self, pressed: bool, now_ms: u32) -> Option<Press> {
        if pressed != self.raw {
            self.raw = pressed;
            self.raw_since = now_ms;
        }
        if self.raw != self.down && now_ms.wrapping_sub(self.raw_since) >= DEBOUNCE_MS {
            let length = self.raw_since.wrapping_sub(self.since);
            self.down = self.raw;
            self.since = self.raw_since;
            let held = core::mem::take(&mut self.held);
            return (!self.down && !held && length < SHORT_MS).then_some(Press::Short);
        }
        if self.down && !self.held && now_ms.wrapping_sub(self.since) >= HOLD_MS {
            self.held = true;
            return Some(Press::Hold);
        }
        None
    }
}

/// The encoder's push as an event: a push selects, a hold goes back.
pub fn encoder_event(press: Press) -> Event {
    match press {
        Press::Short => Event::Select,
        Press::Hold => Event::Back,
    }
}

/// BOOT's press as an event: a click is the next item, a hold selects.
pub fn boot_event(press: Press) -> Event {
    match press {
        Press::Short => Event::Next,
        Press::Hold => Event::Select,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_click_is_four_counts_and_counts_at_three_quarters() {
        let mut clicks = Clicks::new(0);
        assert_eq!(clicks.turned(1, false), 0);
        assert_eq!(clicks.turned(2, false), 0);
        assert_eq!(clicks.turned(3, false), 1, "3/4 of the way");
        assert_eq!(clicks.turned(4, true), 0, "resting on the click it already counted");
        assert_eq!(
            clicks.turned(13, false),
            2,
            "a fast turn: two clicks and 3/4 of the next"
        );
        assert_eq!(clicks.turned(16, true), 1);
        assert_eq!(clicks.turned(8, true), -2, "left");
        assert_eq!(clicks.turned(5, false), -1, "3 counts back is 3/4 of a click left");
        assert_eq!(clicks.turned(4, true), 0, "resting on the click it already counted");
    }

    #[test]
    fn a_line_chattering_at_rest_never_steps() {
        // NEGATIVE: the knob left on a contact's edge: one line flips back and forth, the count between 4 and 6
        let mut clicks = Clicks::new(4);
        for count in [5, 4, 5, 6, 5, 4, 5, 6, 5] {
            assert_eq!(clicks.turned(count, false), 0, "{count}");
        }
    }

    #[test]
    fn resting_takes_the_nearest_whole_click() {
        // a missed edge leaves the count one off; at rest the nearest click is taken, so the error does not carry
        let mut clicks = Clicks::new(0);
        assert_eq!(clicks.turned(7, true), 2, "7 counts: two clicks, one edge missed");
        assert_eq!(clicks.turned(11, true), 1);
        assert_eq!(
            clicks.turned(9, true),
            -1,
            "a half click back at rest rounds away from zero"
        );
    }

    #[test]
    fn the_count_wraps_without_a_burst() {
        let mut clicks = Clicks::new(i32::MAX - 1);
        assert_eq!(clicks.turned(i32::MIN + 2, true), 1);
    }

    /// The presses a button reports over `levels`: (ms, pressed) reads.
    fn presses(levels: &[(u32, bool)]) -> Vec<(u32, Press)> {
        let mut button = Button::new();
        let mut reported = Vec::new();
        let mut level = false;
        let mut readings = levels.iter().peekable();
        for now in 0..3000 {
            while let Some(&&(at, pressed)) = readings.peek()
                && at == now
            {
                level = pressed;
                readings.next();
            }
            if let Some(press) = button.update(level, now) {
                reported.push((now, press));
            }
        }
        reported
    }

    #[test]
    fn a_short_press_selects_on_release() {
        assert_eq!(presses(&[(100, true), (250, false)]), [(270, Press::Short)]);
    }

    #[test]
    fn a_hold_goes_back_once_while_held_and_its_release_does_nothing() {
        assert_eq!(presses(&[(100, true), (1500, false)]), [(800, Press::Hold)]);
    }

    #[test]
    fn a_press_between_short_and_hold_does_nothing() {
        // NEGATIVE: 500 ms is neither a select nor a back
        assert!(presses(&[(100, true), (600, false)]).is_empty());
    }

    #[test]
    fn bounce_is_ignored() {
        // NEGATIVE: contacts bouncing for 6 ms around a press count as one press, and a 5 ms glitch as none
        let bouncy = [
            (100, true),
            (102, false),
            (103, true),
            (106, false),
            (106, true),
            (300, false),
        ];
        assert_eq!(presses(&bouncy), [(320, Press::Short)]);
        assert!(presses(&[(100, true), (105, false)]).is_empty());
    }

    #[test]
    fn two_quick_presses_are_two_selects() {
        let quick = [(100, true), (200, false), (300, true), (400, false)];
        assert_eq!(presses(&quick), [(220, Press::Short), (420, Press::Short)]);
    }

    #[test]
    fn the_encoder_and_boot_map_their_presses() {
        assert_eq!(encoder_event(Press::Short), Event::Select);
        assert_eq!(encoder_event(Press::Hold), Event::Back);
        assert_eq!(boot_event(Press::Short), Event::Next);
        assert_eq!(boot_event(Press::Hold), Event::Select);
    }
}
