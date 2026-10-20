//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What the UI loop, the power thread and the console share, behind one lock: the menu (the console's `bus` moves it,
//! the UI loop drives it, an ALERT takes it), the cable's colours, and the power state the power thread keeps
//! (crate::power). No side holds the lock longer than a screen's composing.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use proper_ui::menu::Menu;
use proper_ui::power::{Calibration, Meter, PPM, part_mv};
use proper_ui::wiring::{Bus, Colours};

/// The 5 V sense above this means proper is on USB, mV (USB's 4.75 V less the sense's error).
const USB_MV: i32 = 4000;

/// The INA226 readings kept for the console's zero and trims: ~0.6 s of them.
pub const RECENT: usize = 64;

/// The ALERT's limit on a servo's 5 V, mA (doc/specs/proper.md `power limit`).
const SERVO_LIMIT_MA: i64 = 1000;

/// The ALERT's limit on everything else, mA.
const PART_LIMIT_MA: i64 = 150;

/// The top of the INA226's reading on proper's 0.1 Ohm shunt, in its own mA: +81.92 mV, where the shunt voltage
/// saturates (and the signed ALERT limit's top: drivers::ina226::alert_limit). A servo's 1 A cannot be set; the
/// limit is capped at [`SHUNT_TOP_SHARE`] of it (~684 true mA with the module's trim): a saturated reading (~712 mA,
/// MEASURED on a servo's start spike) must still exceed it, or the servo bus's software trip could never fire.
const SHUNT_TOP_MA: i64 = 819;

/// The share of [`SHUNT_TOP_MA`] a limit may reach, percent.
const SHUNT_TOP_SHARE: i64 = 95;

/// What the power thread measures, as it measured it, and the corrections the console keeps.
pub struct Power {
    /// The INA226's zero and current trim.
    pub calibration: Calibration,
    /// The 5 V divider's trim, ppm.
    pub vbus_ppm: i64,
    /// The cell divider's trim, ppm.
    pub cell_ppm: i64,
    /// The figures since the plug-in.
    pub meter: Meter,
    /// `power limit`'s value for the bus chosen now; None: the bus's own.
    pub limit_ma: Option<i64>,
    /// ALERTs since boot.
    pub alerts: u32,
    /// The INA226's latest current reading, uncorrected, uA.
    pub raw_ua: Option<i32>,
    /// Its latest [`RECENT`] readings, oldest first.
    pub recent: VecDeque<i32>,
    /// The 3.3 V at J1-3 (the INA226's VBS), mV.
    pub supply_mv: Option<i32>,
    /// The 5 V sense's reading, untrimmed, mV.
    pub vbus_untrimmed_mv: Option<i32>,
    /// The cell sense's reading, untrimmed, mV.
    pub cell_untrimmed_mv: Option<i32>,
}

impl Power {
    /// Nothing measured yet, with the kept corrections.
    pub fn new(calibration: Calibration, vbus_ppm: i64, cell_ppm: i64) -> Power {
        Power {
            calibration,
            vbus_ppm,
            cell_ppm,
            meter: Meter::new(),
            limit_ma: None,
            alerts: 0,
            raw_ua: None,
            recent: VecDeque::with_capacity(RECENT),
            supply_mv: None,
            vbus_untrimmed_mv: None,
            cell_untrimmed_mv: None,
        }
    }

    /// The part's true current, uA.
    pub fn part_ua(&self) -> Option<i32> {
        self.raw_ua.map(|raw| self.calibration.current_ua(raw))
    }

    /// The USB 5 V, trimmed, mV.
    pub fn vbus_mv(&self) -> Option<i32> {
        self.vbus_untrimmed_mv
            .map(|millivolts| trimmed(millivolts, self.vbus_ppm))
    }

    /// The cell, trimmed, mV.
    pub fn cell_mv(&self) -> Option<i32> {
        self.cell_untrimmed_mv
            .map(|millivolts| trimmed(millivolts, self.cell_ppm))
    }

    /// Whether proper runs on USB (else on its cell).
    pub fn on_usb(&self) -> bool {
        self.vbus_mv().is_some_and(|millivolts| millivolts >= USB_MV)
    }

    /// The rail that supplies a part on `bus`: the 5 V for a servo, the 3.3 V for everything else, mV.
    pub fn rail_mv(&self, bus: Bus) -> Option<i32> {
        if bus == Bus::Servo {
            self.vbus_mv()
        } else {
            self.supply_mv
        }
    }

    /// The part's own volts on `bus`: its rail less the shunt path's drop, mV.
    pub fn part_mv(&self, bus: Bus) -> Option<i32> {
        self.rail_mv(bus).map(|rail| part_mv(rail, self.raw_ua.unwrap_or(0)))
    }

    /// The ALERT's limit on `bus`, mA: `power limit`'s, or the bus's own, capped at what the shunt can trip at.
    pub fn limit_ma(&self, bus: Bus) -> i64 {
        let asked = self.limit_ma.unwrap_or(if bus == Bus::Servo {
            SERVO_LIMIT_MA
        } else {
            PART_LIMIT_MA
        });
        asked.min(SHUNT_TOP_MA * self.calibration.current_ppm / PPM * SHUNT_TOP_SHARE / 100)
    }

    /// The mean of the recent readings, uA; None before any.
    pub fn recent_mean_ua(&self) -> Option<i32> {
        (!self.recent.is_empty())
            .then(|| (self.recent.iter().map(|value| i64::from(*value)).sum::<i64>() / self.recent.len() as i64) as i32)
    }
}

/// A reading scaled by its trim.
fn trimmed(millivolts: i32, ppm: i64) -> i32 {
    (i64::from(millivolts) * ppm / PPM) as i32
}

/// The shared state.
pub struct State {
    /// The menu.
    pub menu: Menu,
    /// The cable's colours (NVS's copy is crate::settings').
    pub colours: Colours,
    /// The power state.
    pub power: Power,
    /// The bus the wires were last released for ([`State::settle_bus`]).
    pub wired_bus: Bus,
}

impl State {
    /// A bus change lets go of the old bus's wires, at once and once: whoever changed the bus (the UI loop after a
    /// knob event, the console's `bus` and `ui press`) calls this under the lock, so an action asked right after it
    /// runs on wires already released, never under a release that comes later.
    pub fn settle_bus(&mut self) {
        let bus = self.menu.bus();
        if bus != self.wired_bus {
            self.wired_bus = bus;
            crate::wires::release_all();
        }
    }
}

/// The state as the threads hold it.
pub type Shared = Arc<Mutex<State>>;

/// The state locked; a panic elsewhere left it as it was (the watchdog restarts a wedged proper anyway).
pub fn lock(shared: &Shared) -> MutexGuard<'_, State> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}
