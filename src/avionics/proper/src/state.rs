//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What the UI loop and the console share, behind one lock: the menu (the console's `bus` moves it, the UI loop
//! drives it), the cable's colours, and the latest readings. Neither side holds the lock for longer than a screen's
//! composing.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use proper_ui::menu::Menu;
use proper_ui::wiring::{Bus, Colours};

/// The 5 V sense above this means proper is on USB, mV (USB's 4.75 V less the sense's error).
const USB_MV: i32 = 4000;

/// The latest readings; None until the first one, or when the part that gives it does not answer.
#[derive(Clone, Copy, Debug, Default)]
pub struct Readings {
    /// The part's current through the INA226's shunt, uA.
    pub part_ua: Option<i32>,
    /// The 3.3 V at J1-3 (the INA226's VBS), mV.
    pub supply_mv: Option<i32>,
    /// The USB 5 V at J1-1 (the D2 sense, trimmed), mV.
    pub vbus_mv: Option<i32>,
    /// The cell after SW1 (the MTDI sense, trimmed), mV.
    pub cell_mv: Option<i32>,
}

impl Readings {
    /// Whether proper runs on USB (else on its cell).
    pub fn on_usb(&self) -> bool {
        self.vbus_mv.is_some_and(|millivolts| millivolts >= USB_MV)
    }

    /// The supply of a part on `bus`: the 5 V for a servo, the 3.3 V for everything else.
    pub fn supply_for(&self, bus: Bus) -> Option<i32> {
        if bus == Bus::Servo {
            self.vbus_mv
        } else {
            self.supply_mv
        }
    }
}

/// The shared state.
pub struct State {
    /// The menu.
    pub menu: Menu,
    /// The cable's colours (NVS's copy is crate::settings').
    pub colours: Colours,
    /// The latest readings.
    pub readings: Readings,
}

/// The state as the threads hold it.
pub type Shared = Arc<Mutex<State>>;

/// The state locked; a panic elsewhere left it as it was (the watchdog restarts a wedged proper anyway).
pub fn lock(shared: &Shared) -> MutexGuard<'_, State> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}
