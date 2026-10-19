//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The calibration kept and changed in one place (crates/proper_ui::settings has the items and their bounds): the
//! settings page's knob (the UI loop), `settings set` and `power zero` / `power trim` (the console) all apply a value
//! here, so each is held to the same bounds, saved to NVS the same way (the ALERT's limit excepted: it belongs to the
//! part on the cable) and in force at once.

use std::sync::{Mutex, PoisonError};

use proper_ui::power::{PPM, zero};
use proper_ui::settings::{Item, Values};

use crate::settings::Settings;
use crate::state::State;

/// The settings as the page and the console show them.
pub fn values(state: &State) -> Values {
    let power = &state.power;
    Values {
        zero_ua: power.calibration.zero_ua,
        current_ppm: power.calibration.current_ppm,
        vbus_ppm: power.vbus_ppm,
        cell_ppm: power.cell_ppm,
        limit_ma: power.limit_ma(state.menu.bus()),
        raw_ua: power.raw_ua,
        vbus_untrimmed_mv: power.vbus_untrimmed_mv,
        cell_untrimmed_mv: power.cell_untrimmed_mv,
    }
}

/// Keeps `value` for `item`: checked against its bounds, saved to NVS (all but the limit) and in force; one line
/// saying what was kept.
///
/// Errors: out of bounds, or NVS refused the write.
pub fn apply(state: &mut State, settings: &Mutex<Settings>, item: Item, value: i64) -> Result<String, String> {
    let value = item.check(value)?;
    if item != Item::Limit {
        settings
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .set(item.key(), value)
            .map_err(|error| format!("{} not saved: {error}", item.key()))?;
    }
    let power = &mut state.power;
    match item {
        Item::Zero => power.calibration.zero_ua = value as i32,
        Item::Current => power.calibration.current_ppm = value,
        Item::Vbus => power.vbus_ppm = value,
        Item::Cell => power.cell_ppm = value,
        Item::Limit => power.limit_ma = Some(value),
    }
    Ok(match item {
        Item::Zero => format!("kept zero {value}uA"),
        Item::Limit => format!("limit {value}mA"),
        _ => format!("kept x{:.4}", value as f64 / PPM as f64),
    })
}

/// Re-zeroes from the INA226's recent readings (J1 empty for the last ~0.6 s).
///
/// Errors: no readings yet, a part still drawing, or NVS refused the write.
pub fn re_zero(state: &mut State, settings: &Mutex<Settings>) -> Result<String, String> {
    let mean = state.power.recent_mean_ua().ok_or("no INA226 reading yet")?;
    let offset = zero(mean)?;
    apply(state, settings, Item::Zero, offset.into())
}
