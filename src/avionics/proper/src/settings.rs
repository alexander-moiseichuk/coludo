//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What proper keeps across a reset, in NVS (namespace `proper`, the one the bring-up check writes too):
//!
//! - `vbus_ppm`, `cell_ppm`: the dividers' trims, a meter's reading over the ADC's in ppm (`power trim vbus_mv=`,
//!   `cell_mv=`; the bring-up check writes the same keys); none kept is 1;
//! - `current_ppm`: the INA226's current trim from a measured load (`power trim ohms=`); `zero_ua`: its own reading
//!   with J1 empty (`power zero`);
//! - `colour1` .. `colour9`: the cable's colour of each J1 wire (`cable colour wire=<n> name=<text>`).

use esp_idf_svc::nvs::{EspDefaultNvs, EspDefaultNvsPartition};
use proper_ui::wiring::Colours;

/// The namespace.
const NAMESPACE: &str = "proper";

/// A trim of 1, ppm.
const UNTRIMMED: i64 = 1_000_000;

/// The longest colour name kept, bytes (NVS reads it into a buffer one longer).
pub const MOST_COLOUR: usize = 15;

/// proper's NVS.
pub struct Settings {
    /// The namespace's handle.
    nvs: EspDefaultNvs,
}

impl Settings {
    /// The namespace opened on the default NVS partition.
    ///
    /// Errors: NVS would not open.
    pub fn open(partition: EspDefaultNvsPartition) -> anyhow::Result<Settings> {
        Ok(Settings {
            nvs: EspDefaultNvs::new(partition, NAMESPACE, true)?,
        })
    }

    /// A trim (`vbus_ppm`, `cell_ppm`, `current_ppm`), ppm; 1 when none is kept, or one further than `most` from 1
    /// (logged: a corrupt key, never a reading).
    pub fn trim(&self, key: &str, most: i64) -> i64 {
        match self.nvs.get_i32(key).ok().flatten().map(i64::from) {
            None => UNTRIMMED,
            Some(trim) if (trim - UNTRIMMED).abs() <= most => trim,
            Some(trim) => {
                log::warn!("settings :: {key} {trim} is past its bound: ignored");
                UNTRIMMED
            }
        }
    }

    /// The INA226's zero, uA (0 when none is kept).
    pub fn zero_ua(&self) -> i32 {
        self.nvs.get_i32("zero_ua").ok().flatten().unwrap_or(0)
    }

    /// An integer saved (a trim, the zero).
    ///
    /// Errors: NVS refused the write.
    pub fn set(&self, key: &str, value: i64) -> anyhow::Result<()> {
        self.nvs.set_i32(key, i32::try_from(value)?)?;
        Ok(())
    }

    /// The cable's colours.
    pub fn colours(&self) -> Colours {
        let mut colours = Colours::default();
        let mut buffer = [0u8; MOST_COLOUR + 1];
        for wire in 1..=9 {
            if let Ok(Some(name)) = self.nvs.get_str(&format!("colour{wire}"), &mut buffer) {
                colours.set(wire, name);
            }
        }
        colours
    }

    /// Wire `wire`'s colour saved.
    ///
    /// Errors: NVS refused the write.
    pub fn set_colour(&self, wire: u8, name: &str) -> anyhow::Result<()> {
        self.nvs.set_str(&format!("colour{wire}"), name)?;
        Ok(())
    }
}
