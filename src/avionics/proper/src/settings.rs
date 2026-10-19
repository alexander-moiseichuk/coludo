//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What proper keeps across a reset, in NVS (namespace `proper`, the one the bring-up check writes too):
//!
//! - `vbus_ppm`, `cell_ppm`: the dividers' trims, a meter's reading over the ADC's in ppm (`power trim`, P2; the
//!   bring-up check's one-liner until then); none kept is 1;
//! - `colour1` .. `colour9`: the cable's colour of each J1 wire (`cable colour wire=<n> name=<text>`).

use esp_idf_svc::nvs::{EspDefaultNvs, EspDefaultNvsPartition};
use proper_ui::wiring::Colours;

/// The namespace.
const NAMESPACE: &str = "proper";

/// A trim of 1, ppm.
const UNTRIMMED: i64 = 1_000_000;

/// A trim further than this from 1 is refused as a wrong probe point (doc/specs/proper.md `power trim`), ppm.
const MOST_TRIM: i64 = 50_000;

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

    /// A divider's trim (`vbus_ppm` or `cell_ppm`), ppm; 1 when none is kept, or one past 5 % (logged).
    pub fn trim(&self, key: &str) -> i64 {
        match self.nvs.get_i32(key).ok().flatten().map(i64::from) {
            None => UNTRIMMED,
            Some(trim) if (trim - UNTRIMMED).abs() <= MOST_TRIM => trim,
            Some(trim) => {
                log::warn!("settings :: {key} {trim} is past 5 %: ignored");
                UNTRIMMED
            }
        }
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
