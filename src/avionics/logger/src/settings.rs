//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What the logger keeps across a reset, in NVS (namespace `logger`), as the old logger kept its boot number in NVS
//! and its flights in `flights.txt`:
//!
//! - `boot`: the boot number, +1 every boot (each sector's header names it);
//! - `flights`: the protected flights, (boot, first sequence) as two little-endian u32 each;
//! - `beacon`: 1 after a completed flight: a boot after a software reset beacons and records nothing until BOOT, a
//!   power-up clears it and records (main.rs);
//! - `summary`: the flight's page (crates/logger `Summary::to_bytes`), so the beacon's page outlives a reset.

use esp_idf_svc::nvs::{EspDefaultNvs, EspDefaultNvsPartition};
use logger::position::{SUMMARY_BYTES, Summary};
use logger::store::Flight;

/// The namespace.
const NAMESPACE: &str = "logger";

/// The most flights kept: far more than the flash holds.
const MAXIMUM_FLIGHTS: usize = 32;

/// The logger's NVS.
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

    /// The next boot number, saved: one past the last.
    pub fn next_boot(&self) -> u32 {
        let boot = self.nvs.get_u32("boot").ok().flatten().unwrap_or(0).wrapping_add(1);
        if let Err(error) = self.nvs.set_u32("boot", boot) {
            log::warn!("settings :: the boot number not saved: {error}");
        }
        boot
    }

    /// The protected flights.
    pub fn flights(&self) -> Vec<Flight> {
        let mut buffer = [0u8; 8 * MAXIMUM_FLIGHTS];
        let Ok(Some(bytes)) = self.nvs.get_blob("flights", &mut buffer) else {
            return Vec::new();
        };
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|pair| Flight {
                boot: u32::from_le_bytes([pair[0], pair[1], pair[2], pair[3]]),
                first_sequence: u32::from_le_bytes([pair[4], pair[5], pair[6], pair[7]]),
            })
            .collect()
    }

    /// `flights` saved (the newest [`MAXIMUM_FLIGHTS`]).
    pub fn set_flights(&self, flights: &[Flight]) {
        let kept = &flights[flights.len().saturating_sub(MAXIMUM_FLIGHTS)..];
        let bytes: Vec<u8> = kept
            .iter()
            .flat_map(|flight| {
                let mut pair = [0u8; 8];
                pair[..4].copy_from_slice(&flight.boot.to_le_bytes());
                pair[4..].copy_from_slice(&flight.first_sequence.to_le_bytes());
                pair
            })
            .collect();
        if let Err(error) = self.nvs.set_blob("flights", &bytes) {
            log::warn!("settings :: the flights not saved: {error}");
        }
    }

    /// Whether the last flight completed and nobody pressed BOOT since: this boot beacons.
    pub fn beacon(&self) -> bool {
        self.nvs.get_u8("beacon").ok().flatten() == Some(1)
    }

    /// The beacon flag set or cleared.
    pub fn set_beacon(&self, on: bool) {
        if let Err(error) = self.nvs.set_u8("beacon", u8::from(on)) {
            log::warn!("settings :: the beacon flag not saved: {error}");
        }
    }

    /// The last flight's page.
    pub fn summary(&self) -> Option<Summary> {
        let mut buffer = [0u8; SUMMARY_BYTES];
        let bytes = self.nvs.get_blob("summary", &mut buffer).ok().flatten()?;
        Summary::from_bytes(bytes)
    }

    /// The flight's page saved.
    pub fn set_summary(&self, summary: &Summary) {
        if let Err(error) = self.nvs.set_blob("summary", &summary.to_bytes()) {
            log::warn!("settings :: the summary not saved: {error}");
        }
    }

    /// The flights, the beacon flag and the summary forgotten (the console's `clean confirm`).
    pub fn clean(&self) {
        for key in ["flights", "beacon", "summary"] {
            let _ = self.nvs.remove(key);
        }
    }
}
