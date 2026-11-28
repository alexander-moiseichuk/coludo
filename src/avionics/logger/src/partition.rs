//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The `log` partition (partitions.csv: data, subtype 0x40, the flash after the app) as flash_ring's NOR
//! [`Flash`], through ESP-IDF's `esp_partition_*`. On the C6 a program or an erase stops the one core (the cache is
//! off while the flash works): crates/logger's pipeline erases ahead while the logger is still, and the sensors'
//! FIFOs cover the stalls.

use esp_idf_svc::sys::{
    EspError, esp, esp_partition_erase_range, esp_partition_find_first, esp_partition_read, esp_partition_subtype_t,
    esp_partition_t, esp_partition_type_t_ESP_PARTITION_TYPE_DATA, esp_partition_write,
};
use flash_ring::Flash;

/// The partition's label.
const LABEL: &core::ffi::CStr = c"log";

/// The partition's subtype (a custom data subtype).
const SUBTYPE: esp_partition_subtype_t = 0x40;

/// The `log` partition.
pub struct Partition {
    /// ESP-IDF's description of it, which lives as long as the program.
    raw: *const esp_partition_t,
}

// SAFETY: the partition table entry is static and ESP-IDF's partition calls are thread-safe; one Partition is
// handed to the logger's mutex and used under it.
unsafe impl Send for Partition {}

impl Partition {
    /// The `log` partition, found in the table on the flash.
    ///
    /// Errors: the table holds none (a board flashed without this firmware's partitions.csv).
    pub fn find() -> anyhow::Result<Partition> {
        // SAFETY: a plain lookup in the partition table with a static NUL-terminated label.
        let raw =
            unsafe { esp_partition_find_first(esp_partition_type_t_ESP_PARTITION_TYPE_DATA, SUBTYPE, LABEL.as_ptr()) };
        anyhow::ensure!(
            !raw.is_null(),
            "no `log` partition: flash with logger/flash.sh, which writes its table"
        );
        Ok(Partition { raw })
    }

    /// Its offset on the flash, bytes.
    pub fn address(&self) -> u32 {
        // SAFETY: a live, static partition entry.
        unsafe { (*self.raw).address }
    }
}

impl Flash for Partition {
    type Error = EspError;

    fn read(&self, offset: u32, buffer: &mut [u8]) -> Result<(), EspError> {
        // SAFETY: a live partition, a buffer of `buffer.len()` bytes; ESP-IDF checks the range.
        esp!(unsafe { esp_partition_read(self.raw, offset as usize, buffer.as_mut_ptr().cast(), buffer.len()) })
    }

    fn program(&mut self, offset: u32, data: &[u8]) -> Result<(), EspError> {
        // SAFETY: as read; NOR programs only clear bits, which the store never asks otherwise.
        esp!(unsafe { esp_partition_write(self.raw, offset as usize, data.as_ptr().cast(), data.len()) })
    }

    fn erase_sector(&mut self, offset: u32) -> Result<(), EspError> {
        // SAFETY: one 4 KiB sector of a live partition.
        esp!(unsafe { esp_partition_erase_range(self.raw, offset as usize, flash_ring::BLOCK_BYTES as usize) })
    }

    fn size(&self) -> u32 {
        // SAFETY: a live, static partition entry.
        unsafe { (*self.raw).size }
    }
}
