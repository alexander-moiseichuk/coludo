//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The board's side of the suite: the facts of the build and the chip (`meta`), the RAM the memory cases get in each
//! kind the chip has (internal SRAM, and PSRAM where the variant configures it, capped by COLUDO_BENCH_PSRAM_MB at
//! build time when set), and the die's temperature at the start and the end of the performance stage.

use std::ffi::CStr;

use coludo_bench::{Clock, Report, SUITE_VERSION, memory};
use esp_idf_svc::hal::temp_sensor::{TempSensor, TempSensorConfig, TempSensorDriver};
use esp_idf_svc::sys;

/// The facts of the build and the chip.
pub fn meta(report: &mut Report) {
    report.meta("suite", SUITE_VERSION);
    report.meta("platform", env!("BENCH_VARIANT"));
    report.meta("mcu", env!("BENCH_MCU"));
    report.meta("commit", env!("BENCH_COMMIT"));
    report.meta("rustc", env!("BENCH_RUSTC"));
    report.meta("target_features", env!("BENCH_TARGET_FEATURES"));
    // SAFETY: IDF's static version string.
    let idf = unsafe { CStr::from_ptr(sys::esp_get_idf_version()) };
    report.meta("idf", &idf.to_string_lossy());
    // SAFETY: a plain query into a zeroed struct of plain integers.
    let info = unsafe {
        let mut info: sys::esp_chip_info_t = core::mem::zeroed();
        sys::esp_chip_info(&mut info);
        info
    };
    report.meta("chip_model", &info.model.to_string());
    report.meta(
        "chip_revision",
        &format!("v{}.{}", info.revision / 100, info.revision % 100),
    );
    report.meta("cores", &info.cores.to_string());
    report.meta("chip_features", &format!("0x{:08x}", info.features));
    report.meta("cpu_mhz_configured", &sys::CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ.to_string());
    // the base MAC, six bytes on every chip: esp_efuse_mac_get_default writes an EUI-64 (eight bytes) on a chip with
    // IEEE 802.15.4 (the C5, the C6, the S31), so the C5's and C6's runs before 2026-11-14 report its first six as `mac`
    let mut mac = [0u8; 6];
    // SAFETY: ESP_MAC_BASE writes six bytes into `mac`.
    if unsafe { sys::esp_read_mac(mac.as_mut_ptr(), sys::esp_mac_type_t_ESP_MAC_BASE) } == sys::ESP_OK {
        let text: Vec<String> = mac.iter().map(|byte| format!("{byte:02x}")).collect();
        report.meta("mac", &text.join(":"));
    }
}

/// A 64-byte-aligned, zeroed block of one kind of RAM, freed on drop.
struct Region {
    /// The block.
    pointer: *mut u32,
    /// Its length in 32-bit words.
    words: usize,
}

impl Region {
    /// `bytes` of `capabilities` memory; None when there is no such block (or under 4 KB).
    fn new(bytes: usize, capabilities: u32) -> Option<Region> {
        if bytes < 4 << 10 {
            return None;
        }
        // SAFETY: a plain allocation, null checked.
        let pointer = unsafe { sys::heap_caps_aligned_calloc(64, 1, bytes, capabilities) } as *mut u32;
        (!pointer.is_null()).then_some(Region {
            pointer,
            words: bytes / 4,
        })
    }

    /// The block as words.
    fn words(&mut self) -> &mut [u32] {
        // SAFETY: the allocation is live, zeroed, aligned and `words` long, and only this borrow reaches it.
        unsafe { core::slice::from_raw_parts_mut(self.pointer, self.words) }
    }
}

impl Drop for Region {
    fn drop(&mut self) {
        // SAFETY: allocated by heap_caps_aligned_calloc, freed once.
        unsafe { sys::heap_caps_free(self.pointer.cast()) };
    }
}

/// The largest free block of `capabilities` memory, bytes.
fn largest(capabilities: u32) -> usize {
    // SAFETY: a plain heap query.
    unsafe { sys::heap_caps_get_largest_free_block(capabilities) }
}

/// The memory group over internal SRAM (up to 256 KB, 64 KB left free) and PSRAM (all but 1 MB of its largest block,
/// or the build's cap).
pub fn memories<C: Clock>(clock: &C, report: &mut Report) {
    let internal = sys::MALLOC_CAP_INTERNAL | sys::MALLOC_CAP_8BIT;
    // SAFETY: plain heap queries.
    let (total, free) = unsafe {
        (
            sys::heap_caps_get_total_size(internal),
            sys::heap_caps_get_free_size(internal),
        )
    };
    report.value("memory", "internal_heap_total", total as f64 / 1024.0, "KB");
    report.value("memory", "internal_heap_free", free as f64 / 1024.0, "KB");
    let bytes = largest(internal).saturating_sub(64 << 10).min(256 << 10) & !63;
    match Region::new(bytes, internal) {
        Some(mut region) => memory::run(clock, report, "internal", region.words()),
        None => report.note("memory: no internal block to measure"),
    }
    #[cfg(esp_idf_spiram)]
    {
        let psram = sys::MALLOC_CAP_SPIRAM | sys::MALLOC_CAP_8BIT;
        let cap_mb: usize = env!("BENCH_PSRAM_MB").parse().unwrap_or(0);
        let cap = if cap_mb == 0 { usize::MAX } else { cap_mb << 20 };
        let bytes = largest(psram).saturating_sub(1 << 20).min(cap) & !63;
        match Region::new(bytes, psram) {
            Some(mut region) => memory::run(clock, report, "psram", region.words()),
            None => report.note("memory: no PSRAM block to measure"),
        }
    }
}

/// The die's temperature sensor, started.
pub struct Thermometer(TempSensorDriver<'static>);

impl Thermometer {
    /// The sensor of `peripheral`, in its 20..100 °C band (a running board sits in it); None when it does not start.
    pub fn start(peripheral: TempSensor<'static>) -> Option<Thermometer> {
        let mut config = TempSensorConfig::new();
        config.range_min = 20;
        config.range_max = 100;
        let mut driver = TempSensorDriver::new(&config, peripheral).ok()?;
        driver.enable().ok()?;
        Some(Thermometer(driver))
    }

    /// The die in °C, None when the read fails.
    pub fn celsius(&self) -> Option<f32> {
        self.0.get_celsius().ok()
    }
}

/// `thermal;die_<when>` in °C, NaN without a thermometer.
pub fn die(report: &mut Report, thermometer: Option<&Thermometer>, when: &str) {
    let celsius = thermometer.and_then(Thermometer::celsius).map_or(f64::NAN, f64::from);
    report.value("thermal", &format!("die_{when}"), celsius, "C");
}

/// The internal heap left at the end of the run, and its low-water mark: how near a small part came to running out
/// (the C6's 512 KB holds the flight cases' config and the flash case's buffers at once).
pub fn heap_left(report: &mut Report) {
    let internal = sys::MALLOC_CAP_INTERNAL | sys::MALLOC_CAP_8BIT;
    // SAFETY: plain heap queries.
    let (free, lowest) = unsafe {
        (
            sys::heap_caps_get_free_size(internal),
            sys::heap_caps_get_minimum_free_size(internal),
        )
    };
    report.value("memory", "internal_heap_free_end", free as f64 / 1024.0, "KB");
    report.value("memory", "internal_heap_lowest", lowest as f64 / 1024.0, "KB");
}
