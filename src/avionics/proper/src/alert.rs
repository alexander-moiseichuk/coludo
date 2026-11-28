//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The INA226's ALERT on MTMS (GPIO4, doc/specs/proper.md "Pins"): open-drain, pulled up by the C6, falling when the
//! part's current passes the limit the power thread arms. An interrupt counts each fall, so a trip shorter than the
//! power thread's look is still seen; the power thread compares the count and acts (crate::power).
//!
//! The handler is a plain counter in flash: its interrupt is not IRAM-safe, so IDF holds it off while the flash is
//! written (an NVS save), and it never touches anything but the atomic.

use core::ffi::c_void;
use std::sync::atomic::{AtomicU32, Ordering};

use esp_idf_svc::sys;

/// The ALERT's pad: MTMS.
const ALERT: i32 = 4;

/// The falls of the ALERT since boot.
static FALLS: AtomicU32 = AtomicU32::new(0);

/// The interrupt handler: one more fall.
unsafe extern "C" fn fell(_: *mut c_void) {
    FALLS.fetch_add(1, Ordering::Relaxed);
}

/// The ALERT pad as an input with its pull-up, counted on each fall.
///
/// Errors: the pad or the interrupt was refused.
pub fn install() -> anyhow::Result<()> {
    let config = sys::gpio_config_t {
        pin_bit_mask: 1 << ALERT,
        mode: sys::gpio_mode_t_GPIO_MODE_INPUT,
        pull_up_en: sys::gpio_pullup_t_GPIO_PULLUP_ENABLE,
        intr_type: sys::gpio_int_type_t_GPIO_INTR_NEGEDGE,
        ..Default::default()
    };
    // SAFETY: a filled config; the service and the handler live for the program, the handler touches only an atomic.
    unsafe {
        sys::esp!(sys::gpio_config(&config))?;
        match sys::gpio_install_isr_service(0) {
            sys::ESP_OK | sys::ESP_ERR_INVALID_STATE => {} // installed already: fine
            code => sys::esp!(code)?,
        }
        sys::esp!(sys::gpio_isr_handler_add(ALERT, Some(fell), core::ptr::null_mut()))?;
    }
    Ok(())
}

/// The falls counted so far.
pub fn falls() -> u32 {
    FALLS.load(Ordering::Relaxed)
}
