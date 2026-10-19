//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The six signal wires of J1 (doc/specs/proper.md "Pins"): D10, D9, D8, D7, D0 and D1 to wires 4 to 9. Between
//! actions, and at once after an ALERT, every wire floats: an input with no pull of the C6's (wires 4, 5 and 7 keep the
//! board's own pull-ups to 3V3). `gpio_reset_pin` is not used for it: it turns the pull-up on.

use std::sync::atomic::{AtomicU32, Ordering};

use esp_idf_svc::sys;

/// The releases since boot (a bus change, an ALERT): a bus's peripherals made before the last one are stale, their
/// pads floated under them (crate::test_bus makes its port again).
static RELEASES: AtomicU32 = AtomicU32::new(0);

/// The releases since boot.
pub fn releases() -> u32 {
    RELEASES.load(Ordering::Acquire)
}

/// Every wire floating at the pad now, counted as a release.
pub fn release() {
    if let Err(error) = float_all() {
        log::warn!("wires :: not floated: {error}");
    }
    RELEASES.fetch_add(1, Ordering::AcqRel);
}

/// Every wire floating and the pin layer told to tidy its peripherals: an ALERT, a bus change. An action running on
/// the test bus stops at its next transfer ([`crate::test_bus::TestBus::begin`]).
pub fn release_all() {
    release();
    crate::pins::request_release();
}

/// The wires' GPIOs, wire 4 first.
pub const GPIOS: [i32; 6] = [18, 20, 19, 17, 0, 1];

/// Every signal wire an input with no pull.
///
/// Errors: IDF refused the configuration.
pub fn float_all() -> anyhow::Result<()> {
    let config = sys::gpio_config_t {
        pin_bit_mask: GPIOS.iter().fold(0, |mask, gpio| mask | 1 << gpio),
        mode: sys::gpio_mode_t_GPIO_MODE_INPUT,
        pull_up_en: sys::gpio_pullup_t_GPIO_PULLUP_DISABLE,
        pull_down_en: sys::gpio_pulldown_t_GPIO_PULLDOWN_DISABLE,
        intr_type: sys::gpio_int_type_t_GPIO_INTR_DISABLE,
    };
    // SAFETY: a filled config for the test wires, which nothing else drives in this firmware.
    sys::esp!(unsafe { sys::gpio_config(&config) })?;
    Ok(())
}
