//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The controls (doc/specs/proper.md "Pins"): the KY-040 on D3 (CLK, GPIO21), D4 (DT, GPIO22) and D5 (SW, GPIO23),
//! and the XIAO's BOOT button (GPIO9) as the fallback. The C6's pulse counter decodes the quadrature in hardware,
//! every edge of both lines (4 counts a click), so a fast turn loses no step and costs no CPU; crates/proper_ui turns
//! the count and the buttons' levels into the menu's events.
//!
//! The count's direction is the bring-up check's: CLK falling while DT is high is a turn right, counted up.

use esp_idf_svc::sys;
use proper_ui::input::{Button, Clicks, Event, boot_event, encoder_event};

/// The encoder's CLK (A).
const CLK: i32 = 21;

/// The encoder's DT (B).
const DT: i32 = 22;

/// The encoder's push (SW), low when pressed.
const SW: i32 = 23;

/// The XIAO's BOOT button, low when pressed.
const BOOT: i32 = 9;

/// The pulse counter's limits: it counts within them, and the driver carries the overflow (accum_count).
const LIMIT: i32 = 4000;

/// A pulse narrower than this is contact bounce, ns.
const GLITCH_NS: u32 = 1000;

/// The encoder and the buttons.
pub struct Controls {
    /// The pulse counter's unit.
    unit: sys::pcnt_unit_handle_t,
    /// The clicks, from the count.
    clicks: Clicks,
    /// The encoder's push.
    push: Button,
    /// BOOT.
    boot: Button,
}

// SAFETY: the unit's handle is IDF's, usable from any task; the UI loop alone polls it.
unsafe impl Send for Controls {}

/// IDF's answer as a Result.
fn check(code: sys::esp_err_t) -> Result<(), sys::EspError> {
    sys::esp!(code)
}

impl Controls {
    /// The pulse counter set up on CLK and DT, the two buttons as inputs with their pull-ups.
    ///
    /// Errors: the counter or a pin was refused.
    pub fn new() -> anyhow::Result<Controls> {
        let mut unit_config = sys::pcnt_unit_config_t {
            low_limit: -LIMIT,
            high_limit: LIMIT,
            ..Default::default()
        };
        unit_config.flags.set_accum_count(1);
        let mut unit: sys::pcnt_unit_handle_t = core::ptr::null_mut();
        // SAFETY (the block): filled configs and live outputs; the unit and its channels live for the program.
        unsafe {
            check(sys::pcnt_new_unit(&unit_config, &mut unit))?;
            let filter = sys::pcnt_glitch_filter_config_t {
                max_glitch_ns: GLITCH_NS,
            };
            check(sys::pcnt_unit_set_glitch_filter(unit, &filter))?;
            // CLK's edges, DT's level: CLK falling with DT high counts up (right)
            let mut clk = core::ptr::null_mut();
            let clk_config = sys::pcnt_chan_config_t {
                edge_gpio_num: CLK,
                level_gpio_num: DT,
                ..Default::default()
            };
            check(sys::pcnt_new_channel(unit, &clk_config, &mut clk))?;
            check(sys::pcnt_channel_set_edge_action(
                clk,
                sys::pcnt_channel_edge_action_t_PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                sys::pcnt_channel_edge_action_t_PCNT_CHANNEL_EDGE_ACTION_INCREASE,
            ))?;
            check(sys::pcnt_channel_set_level_action(
                clk,
                sys::pcnt_channel_level_action_t_PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                sys::pcnt_channel_level_action_t_PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
            ))?;
            // DT's edges, CLK's level: the other half of the quadrature
            let mut dt = core::ptr::null_mut();
            let dt_config = sys::pcnt_chan_config_t {
                edge_gpio_num: DT,
                level_gpio_num: CLK,
                ..Default::default()
            };
            check(sys::pcnt_new_channel(unit, &dt_config, &mut dt))?;
            check(sys::pcnt_channel_set_edge_action(
                dt,
                sys::pcnt_channel_edge_action_t_PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                sys::pcnt_channel_edge_action_t_PCNT_CHANNEL_EDGE_ACTION_DECREASE,
            ))?;
            check(sys::pcnt_channel_set_level_action(
                dt,
                sys::pcnt_channel_level_action_t_PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                sys::pcnt_channel_level_action_t_PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
            ))?;
            // the limits as watch points: the driver adds the overflow to the count there
            check(sys::pcnt_unit_add_watch_point(unit, LIMIT))?;
            check(sys::pcnt_unit_add_watch_point(unit, -LIMIT))?;
            check(sys::pcnt_unit_enable(unit))?;
            check(sys::pcnt_unit_clear_count(unit))?;
            check(sys::pcnt_unit_start(unit))?;
            let buttons = sys::gpio_config_t {
                pin_bit_mask: (1 << SW) | (1 << BOOT),
                mode: sys::gpio_mode_t_GPIO_MODE_INPUT,
                pull_up_en: sys::gpio_pullup_t_GPIO_PULLUP_ENABLE,
                ..Default::default()
            };
            check(sys::gpio_config(&buttons))?;
        }
        Ok(Controls {
            unit,
            clicks: Clicks::new(0),
            push: Button::new(),
            boot: Button::new(),
        })
    }

    /// The events since the last poll, at `now_ms`, appended to `events`.
    pub fn poll(&mut self, now_ms: u32, events: &mut Vec<Event>) {
        let mut count = 0;
        // SAFETY: the program's unit and a live output.
        if unsafe { sys::pcnt_unit_get_count(self.unit, &mut count) } == sys::ESP_OK {
            // SAFETY: plain level reads of input pins.
            let resting = unsafe { sys::gpio_get_level(CLK) == 1 && sys::gpio_get_level(DT) == 1 };
            let clicks = self.clicks.turned(count, resting);
            let event = if clicks > 0 { Event::Next } else { Event::Previous };
            events.extend(core::iter::repeat_n(event, clicks.unsigned_abs() as usize));
        }
        // SAFETY: plain level reads of input pins.
        let (pushed, booted) = unsafe { (sys::gpio_get_level(SW) == 0, sys::gpio_get_level(BOOT) == 0) };
        if let Some(press) = self.push.update(pushed, now_ms) {
            events.push(encoder_event(press));
        }
        if let Some(press) = self.boot.update(booted, now_ms) {
            events.push(boot_event(press));
        }
    }
}
