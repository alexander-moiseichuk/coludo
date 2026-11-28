//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper, the part prober and tuner (doc/specs/proper.md), on a Seeed XIAO ESP32-C6: the display and the encoder
//! menu, the wiring checklist proven by the part's current, the cable's colours, the power meter and its ALERT, and
//! the GCL console over USB, the pin layer on the test wires, and the I2C probe (milestones P1..P4). What the menu, the checklist, the meter and the screen do is
//! crates/proper_ui's, tested on the host; this binary moves the hardware's numbers in and the frame out.
//!
//! Four threads share crate::state:
//! - the UI loop (this, the main task, under the task watchdog), every 10 ms: the encoder's clicks and the buttons
//!   into the menu (crate::controls); every 200 ms, and after an event, the screen composed and sent as far as it
//!   changed;
//! - the power thread (crate::power), every 9 ms: the INA226, the senses, the meter, the ALERT;
//! - the console (crate::console): one command a line;
//! - the runner (crate::runner): the menu's actions, one at a time.
//!
//! At boot every test wire floats (crate::wires): nothing drives the part until an action does.

mod alert;
mod calibration;
mod commands;
mod console;
mod controls;
mod field_log;
mod i2c_commands;
mod instrument;
mod pin_commands;
mod pins;
mod power;
mod runner;
mod sd_card;
mod senses;
mod servo_commands;
mod settings;
mod spi_commands;
mod state;
mod test_bus;
mod uart_commands;
mod wires;

use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys;
use proper_ui::menu::{Action, LIVE_TRACE_LINES, Menu, Page, TRACE_LINES, status_line};
use proper_ui::power::{CURRENT_TRIM_MOST, Calibration, VOLTAGE_TRIM_MOST, page_lines};
use proper_ui::screen::{ADDRESS, LINES, Screen, Sh1107};
use proper_ui::settings::Request;

use crate::controls::Controls;
use crate::instrument::{Device, Instrument};
use crate::pins::Pins;
use crate::senses::Senses;
use crate::settings::Settings;
use crate::state::{Power, Shared, State, lock};
use crate::test_bus::TestBus;

/// The UI loop's period.
const TICK: Duration = Duration::from_millis(10);

/// The screen is composed at least this often, ms (the status line's 5 Hz).
const REFRESH_MS: u32 = 200;

/// A missing display is set up again this often, ms.
const RETRY_MS: u32 = 1000;

/// The yellow LED (active low): off while no test runs.
const LED: i32 = 15;

/// The body's first line on the screen: under the status line and the title.
const BODY_TOP: usize = 2;

/// The MCU clock, ms (wrapping).
pub(crate) fn now_ms() -> u32 {
    // SAFETY: a plain read of IDF's microsecond timer.
    (unsafe { sys::esp_timer_get_time() } / 1000) as u32
}

/// Why the chip last reset, in IDF's words: a brown-out is a part's inrush pulling the 3.3 V down.
pub(crate) fn reset_reason() -> &'static str {
    // SAFETY: a plain read of the reset cause IDF latched at boot.
    match unsafe { sys::esp_reset_reason() } {
        sys::esp_reset_reason_t_ESP_RST_POWERON => "poweron",
        sys::esp_reset_reason_t_ESP_RST_EXT => "external",
        sys::esp_reset_reason_t_ESP_RST_SW => "software",
        sys::esp_reset_reason_t_ESP_RST_PANIC => "panic",
        sys::esp_reset_reason_t_ESP_RST_INT_WDT => "interrupt_watchdog",
        sys::esp_reset_reason_t_ESP_RST_TASK_WDT => "task_watchdog",
        sys::esp_reset_reason_t_ESP_RST_WDT => "watchdog",
        sys::esp_reset_reason_t_ESP_RST_BROWNOUT => "brownout",
        sys::esp_reset_reason_t_ESP_RST_USB => "usb",
        sys::esp_reset_reason_t_ESP_RST_JTAG => "jtag",
        sys::esp_reset_reason_t_ESP_RST_PWR_GLITCH => "power_glitch",
        sys::esp_reset_reason_t_ESP_RST_CPU_LOCKUP => "cpu_lockup",
        _ => "unknown",
    }
}

/// Whether `deadline` has come at `now` (both wrapping ms).
fn due(now: u32, deadline: u32) -> bool {
    now.wrapping_sub(deadline) as i32 >= 0
}

/// The screen's text for the state: what the display draws, and what `ui` prints.
pub(crate) struct Text {
    /// The status line on top.
    pub status: String,
    /// The page's title.
    pub title: String,
    /// The page's body lines (the power page's first [`TRACE_LINES`] are the trace's, blank here).
    pub body: Vec<String>,
    /// The body line shown selected, if any.
    pub selected: Option<usize>,
    /// What a turn, a push and a hold do: the bottom line.
    pub hints: &'static str,
}

/// The screen's text for the state: the status line, the page's title and body, the hints.
pub(crate) fn screen_text(state: &State) -> Text {
    let power = &state.power;
    let bus = state.menu.bus();
    let cell = if power.on_usb() { None } else { power.cell_mv() };
    let figures = if state.menu.page() == Page::Power {
        page_lines(&power.meter, power.part_mv(bus), power.limit_ma(bus), power.alerts)
    } else {
        Vec::new()
    };
    let (title, body, selected) = state.menu.body(&state.colours, &figures);
    Text {
        status: status_line(bus, power.part_ua(), power.part_mv(bus), cell),
        title,
        body,
        selected,
        hints: state.menu.hints(),
    }
}

/// The screen for the state: its text ([`screen_text`]), the power page's trace over its blank lines.
fn compose(screen: &mut Screen, state: &State) {
    screen.clear();
    let text = screen_text(state);
    screen.line(0, &text.status);
    screen.line(1, &text.title);
    for (index, line) in text.body.iter().enumerate() {
        if text.selected == Some(index) {
            screen.highlight(BODY_TOP + index, line);
        } else {
            screen.line(BODY_TOP + index, line);
        }
    }
    if state.menu.page() == Page::Power {
        screen.bars(BODY_TOP, TRACE_LINES, state.power.meter.trace().columns());
    }
    if let Some(trace) = state.menu.live_trace() {
        screen.bars_to(BODY_TOP, LIVE_TRACE_LINES, trace, proper_ui::validate::TRACE_FULL);
    }
    screen.line(LINES - 1, text.hints);
}

/// The display: its device and panel, set up again while it does not answer.
struct Display {
    /// Its instrument-bus device.
    device: Device,
    /// The panel's state.
    panel: Sh1107,
    /// Whether it answered its set-up.
    ready: bool,
}

impl Display {
    /// Sets the panel up when it is not; logs a failure.
    fn set_up(&mut self) {
        if self.ready {
            return;
        }
        match self.panel.setup(&mut self.device) {
            Ok(()) => self.ready = true,
            Err(error) => log::warn!("display :: no answer at 0x3C: {error}"),
        }
    }
}

fn main() -> anyhow::Result<()> {
    sys::link_patches();
    console::install()?;
    esp_idf_svc::log::EspLogger::initialize_default();
    // IDF's i2c_master warns at every bus made with its internal pull-ups off, which the test port always is (the
    // board's 2.2 kOhm carry the lines): a reminder, not a finding; its errors still show
    // SAFETY: a static NUL-terminated tag.
    unsafe { sys::esp_log_level_set(c"i2c.master".as_ptr(), sys::esp_log_level_t_ESP_LOG_ERROR) };
    // an SD card's init asks for the SDIO commands first (CMD52, CMD5) and logs each "not supported" an SD card answers
    // SAFETY: a static NUL-terminated tag.
    unsafe { sys::esp_log_level_set(c"sdspi_transaction".as_ptr(), sys::esp_log_level_t_ESP_LOG_WARN) };
    wires::float_all()?;
    // SAFETY: the LED's pin, output and high (off); nothing else drives it.
    unsafe {
        sys::esp!(sys::gpio_set_direction(LED, sys::gpio_mode_t_GPIO_MODE_OUTPUT))?;
        sys::esp!(sys::gpio_set_level(LED, 1))?;
    }
    let settings = Settings::open(EspDefaultNvsPartition::take()?)?;
    let calibration = Calibration {
        zero_ua: settings.zero_ua(),
        current_ppm: settings.trim("current_ppm", CURRENT_TRIM_MOST),
    };
    let power = Power::new(
        calibration,
        settings.trim("vbus_ppm", VOLTAGE_TRIM_MOST),
        settings.trim("cell_ppm", VOLTAGE_TRIM_MOST),
    );
    let shared: Shared = Arc::new(Mutex::new(State {
        menu: Menu::new(),
        colours: settings.colours(),
        power,
        wired_bus: proper_ui::wiring::Bus::ALL[0],
    }));
    let instrument = Instrument::create()?;
    let mut display = Display {
        device: instrument.device(ADDRESS)?,
        panel: Sh1107::new(),
        ready: false,
    };
    display.set_up();
    let mut controls = Controls::new()?;
    alert::install()?;
    let senses = Arc::new(Mutex::new(Senses::new()?));
    power::spawn(
        instrument.device(drivers::ina226::ADDRESS)?,
        senses.clone(),
        shared.clone(),
    )?;
    let settings = Arc::new(Mutex::new(settings));
    commands::register(&shared, &settings);
    let pins = Arc::new(Mutex::new(Pins::new()));
    pin_commands::register(&shared, &pins, &senses);
    servo_commands::register(&shared, &pins);
    let test_bus = Arc::new(Mutex::new(TestBus::new()));
    i2c_commands::register(&shared, &test_bus);
    spi_commands::register(&shared, &test_bus);
    uart_commands::register(&shared, &test_bus);
    let log = std::sync::Arc::new(std::sync::Mutex::new(match field_log::FieldLog::open() {
        Ok(log) => Some(log),
        Err(why) => {
            log::warn!("proper :: no field log: {why}");
            None
        }
    }));
    field_log::register(&log);
    let runner = runner::spawn(shared.clone(), test_bus, log)?;
    console::spawn()?;
    log::info!(
        "proper :: up after a {} reset: display {}, zero {} uA, current trim x{:.4}",
        reset_reason(),
        if display.ready { "ok" } else { "missing" },
        calibration.zero_ua,
        calibration.current_ppm as f64 / 1e6
    );
    // SAFETY: the running task subscribes itself to the task watchdog.
    sys::esp!(unsafe { sys::esp_task_wdt_add(std::ptr::null_mut()) })?;
    run(&shared, &settings, &runner, &mut display, &mut controls)
}

/// The settings page's request carried out, its answer shown on the page.
fn answer_request(state: &mut State, settings: &Mutex<Settings>) {
    let Some(request) = state.menu.take_request() else {
        return;
    };
    let answer = match request {
        Request::Zero => calibration::re_zero(state, settings),
        Request::Set(item, value) => calibration::apply(state, settings, item, value),
    };
    let text = answer.unwrap_or_else(|why| why.chars().take(proper_ui::screen::COLUMNS).collect());
    state.menu.notice(text);
}

/// The UI loop, forever.
fn run(
    shared: &Shared,
    settings: &Mutex<Settings>,
    runner: &Sender<Action>,
    display: &mut Display,
    controls: &mut Controls,
) -> ! {
    let mut screen = Screen::new();
    let mut events = Vec::new();
    let (mut next_refresh, mut next_retry) = (now_ms(), now_ms());
    loop {
        let now = now_ms();
        events.clear();
        controls.poll(now, &mut events);
        if due(now, next_retry) {
            next_retry = now.wrapping_add(RETRY_MS);
            display.set_up();
        }
        let refresh = due(now, next_refresh);
        if refresh || !events.is_empty() {
            next_refresh = now.wrapping_add(REFRESH_MS);
            let mut state = lock(shared);
            let values = calibration::values(&state);
            state.menu.update(values);
            for event in &events {
                state.menu.handle(*event);
            }
            answer_request(&mut state, settings);
            // a bus change by the knob lets go of the old bus's wires, as an ALERT does (the console's own changes did)
            state.settle_bus();
            let action = state.menu.take_action();
            compose(&mut screen, &state);
            drop(state);
            if let Some(action) = action
                && runner.send(action).is_err()
            {
                log::warn!("runner :: gone: {action:?} not run");
            }
        }
        if (refresh || !events.is_empty())
            && display.ready
            && let Err(error) = display.panel.flush(&mut display.device, &screen)
        {
            log::warn!("display :: flush failed: {error}");
            display.ready = false;
        }
        // SAFETY: the running task is subscribed (main).
        unsafe { sys::esp_task_wdt_reset() };
        std::thread::sleep(TICK);
    }
}
