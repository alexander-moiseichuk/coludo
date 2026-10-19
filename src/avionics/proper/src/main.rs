//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper, the part prober and tuner (doc/specs/proper.md), on a Seeed XIAO ESP32-C6. Milestone P1, the skeleton:
//! the display and the encoder menu, the wiring checklist proven by the INA226, the cable's colours, and the GCL
//! console over USB. What the menu, the checklist and the screen do is crates/proper_ui's, tested on the host; this
//! binary moves the hardware's numbers in and the frame out.
//!
//! The UI loop (this, the main task, under the task watchdog) runs every 10 ms: the encoder's clicks and the buttons
//! into the menu (crate::controls); every 200 ms the part's current and the 3.3 V from the INA226, which prove the
//! checklist's ground and supply; every second the two senses (crate::senses: the USB 5 V, the cell). The screen is
//! composed after a reading or an event and sent as far as it changed. The console (crate::console) runs on its own
//! thread and shares the menu and the readings through crate::state.

mod commands;
mod console;
mod controls;
mod instrument;
mod senses;
mod settings;
mod state;

use std::sync::{Arc, Mutex};
use std::time::Duration;

use drivers::device::Device;
use drivers::ina226::{self, Ina226};
use esp_idf_svc::hal::delay::Delay;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys;
use proper_ui::menu::{Menu, status_line};
use proper_ui::screen::{LINES, Screen, Sh1107};

use crate::controls::Controls;
use crate::instrument::Instrument;
use crate::senses::Senses;
use crate::settings::Settings;
use crate::state::{Readings, Shared, State, lock};

/// The UI loop's period.
const TICK: Duration = Duration::from_millis(10);

/// How often the INA226 is read, ms (the status line's 5 Hz).
const POWER_MS: u32 = 200;

/// How often the senses are read, and a missing display or INA226 is set up again, ms.
const SLOW_MS: u32 = 1000;

/// The yellow LED (active low): off while no test runs.
const LED: i32 = 15;

/// The INA226 as proper fits it: R100 in the part's GND return, 819 mA full scale (25 uA steps), no ALERT armed
/// until P2.
const POWER: ina226::Settings = ina226::Settings {
    address: ina226::ADDRESS,
    period_ms: POWER_MS,
    shunt_mohms: 100,
    max_current_ma: 819,
    scaling_is_integer: true,
    alert_ma: None,
};

/// The MCU clock, ms (wrapping).
fn now_ms() -> u32 {
    // SAFETY: a plain read of IDF's microsecond timer.
    (unsafe { sys::esp_timer_get_time() } / 1000) as u32
}

/// Whether `deadline` has come at `now` (both wrapping ms).
fn due(now: u32, deadline: u32) -> bool {
    now.wrapping_sub(deadline) as i32 >= 0
}

/// The INA226's reading: the part's current (uA) and the 3.3 V (mV); None for each that failed.
fn read_power(power: &Ina226, bus: &mut Instrument) -> (Option<i32>, Option<i32>) {
    (
        power.current_ua(bus).ok(),
        power.read(bus).ok().map(|measurement| measurement.voltage_mv),
    )
}

/// The screen for the state: the status line, the page's title and body, and the hints at the bottom.
fn compose(screen: &mut Screen, state: &State) {
    screen.clear();
    let readings = state.readings;
    let bus = state.menu.bus();
    let cell = if readings.on_usb() { None } else { readings.cell_mv };
    screen.line(0, &status_line(bus, readings.part_ua, readings.supply_for(bus), cell));
    let (title, lines, selected) = state.menu.body(&state.colours);
    screen.line(1, &title);
    for (index, text) in lines.iter().enumerate() {
        if selected == Some(index) {
            screen.highlight(2 + index, text);
        } else {
            screen.line(2 + index, text);
        }
    }
    screen.line(LINES - 1, state.menu.hints());
}

/// The parts on the instrument bus: the display and the INA226, each set up again while it does not answer.
struct Instruments {
    /// The bus.
    bus: Instrument,
    /// The display.
    panel: Sh1107,
    /// Whether the display answered its set-up.
    panel_ready: bool,
    /// The INA226.
    power: Ina226,
    /// Whether the INA226 answered its set-up.
    power_ready: bool,
}

impl Instruments {
    /// Sets up what is not set up yet; a part that now fails is logged once per change.
    fn set_up(&mut self) {
        if !self.panel_ready {
            self.panel_ready = match self.panel.setup(&mut self.bus) {
                Ok(()) => true,
                Err(error) => {
                    log::warn!("display :: no answer at 0x3C: {error}");
                    false
                }
            };
        }
        if !self.power_ready {
            self.power_ready = match self.power.setup(&mut self.bus, &mut Delay::new_default()) {
                Ok(()) => true,
                Err(error) => {
                    log::warn!("ina226 :: not set up: {error:?}");
                    false
                }
            };
        }
    }
}

fn main() -> anyhow::Result<()> {
    sys::link_patches();
    console::install()?;
    esp_idf_svc::log::EspLogger::initialize_default();
    // SAFETY: the LED's pin, output and high (off); nothing else drives it.
    unsafe {
        sys::esp!(sys::gpio_set_direction(LED, sys::gpio_mode_t_GPIO_MODE_OUTPUT))?;
        sys::esp!(sys::gpio_set_level(LED, 1))?;
    }
    let settings = Settings::open(EspDefaultNvsPartition::take()?)?;
    let senses = Senses::new(settings.trim("vbus_ppm"), settings.trim("cell_ppm"))?;
    let mut controls = Controls::new()?;
    let mut instruments = Instruments {
        bus: Instrument::create()?,
        panel: Sh1107::new(),
        panel_ready: false,
        power: Ina226::new(&POWER),
        power_ready: false,
    };
    instruments.set_up();
    let shared: Shared = Arc::new(Mutex::new(State {
        menu: Menu::new(),
        colours: settings.colours(),
        readings: Readings::default(),
    }));
    commands::register(&shared, &Arc::new(Mutex::new(settings)));
    console::spawn()?;
    log::info!(
        "proper :: P1 up: display {}, ina226 {}",
        if instruments.panel_ready { "ok" } else { "missing" },
        if instruments.power_ready { "ok" } else { "missing" }
    );
    // SAFETY: the running task subscribes itself to the task watchdog.
    sys::esp!(unsafe { sys::esp_task_wdt_add(std::ptr::null_mut()) })?;
    run(&shared, &mut instruments, &mut controls, &senses)
}

/// The UI loop, forever.
fn run(shared: &Shared, instruments: &mut Instruments, controls: &mut Controls, senses: &Senses) -> ! {
    let mut screen = Screen::new();
    let mut events = Vec::new();
    let (mut next_power, mut next_slow) = (now_ms(), now_ms());
    loop {
        let now = now_ms();
        events.clear();
        controls.poll(now, &mut events);
        let power = (due(now, next_power) && instruments.power_ready).then(|| {
            next_power = now.wrapping_add(POWER_MS);
            read_power(&instruments.power, &mut instruments.bus)
        });
        let slow = due(now, next_slow).then(|| {
            next_slow = now.wrapping_add(SLOW_MS);
            instruments.set_up();
            senses.read()
        });
        let changed = !events.is_empty() || power.is_some() || slow.is_some();
        {
            let mut state = lock(shared);
            for event in &events {
                state.menu.handle(*event);
            }
            if let Some((part_ua, supply_mv)) = power {
                state.readings.part_ua = part_ua;
                state.readings.supply_mv = supply_mv;
            }
            if let Some((vbus_mv, cell_mv)) = slow {
                state.readings.vbus_mv = vbus_mv;
                state.readings.cell_mv = cell_mv;
            }
            let bus = state.menu.bus();
            if let (Some(part_ua), Some(supply_mv)) = (state.readings.part_ua, state.readings.supply_for(bus))
                && power.is_some()
            {
                state.menu.checklist_mut().observe(part_ua, supply_mv);
            }
            if changed {
                compose(&mut screen, &state);
            }
        }
        if changed
            && instruments.panel_ready
            && let Err(error) = instruments.panel.flush(&mut instruments.bus, &screen)
        {
            log::warn!("display :: flush failed: {error}");
            instruments.panel_ready = false;
        }
        // SAFETY: the running task is subscribed (main).
        unsafe { sys::esp_task_wdt_reset() };
        std::thread::sleep(TICK);
    }
}
