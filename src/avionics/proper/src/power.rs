//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The power thread (doc/specs/proper.md "Power and measurement"): it owns the INA226 and the two senses and keeps
//! crate::state's power state.
//!
//! - **Every 9 ms** (one of the INA226's 4 x 1.1 ms averaged conversions) the part's current, into the meter (the
//!   figures since the plug-in) and the checklist's proof.
//! - **Every ~100 ms** the 3.3 V at J1-3 (the INA226's VBS); **every ~1 s** the 5 V and the cell senses, and a missing
//!   INA226 is set up again.
//! - **The ALERT** is kept armed at the bus's limit (`power limit`), written in the INA226's own scale (the trim makes
//!   150 true mA read 170). A counted fall (crate::alert) floats every wire at once and takes the screen.
//! - **A bus change** floats every wire too: each bus's peripherals belong to it (the pin layer tidies its own at its
//!   next command, the test I2C port is made again at its next use).
//!
//! Above the UI loop and the console in priority, so the readings keep their pace while the display is sent.

use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use drivers::device::Device as _;
use drivers::ina226::{self, Ina226};
use esp_idf_svc::hal::delay::Delay;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use proper_ui::wiring::Bus;

use crate::instrument::Device;
use crate::senses::Senses;
use crate::state::{RECENT, Shared, lock};
use crate::{alert, now_ms, wires};

/// The thread's period: one INA226 conversion.
const PERIOD: Duration = Duration::from_millis(9);

/// The servo bus's software trip: this many readings in a row over the limit (~45 ms at [`PERIOD`]).
const SUSTAINED: u32 = 5;

/// The 3.3 V is read every this many periods (~100 ms).
const SUPPLY_EVERY: u32 = 11;

/// The senses are read, and a missing INA226 set up again, every this many periods (~1 s).
const SLOW_EVERY: u32 = 111;

/// The thread's stack.
const STACK: usize = 8 << 10;

/// The thread's priority: above the console (5) and the UI loop (1).
const PRIORITY: u8 = 7;

/// The INA226 as proper fits it: R100 in the part's GND return, 819 mA full scale (25 uA steps); the ALERT is armed
/// after the set-up, at the bus's limit.
const POWER: ina226::Settings = ina226::Settings {
    address: ina226::ADDRESS,
    period_ms: 9,
    shunt_mohms: 100,
    max_current_ma: 819,
    scaling_is_integer: true,
    alert_ma: None,
};

/// The INA226 and what is armed in it.
struct Monitor {
    /// The INA226 on its instrument-bus device.
    power: Ina226,
    /// Its device.
    device: Device,
    /// Whether it answered its set-up.
    ready: bool,
    /// The ALERT as written: Some(the limit, in the INA226's own mA), or Some(None) disarmed; None before a write.
    armed_ma: Option<Option<i64>>,
}

impl Monitor {
    /// Sets the INA226 up when it is not; logs a change.
    fn set_up(&mut self) {
        if self.ready {
            return;
        }
        match self.power.setup(&mut self.device, &mut Delay::new_default()) {
            Ok(()) => {
                log::info!("ina226 :: set up (R100, 25 uA steps)");
                self.ready = true;
                self.armed_ma = None;
            }
            Err(error) => log::warn!("ina226 :: not set up: {error:?}"),
        }
    }

    /// The ALERT armed at `raw_ma` (the INA226's own scale), or disarmed for None (the servo bus trips in software),
    /// if it is not so already.
    fn arm(&mut self, raw_ma: Option<i64>) {
        if !self.ready || self.armed_ma == Some(raw_ma) {
            return;
        }
        let written = match raw_ma {
            Some(raw_ma) => self.power.arm(&mut self.device, raw_ma),
            None => self.power.disarm(&mut self.device),
        };
        match written {
            Ok(()) => self.armed_ma = Some(raw_ma),
            Err(error) => log::warn!("ina226 :: the ALERT not set to {raw_ma:?} mA: {error:?}"),
        }
    }
}

/// Starts the power thread.
///
/// Errors: the thread could not start.
pub fn spawn(device: Device, senses: Arc<Mutex<Senses>>, shared: Shared) -> anyhow::Result<()> {
    ThreadSpawnConfiguration {
        name: Some(c"power"),
        priority: PRIORITY,
        ..Default::default()
    }
    .set()?;
    let started = std::thread::Builder::new().stack_size(STACK).spawn(move || {
        let mut monitor = Monitor {
            power: Ina226::new(&POWER),
            device,
            ready: false,
            armed_ma: None,
        };
        monitor.set_up();
        run(&mut monitor, &senses, &shared)
    });
    ThreadSpawnConfiguration::default().set()?;
    started?;
    Ok(())
}

/// The thread's loop, forever.
fn run(monitor: &mut Monitor, senses: &Mutex<Senses>, shared: &Shared) -> ! {
    let mut tick: u32 = 0;
    let mut falls = alert::falls();
    let mut last_bus: Option<Bus> = None;
    // the servo bus's software trip: readings over the limit in a row
    let mut over = 0;
    loop {
        tick = tick.wrapping_add(1);
        if tick.is_multiple_of(SLOW_EVERY) {
            monitor.set_up();
        }
        let raw = if monitor.ready {
            let read = monitor.power.current_ua(&mut monitor.device);
            if read.is_err() {
                log::warn!("ina226 :: no answer: set up again within a second");
                monitor.ready = false;
            }
            read.ok()
        } else {
            None
        };
        let supply = (monitor.ready && tick.is_multiple_of(SUPPLY_EVERY))
            .then(|| {
                monitor
                    .power
                    .read(&mut monitor.device)
                    .ok()
                    .map(|reading| reading.voltage_mv)
            })
            .flatten();
        let sensed = tick
            .is_multiple_of(SLOW_EVERY)
            .then(|| senses.lock().unwrap_or_else(PoisonError::into_inner).read());
        let now_falls = alert::falls();
        let raw_limit = {
            let mut state = lock(shared);
            let bus = state.menu.bus();
            if last_bus != Some(bus) {
                state.power.limit_ma = None; // `power limit` is for the bus it was given on
                if last_bus.is_some() {
                    wires::release_all();
                }
                last_bus = Some(bus);
            }
            if let Some(supply) = supply {
                state.power.supply_mv = Some(supply);
            }
            if let Some((vbus, cell)) = sensed {
                state.power.vbus_untrimmed_mv = vbus;
                state.power.cell_untrimmed_mv = cell;
            }
            state.power.raw_ua = raw;
            // the servo bus trips in software: a start spike (a few ms) passes, a stall or a short over SUSTAINED
            // readings does not (the hardware ALERT, at the cap the shunt can express, cut every move at its start)
            let limit_ua = state.power.limit_ma(bus) * 1000;
            over = match state.power.part_ua() {
                Some(current) if bus == Bus::Servo && i64::from(current) > limit_ua => over + 1,
                _ => 0,
            };
            let tripped = over >= SUSTAINED;
            if tripped {
                over = 0;
            }
            if let Some(raw) = raw {
                if state.power.recent.len() == RECENT {
                    state.power.recent.pop_front();
                }
                state.power.recent.push_back(raw);
                let current = state.power.calibration.current_ua(raw);
                let part = state.power.part_mv(bus).unwrap_or(0);
                state.power.meter.sample(now_ms(), current, part);
                if let Some(rail) = state.power.rail_mv(bus) {
                    state.menu.checklist_mut().observe(current, rail);
                }
            }
            if now_falls != falls || tripped {
                falls = now_falls;
                state.power.alerts += 1;
                wires::release_all();
                let limit = state.power.limit_ma(bus);
                state.menu.alert(limit);
                log::warn!("alert :: the part passed {limit} mA: every wire floats");
            }
            (bus != Bus::Servo).then(|| state.power.calibration.raw_ma(state.power.limit_ma(bus)))
        };
        monitor.arm(raw_limit);
        std::thread::sleep(PERIOD);
    }
}
