//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The TMS-7 nose logger in Rust (doc/specs/logger.md) on an ESP32-C6 SuperMini + SEN0697: it records from power-up
//! to the end of a flight into the C6's own flash, and then beacons where the flight went.
//!
//! The sampling loop (this, the main task, raised above everything else) runs every 10 ms: it drains both FIFOs
//! (crate::sensors: the BMI323 at 800 Hz, the BMP581 at 100 Hz), hands every frame to crates/logger's
//! [`logger::pipeline::Logger`] (what to keep, the launch, the flight, the store), ticks it (the chunk flushed, the
//! eraser ahead), and then does the rest: the BOOT button, the indicators (crate::led), the console's requests
//! (crate::console), the beacon (crate::radio), the task watchdog. Everything the logger decides is in the crate and
//! tested on the host; this file only moves bytes.
//!
//! At the first stillness after a launch the beacon comes up (crate::radio); after the completed flight the logger
//! stops and saves its page (crate::settings), the beacon on. A software reset (a panic, a watchdog, the USB reset of
//! a read-out) comes back to the beacon, recording nothing; the power switch cycled records again (the next glider's
//! flight). BOOT while stopped records again (a restart), BOOT while recording stops.

mod console;
mod led;
mod partition;
mod radio;
mod sensors;
mod settings;

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::gpio::{PinDriver, Pull};
use esp_idf_svc::hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use logger::codec::Event;
use logger::pipeline::{Logger, Phase};
use logger::position::Summary;
use logger::store::Store;
use logger::{PERIOD_US, Sample};

use crate::partition::Partition;
use crate::sensors::{Drained, Sensors};
use crate::settings::Settings;

/// The sampling loop's period.
const TICK: Duration = Duration::from_millis(10);

/// The sampling loop's priority: above the console, the indicators, the radio's and IDF's own tasks (Wi-Fi is off
/// while it records).
const SAMPLER_PRIORITY: u32 = 10;

/// The I2C clock.
const I2C_HZ: u32 = 400_000;

/// BOOT must read pressed this many ticks in a row (~30 ms debounce).
const PRESS_TICKS: u32 = 3;

/// Sensors that keep failing are set up again after this many failed drains in a row (one second).
const RESET_AFTER: u32 = 100;

/// BMI323 FIFO drains that found it full, so far (the console's `status`).
pub static OVERFLOWS: AtomicU32 = AtomicU32::new(0);

/// I2C drains that failed, so far.
pub static BUS_ERRORS: AtomicU32 = AtomicU32::new(0);

/// The MCU clock, ms (wrapping).
fn now_ms() -> u32 {
    // SAFETY: a plain read of IDF's microsecond timer.
    (unsafe { esp_idf_svc::sys::esp_timer_get_time() } / 1000) as u32
}

/// The frames of one drain as samples: the frame index advanced by each frame's sensor-time step, and the pressures
/// spread over the frames in the time order they came (the drain's `k` pressures over its `n` frames: pressure `j`
/// is in force from the frame where `(i + 1) k >= (j + 1) n`).
fn samples(drained: &Drained, frame: &mut u32, pressure: &mut i32, temperature: i32, out: &mut Vec<Sample>) {
    let (count, readings) = (drained.frames.len(), drained.pressures.len());
    let mut next = 0;
    for (index, read) in drained.frames.iter().enumerate() {
        while next < readings && (index + 1) * readings >= (next + 1) * count {
            *pressure = drained.pressures[next];
            next += 1;
        }
        *frame = frame.wrapping_add(read.step);
        out.push(Sample {
            frame: *frame,
            imu: read.imu,
            pressure: *pressure,
            temperature,
        });
    }
    if let Some(last) = drained.pressures.last() {
        *pressure = *last;
    }
}

/// The sensors on I2C0 (SDA GPIO19, SCL GPIO20), set up; the first live pressure and temperature with them.
fn bring_up_sensors() -> anyhow::Result<(Sensors, i32, i32)> {
    // SAFETY: I2C0 and these two pins are the sensors' alone; a failed try dropped what it had taken.
    let (bus, sda, scl) = unsafe {
        (
            esp_idf_svc::hal::i2c::I2C0::steal(),
            esp_idf_svc::hal::gpio::Gpio19::steal(),
            esp_idf_svc::hal::gpio::Gpio20::steal(),
        )
    };
    let driver = I2cDriver::new(bus, sda, scl, &I2cConfig::new().baudrate(Hertz(I2C_HZ)))?;
    Sensors::new(driver)
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    // SAFETY: the running task's own priority.
    unsafe { esp_idf_svc::sys::vTaskPrioritySet(std::ptr::null_mut(), SAMPLER_PRIORITY) };
    let peripherals = Peripherals::take()?;
    let pins = peripherals.pins;
    if let Err(error) = led::spawn(pins.gpio15.degrade_output(), pins.gpio8) {
        log::warn!("led :: not started: {error}");
    }
    let button = PinDriver::input(pins.gpio9, Pull::Up)?;
    let nvs = EspDefaultNvsPartition::take()?;
    let settings = Settings::open(nvs.clone())?;
    let boot = settings.next_boot();
    // a completed flight beacons across a software reset (a panic, a watchdog, the USB reset of a read-out), but the
    // power switch cycled records again: the next glider's flight (operator 2026-10-18, as the old logger's RTC flag)
    // SAFETY: a plain query of why the chip booted.
    let reason = unsafe { esp_idf_svc::sys::esp_reset_reason() };
    let powered_up = matches!(
        reason,
        esp_idf_svc::sys::esp_reset_reason_t_ESP_RST_POWERON
            | esp_idf_svc::sys::esp_reset_reason_t_ESP_RST_BROWNOUT
            | esp_idf_svc::sys::esp_reset_reason_t_ESP_RST_PWR_GLITCH
    );
    let beaconing = settings.beacon() && !powered_up;
    if settings.beacon() && powered_up {
        settings.set_beacon(false);
        log::info!("logger :: powered up after a completed flight: recording again (the flight stays protected)");
    }
    let partition = Partition::find()?;
    let address = partition.address();
    let store = Store::scan(partition, settings.flights())
        .map_err(|error| anyhow::anyhow!("the log partition's scan: {error}"))?;
    log::info!(
        "logger :: boot {boot} (reset reason {reason}): the log partition at {address:#x}, {} sectors, {} erased, {} \
         protected, {} flights{}",
        store.slots().len(),
        store.erased(),
        store.protected(),
        store.flights().len(),
        if beaconing {
            "; the last flight completed: beaconing, not recording (BOOT records)"
        } else {
            ""
        }
    );
    let saved = settings.summary();
    let settings = Arc::new(Mutex::new(settings));
    let note = beaconing.then(|| "read back after a reset: the times are the flight's own".to_string());
    let shown: radio::Shown = Arc::new(Mutex::new((boot, saved.unwrap_or_default(), note)));
    let mut beacon = radio::Beacon::new(peripherals.modem, EspSystemEventLoop::take()?, Some(nvs), shown.clone());
    // the sensors first: the logger's frame 0 is their FIFOs' flush
    let mut sensors = None;
    let mut pressure = 0;
    let mut temperature = 0;
    if !beaconing {
        match bring_up_sensors() {
            Ok((ready, live_pressure, live_temperature)) => {
                (pressure, temperature) = (live_pressure, live_temperature);
                sensors = Some(ready);
                log::info!("logger :: BMI323 at 800 Hz, BMP581 at 100 Hz, recording; BOOT stops");
            }
            Err(error) => {
                led::FAULT.store(true, Ordering::Relaxed);
                log::error!("logger :: the sensors: {error}; trying again every second");
            }
        }
    }
    let mut logger = Logger::new(store, boot, PERIOD_US, now_ms());
    if beaconing {
        logger = logger.halted(Event::Complete);
        beacon.want(true);
    }
    let shared: console::Shared = Arc::new(Mutex::new(logger));
    console::spawn(shared.clone(), settings.clone(), boot)?;
    // SAFETY: the running task subscribes itself to the task watchdog IDF started (sdkconfig.defaults)
    esp_idf_svc::sys::esp!(unsafe { esp_idf_svc::sys::esp_task_wdt_add(std::ptr::null_mut()) })?;

    let mut frame = 0u32;
    let mut batch = Vec::with_capacity(256);
    let (mut failures, mut pressed) = (0u32, 0u32);
    let mut temperature_at = Instant::now();
    let mut shown_at = Instant::now();
    let mut stopped_at: Option<(Instant, Summary)> = None;
    let mut last_phase = None;
    loop {
        let started = Instant::now();
        // SAFETY: the subscribed task feeds its watchdog
        unsafe { esp_idf_svc::sys::esp_task_wdt_reset() };
        let recording = !matches!(
            shared.lock().unwrap_or_else(PoisonError::into_inner).phase(),
            Phase::Stopped(_)
        );
        if recording {
            match sensors.as_mut() {
                Some(ready) => {
                    if temperature_at.elapsed() >= Duration::from_secs(1) {
                        temperature_at = Instant::now();
                        if let Ok(live) = ready.temperature() {
                            temperature = live;
                        }
                    }
                    match ready.drain() {
                        Ok(drained) => {
                            failures = 0;
                            if drained.overflowed {
                                OVERFLOWS.fetch_add(1, Ordering::Relaxed);
                            }
                            batch.clear();
                            samples(&drained, &mut frame, &mut pressure, temperature, &mut batch);
                        }
                        Err(_) => {
                            BUS_ERRORS.fetch_add(1, Ordering::Relaxed);
                            failures += 1;
                            batch.clear();
                            if failures >= RESET_AFTER {
                                log::warn!(
                                    "logger :: the sensors failed {failures} drains in a row: setting them up again"
                                );
                                sensors = None;
                                failures = 0;
                            }
                        }
                    }
                }
                None => {
                    batch.clear();
                    if temperature_at.elapsed() >= Duration::from_secs(1) {
                        temperature_at = Instant::now();
                        if let Ok((ready, live_pressure, live_temperature)) = bring_up_sensors() {
                            (pressure, temperature) = (live_pressure, live_temperature);
                            sensors = Some(ready);
                            led::FAULT.store(false, Ordering::Relaxed);
                            log::info!("logger :: the sensors are back");
                        } else {
                            led::FAULT.store(true, Ordering::Relaxed);
                        }
                    }
                }
            }
        }
        let (phase, flights, summary, landed) = {
            let mut logger = shared.lock().unwrap_or_else(PoisonError::into_inner);
            for sample in batch.drain(..) {
                logger.sample(sample);
            }
            logger.tick(now_ms());
            let landed = logger.phase() == Phase::Flight && logger.landed();
            (logger.phase(), logger.take_flights(), logger.summary(), landed)
        };
        // the beacon at the first stillness after the launch's motion (5 s quiet), while the flight completes: a
        // searcher finds it at once, not a minute and a silent cycle later
        if landed && !beacon.wanted() {
            log::info!("logger :: still after the launch: the beacon on");
            beacon.want(true);
        }
        if let Some(flights) = flights {
            settings
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .set_flights(&flights);
            log::info!(
                "logger :: launch: the flight protected ({} flights kept)",
                flights.len()
            );
        }
        if last_phase != Some(phase) {
            last_phase = Some(phase);
            led::STATE.store(
                match phase {
                    Phase::Recording => led::RECORDING,
                    Phase::Flight => led::FLIGHT,
                    Phase::Stopped(_) => led::STOPPED,
                },
                Ordering::Relaxed,
            );
            if let Phase::Stopped(why) = phase
                && !beaconing
            {
                log::info!("logger :: stopped ({})", why.name());
                stopped_at = Some((Instant::now(), summary));
                if why == Event::Complete {
                    let settings = settings.lock().unwrap_or_else(PoisonError::into_inner);
                    settings.set_summary(&summary);
                    settings.set_beacon(true);
                    beacon.want(true);
                }
            }
        }
        if shown_at.elapsed() >= Duration::from_secs(1) && !beaconing {
            shown_at = Instant::now();
            // the page's clock keeps running after the stop
            let current = match stopped_at {
                Some((at, mut kept)) => {
                    kept.now_s += at.elapsed().as_secs_f32();
                    kept
                }
                None => summary,
            };
            shown.lock().unwrap_or_else(PoisonError::into_inner).1 = current;
        }
        // BOOT: stop while recording; record again (a restart) while stopped, once it is released
        if button.is_low() {
            pressed += 1;
            if pressed == PRESS_TICKS {
                if recording {
                    shared
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .stop(Event::Button);
                } else {
                    console::REQUEST.store(console::RESTART, Ordering::Release);
                }
            }
        } else {
            pressed = 0;
        }
        match console::REQUEST.swap(console::NONE, Ordering::AcqRel) {
            console::BEACON_ON => beacon.want(true),
            console::BEACON_OFF => beacon.want(false),
            console::RESTART => {
                while button.is_low() {
                    // GPIO9 is the boot strap: a reset while it is held lands in the ROM's download mode
                    unsafe { esp_idf_svc::sys::esp_task_wdt_reset() };
                    std::thread::sleep(TICK);
                }
                settings
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .set_beacon(false);
                log::info!("logger :: restarting to record");
                // SAFETY: a plain restart; everything written is on the flash
                unsafe { esp_idf_svc::sys::esp_restart() };
            }
            _ => {}
        }
        beacon.step();
        led::BEACON.store(beacon.on_air(), Ordering::Relaxed);
        if let Some(rest) = TICK.checked_sub(started.elapsed()) {
            std::thread::sleep(rest);
        }
    }
}
