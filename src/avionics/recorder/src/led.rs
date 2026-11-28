//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The status LED: the SuperMini's WS2812 on GPIO8, so a glance tells the box's state with no console (a box whose
//! console is starved by its link, or never plugged in, still shows it). Its plain LED is on GPIO15, the card's MISO,
//! and stays untouched. One pattern a second, from what the link's loop publishes here:
//! - green, once: the card mounted, the link quiet; twice: lines arrived in that second (filing);
//! - red, twice: no card (the mount fails; it is tried again every 10 s);
//! - yellow, long: card errors in the last second;
//! - blue, once more: the beacon is on the air.
//!
//! Its own thread, one priority above the link's loop, so a flood on the link never stops it; it sleeps between
//! slots and sends the LED only a change. A WS2812 bit is 3 + 9 ticks (0) or 9 + 3 (1) of 0.1 us, green-red-blue,
//! most significant bit first (ESP-IDF's led_strip timing).

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::Duration;

use esp_idf_svc::hal::gpio::OutputPin;
use esp_idf_svc::hal::rmt::config::{TransmitConfig, TxChannelConfig};
use esp_idf_svc::hal::rmt::encoder::{BytesEncoder, BytesEncoderConfig};
use esp_idf_svc::hal::rmt::{PinState, Pulse, PulseTicks, RmtChannel as _, Symbol, TxChannelDriver};
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::hal::units::Hertz;

/// A card is mounted.
pub static MOUNTED: AtomicBool = AtomicBool::new(false);
/// Card errors so far.
pub static CARD_ERRORS: AtomicU32 = AtomicU32::new(0);
/// Good lines so far, wrapping (only its change is read).
pub static GOOD: AtomicU32 = AtomicU32::new(0);
/// The beacon is on the air.
pub static BEACON: AtomicBool = AtomicBool::new(false);

/// The thread's priority: above the link's loop's (crate::LINK_PRIORITY, 3).
const PRIORITY: u8 = 4;
/// Its stack, bytes.
const STACK: usize = 4 << 10;
/// One slot of the second's pattern.
const SLOT: Duration = Duration::from_millis(100);
/// The slots in a second.
const SLOTS: usize = 10;
/// The lit level, of 255: a glance, not a torch (a WS2812 at full white draws ~60 mA of the battery's).
const LEVEL: u8 = 16;
/// The RMT's tick rate: 0.1 us.
const RESOLUTION_HZ: u32 = 10_000_000;

/// One colour, as levels of red, green and blue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Colour(u8, u8, u8);

const OFF: Colour = Colour(0, 0, 0);
const GREEN: Colour = Colour(0, LEVEL, 0);
const RED: Colour = Colour(LEVEL, 0, 0);
const YELLOW: Colour = Colour(LEVEL, LEVEL, 0);
const BLUE: Colour = Colour(0, 0, LEVEL);

/// The second's slots: the colour each shows, for the state at its start (see the module notes).
fn pattern(mounted: bool, errors: bool, filing: bool, beacon: bool) -> [Colour; SLOTS] {
    let mut slots = [OFF; SLOTS];
    if !mounted {
        slots[0] = RED;
        slots[2] = RED;
    } else if errors {
        slots[..3].fill(YELLOW);
    } else {
        slots[0] = GREEN;
        if filing {
            slots[2] = GREEN;
        }
    }
    if beacon {
        slots[6] = BLUE;
    }
    slots
}

/// Starts the LED on `pin` (GPIO8): its thread, or why it could not (the recorder runs on without it).
pub fn spawn(pin: impl OutputPin + Send + 'static) -> anyhow::Result<()> {
    ThreadSpawnConfiguration {
        name: Some(c"led"),
        priority: PRIORITY,
        ..Default::default()
    }
    .set()?;
    let spawned = std::thread::Builder::new().stack_size(STACK).spawn(move || {
        if let Err(error) = run(pin) {
            log::warn!("led :: stopped: {error}");
        }
    });
    ThreadSpawnConfiguration::default().set()?;
    spawned?;
    Ok(())
}

/// The LED's loop: a pattern a second, a change sent as it comes.
fn run(pin: impl OutputPin) -> anyhow::Result<()> {
    let config = TxChannelConfig {
        resolution: Hertz(RESOLUTION_HZ),
        ..Default::default()
    };
    let mut channel = TxChannelDriver::new(pin, &config)?;
    channel.enable()?;
    let bit = |high: u16, low: u16| -> anyhow::Result<Symbol> {
        Ok(Symbol::new(
            Pulse::new(PinState::High, PulseTicks::new(high)?),
            Pulse::new(PinState::Low, PulseTicks::new(low)?),
        ))
    };
    let mut encoder = BytesEncoder::with_config(&BytesEncoderConfig {
        bit0: bit(3, 9)?,
        bit1: bit(9, 3)?,
        msb_first: true,
        ..Default::default()
    })?;
    let transmit = TransmitConfig::default();
    let mut shown = None;
    let mut errors_seen = CARD_ERRORS.load(Ordering::Relaxed);
    let mut good_seen = GOOD.load(Ordering::Relaxed);
    log::info!("led :: the status LED on GPIO8");
    loop {
        let errors = CARD_ERRORS.load(Ordering::Relaxed);
        let good = GOOD.load(Ordering::Relaxed);
        let slots = pattern(
            MOUNTED.load(Ordering::Relaxed),
            errors != errors_seen,
            good != good_seen,
            BEACON.load(Ordering::Relaxed),
        );
        (errors_seen, good_seen) = (errors, good);
        for colour in slots {
            if shown != Some(colour) {
                let Colour(red, green, blue) = colour;
                channel.send_and_wait(&mut encoder, &[green, red, blue], &transmit)?;
                shown = Some(colour);
            }
            std::thread::sleep(SLOT);
        }
    }
}
