//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The two indicators (doc/specs/logger.md "Lifecycle"), readable from outside the airframe with no cable:
//!
//! | state | plain LED (GPIO15) | WS2812 (GPIO8) |
//! |---|---|---|
//! | recording | three long flashes, then a 0.5 s heartbeat | green, once a second |
//! | in flight | the heartbeat | red, twice a second |
//! | stopped | three short flashes, then solid | yellow, once a second; blue too while the beacon is on the air |
//! | no sensors | the heartbeat | red, long |
//!
//! Their own thread, one 100 ms slot at a time, from what the sampling loop publishes here. A WS2812 bit is 3 + 9
//! ticks (0) or 9 + 3 (1) of 0.1 us, green-red-blue, most significant bit first (the flight recorder's led.rs).

use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::time::Duration;

use esp_idf_svc::hal::gpio::{AnyOutputPin, OutputPin, PinDriver};
use esp_idf_svc::hal::rmt::config::{TransmitConfig, TxChannelConfig};
use esp_idf_svc::hal::rmt::encoder::{BytesEncoder, BytesEncoderConfig};
use esp_idf_svc::hal::rmt::{PinState, Pulse, PulseTicks, RmtChannel as _, Symbol, TxChannelDriver};
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::hal::units::Hertz;

/// Recording, before a launch.
pub const RECORDING: u8 = 0;
/// Recording a flight.
pub const FLIGHT: u8 = 1;
/// Stopped.
pub const STOPPED: u8 = 2;

/// The logger's state, as above.
pub static STATE: AtomicU8 = AtomicU8::new(RECORDING);
/// The beacon is on the air.
pub static BEACON: AtomicBool = AtomicBool::new(false);
/// The sensors do not answer.
pub static FAULT: AtomicBool = AtomicBool::new(false);

/// The thread's priority: above the sampling loop's sleep, below its work (main.rs `SAMPLER_PRIORITY`).
const PRIORITY: u8 = 6;
/// Its stack, bytes.
const STACK: usize = 4 << 10;
/// One slot.
const SLOT: Duration = Duration::from_millis(100);
/// The slots in a second.
const SLOTS: usize = 10;
/// The WS2812's lit level, of 255: a glance, not a torch.
const LEVEL: u8 = 16;
/// The RMT's tick rate: 0.1 us.
const RESOLUTION_HZ: u32 = 10_000_000;

/// One colour: red, green, blue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Colour(u8, u8, u8);

const OFF: Colour = Colour(0, 0, 0);
const GREEN: Colour = Colour(0, LEVEL, 0);
const RED: Colour = Colour(LEVEL, 0, 0);
const YELLOW: Colour = Colour(LEVEL, LEVEL, 0);
const BLUE: Colour = Colour(0, 0, LEVEL);

/// The WS2812's second, slot by slot.
fn colours(state: u8, beacon: bool, fault: bool) -> [Colour; SLOTS] {
    let mut slots = [OFF; SLOTS];
    if fault {
        slots[..4].fill(RED);
    } else {
        match state {
            RECORDING => slots[0] = GREEN,
            FLIGHT => {
                slots[0] = RED;
                slots[5] = RED;
            }
            _ => slots[0] = YELLOW,
        }
    }
    if beacon {
        slots[7] = BLUE;
    }
    slots
}

/// Starts the indicators on `plain` (GPIO15) and `pixel` (GPIO8); the logger runs on without them if they fail.
pub fn spawn(plain: AnyOutputPin<'static>, pixel: impl OutputPin + Send + 'static) -> anyhow::Result<()> {
    ThreadSpawnConfiguration {
        name: Some(c"led"),
        priority: PRIORITY,
        ..Default::default()
    }
    .set()?;
    let spawned = std::thread::Builder::new().stack_size(STACK).spawn(move || {
        if let Err(error) = run(plain, pixel) {
            log::warn!("led :: stopped: {error}");
        }
    });
    ThreadSpawnConfiguration::default().set()?;
    spawned?;
    Ok(())
}

/// The indicators' loop.
fn run(plain: AnyOutputPin<'static>, pixel: impl OutputPin) -> anyhow::Result<()> {
    let mut plain = PinDriver::output(plain)?;
    let mut channel = TxChannelDriver::new(
        pixel,
        &TxChannelConfig {
            resolution: Hertz(RESOLUTION_HZ),
            ..Default::default()
        },
    )?;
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
    // the plain LED's flashes: three long at the start (1 s lit, 0.3 s dark), three short when stopped (0.2 s each)
    let mut flashes: Vec<bool> = [[true; 10].as_slice(), [false; 3].as_slice()].concat().repeat(3);
    let mut stopped_shown = false;
    let mut heartbeat = 0usize;
    loop {
        let state = STATE.load(Ordering::Relaxed);
        if state == STOPPED && !stopped_shown {
            stopped_shown = true;
            flashes = [[true; 2].as_slice(), [false; 2].as_slice()].concat().repeat(3);
        }
        for colour in colours(state, BEACON.load(Ordering::Relaxed), FAULT.load(Ordering::Relaxed)) {
            let lit = if !flashes.is_empty() {
                flashes.remove(0)
            } else if state == STOPPED {
                true
            } else {
                heartbeat += 1;
                (heartbeat / 5).is_multiple_of(2)
            };
            let _ = if lit { plain.set_high() } else { plain.set_low() };
            if shown != Some(colour) {
                let Colour(red, green, blue) = colour;
                channel.send_and_wait(&mut encoder, &[green, red, blue], &transmit)?;
                shown = Some(colour);
            }
            std::thread::sleep(SLOT);
        }
    }
}
