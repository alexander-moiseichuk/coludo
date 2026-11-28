//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The SEN0697's two parts the logger records (doc/specs/logger.md "Rates"), both on I2C0 at 400 kHz (SDA GPIO19, SCL
//! GPIO20), both sampling on their own clocks into their own FIFOs, drained every 10 ms:
//!
//! - **BMI323** (0x69): accel +-16 g and gyro +-2000 dps at 800 Hz, high-performance mode, its FIFO holding frames
//!   of accel, gyro and the sensor time (7 words, 14 bytes; 1024 words deep: 146 frames, 182 ms). Every I2C read of
//!   it starts with two dummy bytes, and its registers are 16-bit, written low byte first. The sensor time (39.0625
//!   us a count, its low 16 bits in each frame) advances the frame index: a frame the FIFO lost still costs its
//!   period, so the timeline stays the sensor's.
//! - **BMP581** (0x47): pressure at 100 Hz, oversampled x4, into its FIFO (32 pressure-only frames of 3 bytes);
//!   the temperature read live once a second, as the old logger did (it moves far too slowly to need the FIFO, and
//!   putting it there would halve the FIFO).
//!
//! Register values are Bosch's (bmi3_defs.h, bmp5_defs.h); the old logger's src/logger/main.py set them at 50 Hz.

use std::time::Duration;

use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::i2c::I2cDriver;
use esp_idf_svc::sys::EspError;

/// The BMI323's address on the SEN0697.
const BMI323: u8 = 0x69;

/// The BMP581's address on the SEN0697.
const BMP581: u8 = 0x47;

/// BMI323: CHIP_ID, and the identity it reads.
const BMI323_CHIP_ID: (u8, u8) = (0x00, 0x43);

/// BMI323: ERR_REG (the configuration errors).
const BMI323_ERROR: u8 = 0x01;

/// BMI323: ACC_DATA_X, the first of the six data words.
const BMI323_DATA: u8 = 0x03;

/// BMI323: FIFO_FILL_LEVEL, in 16-bit words.
const BMI323_FIFO_FILL: u8 = 0x15;

/// BMI323: FIFO_DATA.
const BMI323_FIFO_DATA: u8 = 0x16;

/// BMI323's configuration, in order: the soft reset, then accel and gyro in high-performance mode at 800 Hz
/// (ACC_CONF 0x703B: +-16 g; GYR_CONF 0x704B: +-2000 dps).
const BMI323_RESET: (u8, u16) = (0x7E, 0xDEAF);
const BMI323_ACCEL: (u8, u16) = (0x20, 0x703B);
const BMI323_GYRO: (u8, u16) = (0x21, 0x704B);

/// BMI323 FIFO_CONF 0x0700: accel, gyro and the sensor time in each frame, streaming (the oldest frames go when full).
const BMI323_FIFO_CONF: (u8, u16) = (0x36, 0x0700);

/// BMI323 FIFO_CTRL: flush.
const BMI323_FIFO_FLUSH: (u8, u16) = (0x37, 0x0001);

/// A FIFO frame: accel x y z, gyro x y z, the sensor time.
pub const FRAME_WORDS: usize = 7;

/// The FIFO's depth, words.
const FIFO_WORDS: usize = 1024;

/// The most frames one burst reads: ~6.3 ms of bus at 400 kHz, under a tick.
const BURST_FRAMES: usize = 32;

/// The gyro's "no sample yet" value.
const NO_SAMPLE: i16 = i16::MIN;

/// Sensor-time counts per frame at 800 Hz: 1250 us / 39.0625 us.
const TIME_PER_FRAME: u16 = 32;

/// BMP581: CHIP_ID, and the identity it reads.
const BMP581_CHIP_ID: (u8, u8) = (0x01, 0x50);

/// BMP581 configuration, in order: the soft reset (CMD 0xB6), then OSR_CONFIG 0x50 (pressure on, x4 pressure, x1
/// temperature), FIFO_SEL 0x02 (pressure-only frames), FIFO_CONFIG 0x00 (streaming), ODR_CONFIG 0xA9 (deep standby
/// off, 100 Hz, normal mode).
const BMP581_RESET: (u8, u8) = (0x7E, 0xB6);
const BMP581_SETUP: [(u8, u8); 4] = [(0x36, 0x50), (0x18, 0x02), (0x16, 0x00), (0x37, 0xA9)];

/// BMP581: OSR_EFF, whose bit 7 says the ODR and oversampling chosen fit together.
const BMP581_EFFECTIVE: u8 = 0x38;

/// BMP581: FIFO_COUNT, in frames (bits 5:0).
const BMP581_FIFO_COUNT: u8 = 0x17;

/// BMP581: FIFO_DATA.
const BMP581_FIFO_DATA: u8 = 0x29;

/// BMP581: TEMP_DATA_XLSB, the live temperature's first byte.
const BMP581_TEMPERATURE: u8 = 0x1D;

/// BMP581: PRESS_DATA_XLSB, the live pressure's first byte.
const BMP581_PRESSURE: u8 = 0x20;

/// The BMP581 FIFO's depth, pressure-only frames.
const BMP581_FIFO_DEPTH: usize = 32;

/// How long one I2C transaction may take.
const TIMEOUT: Duration = Duration::from_millis(20);

/// One IMU frame from the FIFO, raw: accel x y z, gyro x y z, and how many frame periods its sensor time says came
/// since the one before (1 normally; more when the FIFO lost frames).
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// The six counts.
    pub imu: [i16; 6],
    /// Frame periods since the previous frame.
    pub step: u32,
}

/// What one drain read.
#[derive(Debug, Default)]
pub struct Drained {
    /// The IMU frames, oldest first.
    pub frames: Vec<Frame>,
    /// The pressures, raw, oldest first.
    pub pressures: Vec<i32>,
    /// The BMI323's FIFO was at its full depth: frames were lost (the step tells how many).
    pub overflowed: bool,
}

/// The two parts on their bus.
pub struct Sensors {
    /// The bus.
    bus: I2cDriver<'static>,
    /// The last frame's sensor time.
    last_time: Option<u16>,
}

/// A BMI323 register write (16 bits, low byte first).
fn write16(bus: &mut I2cDriver<'static>, (register, value): (u8, u16)) -> Result<(), EspError> {
    let [low, high] = value.to_le_bytes();
    bus.write(BMI323, &[register, low, high], ticks())
}

/// The transaction timeout in FreeRTOS ticks.
fn ticks() -> u32 {
    TickType::from(TIMEOUT).ticks()
}

impl Sensors {
    /// Both parts identified and configured on `bus`, their FIFOs flushed: the first frame recorded is a real one
    /// (the gyro's start-up 0x8000 waited out). Returns the sensors and the first live pressure and temperature.
    ///
    /// Errors: a part that does not answer, does not identify, or refuses its configuration.
    pub fn new(mut bus: I2cDriver<'static>) -> anyhow::Result<(Sensors, i32, i32)> {
        // BMP581 first: its first conversions run while the IMU starts
        bus.write(BMP581, &[BMP581_RESET.0, BMP581_RESET.1], ticks())?;
        std::thread::sleep(Duration::from_millis(5));
        let mut id = [0u8; 1];
        bus.write_read(BMP581, &[BMP581_CHIP_ID.0], &mut id, ticks())?;
        anyhow::ensure!(
            id[0] == BMP581_CHIP_ID.1,
            "BMP581 identity {:#04x}, not {:#04x}",
            id[0],
            BMP581_CHIP_ID.1
        );
        for (register, value) in BMP581_SETUP {
            bus.write(BMP581, &[register, value], ticks())?;
        }
        write16(&mut bus, BMI323_RESET)?;
        std::thread::sleep(Duration::from_millis(5));
        let mut identity = [0u8; 4];
        bus.write_read(BMI323, &[BMI323_CHIP_ID.0], &mut identity, ticks())?;
        anyhow::ensure!(
            identity[2] == BMI323_CHIP_ID.1,
            "BMI323 identity {:#04x}, not {:#04x}",
            identity[2],
            BMI323_CHIP_ID.1
        );
        write16(&mut bus, BMI323_ACCEL)?;
        write16(&mut bus, BMI323_GYRO)?;
        let mut error = [0u8; 4];
        bus.write_read(BMI323, &[BMI323_ERROR], &mut error, ticks())?;
        anyhow::ensure!(
            error[2] == 0 && error[3] == 0,
            "BMI323 ERR_REG {:#06x}",
            u16::from_le_bytes([error[2], error[3]])
        );
        // the gyro reads 0x8000 until it has a sample: wait it out, so the first frame recorded is real
        let mut data = [0u8; 14];
        let mut started = false;
        for _ in 0..50 {
            std::thread::sleep(Duration::from_millis(10));
            bus.write_read(BMI323, &[BMI323_DATA], &mut data, ticks())?;
            let gyro = [8, 10, 12].map(|at| i16::from_le_bytes([data[at], data[at + 1]]));
            if !gyro.contains(&NO_SAMPLE) {
                started = true;
                break;
            }
        }
        anyhow::ensure!(started, "the BMI323's gyro never left its start-up");
        let mut effective = [0u8; 1];
        bus.write_read(BMP581, &[BMP581_EFFECTIVE], &mut effective, ticks())?;
        anyhow::ensure!(
            effective[0] & 0x80 != 0,
            "the BMP581 refused 100 Hz at x4 (OSR_EFF {:#04x})",
            effective[0]
        );
        write16(&mut bus, BMI323_FIFO_CONF)?;
        write16(&mut bus, BMI323_FIFO_FLUSH)?;
        let mut sensors = Sensors { bus, last_time: None };
        let pressure = sensors.live(BMP581_PRESSURE)?;
        let temperature = sensors.temperature()?;
        Ok((sensors, pressure, temperature))
    }

    /// A live 24-bit BMP581 reading at `register` (pressure or temperature), raw.
    fn live(&mut self, register: u8) -> Result<i32, EspError> {
        let mut bytes = [0u8; 3];
        self.bus.write_read(BMP581, &[register], &mut bytes, ticks())?;
        Ok(i32::from(bytes[0]) | i32::from(bytes[1]) << 8 | i32::from(bytes[2]) << 16)
    }

    /// The live temperature, raw.
    ///
    /// Errors: the bus failed.
    pub fn temperature(&mut self) -> Result<i32, EspError> {
        self.live(BMP581_TEMPERATURE)
    }

    /// Both FIFOs drained: every IMU frame queued (in bursts of [`BURST_FRAMES`]) and every pressure.
    ///
    /// Errors: the bus failed part-way: the BMI323's FIFO is flushed so the next drain starts on a frame boundary
    /// (what this drain read so far is lost with it).
    pub fn drain(&mut self) -> Result<Drained, EspError> {
        let result = self.drain_inner();
        if result.is_err() {
            let _ = write16(&mut self.bus, BMI323_FIFO_FLUSH);
            self.last_time = None;
        }
        result
    }

    /// [`Sensors::drain`]'s reads.
    fn drain_inner(&mut self) -> Result<Drained, EspError> {
        let mut drained = Drained::default();
        let mut level = [0u8; 4];
        self.bus.write_read(BMI323, &[BMI323_FIFO_FILL], &mut level, ticks())?;
        let words = (u16::from_le_bytes([level[2], level[3]]) & 0x07FF) as usize;
        drained.overflowed = words + FRAME_WORDS > FIFO_WORDS;
        let mut queued = words / FRAME_WORDS;
        let mut buffer = vec![0u8; 2 + BURST_FRAMES * FRAME_WORDS * 2];
        while queued > 0 {
            let count = queued.min(BURST_FRAMES);
            let length = 2 + count * FRAME_WORDS * 2;
            self.bus
                .write_read(BMI323, &[BMI323_FIFO_DATA], &mut buffer[..length], ticks())?;
            for frame in buffer[2..length].as_chunks::<{ FRAME_WORDS * 2 }>().0 {
                let word = |index: usize| i16::from_le_bytes([frame[2 * index], frame[2 * index + 1]]);
                let time = u16::from_le_bytes([frame[12], frame[13]]);
                let step = self.last_time.map_or(1, |last| {
                    let counts = time.wrapping_sub(last);
                    u32::from((counts + TIME_PER_FRAME / 2) / TIME_PER_FRAME).max(1)
                });
                self.last_time = Some(time);
                drained.frames.push(Frame {
                    imu: [word(0), word(1), word(2), word(3), word(4), word(5)],
                    step,
                });
            }
            queued -= count;
        }
        let mut count = [0u8; 1];
        self.bus.write_read(BMP581, &[BMP581_FIFO_COUNT], &mut count, ticks())?;
        let waiting = usize::from(count[0] & 0x3F).min(BMP581_FIFO_DEPTH);
        if waiting > 0 {
            let mut bytes = vec![0u8; 3 * waiting];
            self.bus.write_read(BMP581, &[BMP581_FIFO_DATA], &mut bytes, ticks())?;
            drained.pressures = bytes
                .as_chunks::<3>()
                .0
                .iter()
                .map(|frame| i32::from(frame[0]) | i32::from(frame[1]) << 8 | i32::from(frame[2]) << 16)
                .collect();
        }
        Ok(drained)
    }
}
