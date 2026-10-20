//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The test I2C bus (doc/specs/proper.md "Buses", P4): the shared bus layer's port 0 (src/avionics/buses, the flight
//! firmware's own rules) on wire 4 (SDA, D10) and wire 5 (SCL, D9), the C6's pull-ups off (the board's 2.2 kOhm
//! carry the lines). It is made at its first use while the bus is `i2c`, and made again after any release (a bus
//! change or an ALERT floated its pads under it).
//!
//! The probe: the lines (a low one gets the 9-clock clear and is reported), two scans at 100 kHz, the read-only id
//! reads of crates/proper_ui::probe for every address that answered both. The straps: SDO (wire 6) driven low, then
//! high, two scans at each, then floating: the parts read the strap at every transaction (an LSM6DSO32 moved between
//! 0x6A and 0x6B with no replug), so nothing is unplugged. validate and tune (P5): a part on its
//! flight driver (crates/proper_ui::validate), at the fleet's clock or up the ladder, each a retune of the port (so a
//! wedge cure drops back to the port's own clock), the port's own clock again after.

use buses::i2c::{I2cError, I2cPort};
use buses::spi::{SpiBus, SpiError, SpiHandle, SpiLines};
use embedded_hal::i2c::{ErrorType, I2c, Operation};
use embedded_hal::spi::SpiDevice;
use esp_idf_svc::hal::delay::{Delay, TickType};
use esp_idf_svc::hal::gpio::AnyIOPin;
use esp_idf_svc::hal::uart::{UART1, UartConfig, UartDriver};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys;
use proper_ui::probe::{Report, STEADY_READS, WANDER_TRIES, both, identify};
use proper_ui::probe::{SpiReport, identify_spi};
use proper_ui::uart::{self, Heard, Listener, UartReport};
use proper_ui::validate::Validation as PartValidation;
use proper_ui::validate::{self, Part, Runs, SpiPart, Step, Validation, Verdict, Wire9};

use crate::pins::{Pull, drive_pad, float_pad};
use crate::wires;

/// SDO: wire 6, the dual-mode parts' address strap.
const SDO: i32 = 19;

/// The UART's TX, wire 4 (to the part's RX).
const TX: i32 = 18;

/// The UART's RX, wire 5 (from the part's TX).
const RX: i32 = 20;

/// The UART's receive buffer, bytes: a NAV-SAT with 30 satellites, or 4 s of NMEA at 9600, without a read.
const UART_BUFFER: usize = 4096;

/// A UART read's wait, ms: a listen loops on it.
const UART_READ_MS: u64 = 50;

/// The pause between two polls, ms (the drivers' send gap: the module parses one before the next).
const POLL_GAP: std::time::Duration = std::time::Duration::from_millis(80);

/// How long a module takes to re-open its port after a port frame (the flight bring-up's PORT_SETTLE_MS).
const PORT_SETTLE: std::time::Duration = std::time::Duration::from_millis(100);

/// Wire 8's GPIO (INT, ALERT).
const LINE: i32 = wires::GPIOS[4];

/// Wire 9's GPIO (XSHUT, RST): driven high (released) while the I2C port lives, as the fleet drives a laser's XSHUT;
/// a floating XSHUT with a weak pull-up (MEASURED on a VL53L4CX module: proper's 45 kOhm pull-down wins) shuts the part
/// down at a touch.
const XSHUT: i32 = wires::GPIOS[5];

/// A VL53's boot after XSHUT goes high, with margin (the datasheet's 1.2 ms).
const XSHUT_BOOT: std::time::Duration = std::time::Duration::from_millis(3);

/// How long a wire driven low settles before the other is read for a bridge: the 2.2 kOhm pull-up into a cable's
/// ~100 pF takes well under a microsecond.
const BRIDGE_SETTLE: std::time::Duration = std::time::Duration::from_micros(100);

/// Wire 8 and proper's own 3.3 V reading, as a part's self-test sees them ([`validate::Bench`]): wire 8 is read with
/// the C6's pull-up on (an open-drain ALERT idles high), and floats with no pull again after.
struct Wire8 {
    /// proper's 3.3 V reading when the action began, mV.
    supply_mv: Option<i32>,
    /// Whether wire 8's pull-up is on.
    pulled: bool,
}

impl validate::Bench for Wire8 {
    fn line(&mut self) -> Result<bool, String> {
        if !self.pulled {
            float_pad(LINE, Pull::Up)?;
            self.pulled = true;
        }
        // SAFETY: a plain level read of a pad this action floated.
        Ok(unsafe { sys::gpio_get_level(LINE) } == 1)
    }

    fn supply_mv(&self) -> Option<i32> {
        self.supply_mv
    }
}

impl Drop for Wire8 {
    /// Wire 8 floating with no pull again.
    fn drop(&mut self) {
        if self.pulled
            && let Err(error) = float_pad(LINE, Pull::None)
        {
            log::warn!("test bus :: wire 8 not floated: {error}");
        }
    }
}

/// The straps' two scans: the addresses with SDO low, then with it high.
pub type Straps = (Vec<u8>, Vec<u8>);

/// The wait after SDO changes level, before its scans (the pad and the part's input settle in microseconds).
const STRAP_SETTLE: std::time::Duration = std::time::Duration::from_millis(2);

/// SPI on the test wires: SCK wire 5, MOSI wire 4, MISO wire 6 (CS wire 7: [`CS`]).
const SPI_LINES: SpiLines = SpiLines {
    sck: 20,
    mosi: 18,
    miso: 19,
};

/// The chip select: wire 7 (the board's 47 kOhm holds it high).
const CS: u8 = 17;

/// The SPI probe's clock and mode (the spec: 1 MHz, mode 3), and SPI's until `spi speed`.
pub const SPI_PROBE_HZ: u32 = 1_000_000;

/// The SPI mode until `spi speed`.
const SPI_MODE: u8 = 3;

/// The I2C controller's SCL output in the C6's GPIO matrix (gpio_sig_map.h `I2CEXT0_SCL_OUT_IDX`).
const SCL_OUT_SIGNAL: u32 = 45;

/// SPI2's output lines a watch can record: the name, the GPIO, the matrix signal (gpio_sig_map.h FSPICLK_OUT_IDX,
/// FSPID_OUT_IDX, FSPICS0_OUT_IDX).
pub const SPI_WATCHED: [(&str, u8, u32); 3] = [("sck", 20, 63), ("mosi", 18, 65), ("cs", 17, 68)];

/// The SPI device on CS wire 7 and the clock it was made at, Hz.
type Device = (SpiHandle, u32);

/// A watched SPI frame: the line's levels (12.5 ns ticks) and the bytes read back.
pub type Watched = (Vec<(bool, u32)>, Vec<u8>);

/// How long the clock's reception may wait for the round it watches, ms.
const CLOCK_WAIT_MS: u32 = 50;

/// The HP I2C controller.
const PORT: u8 = 0;

/// SDA: wire 4.
const SDA: u8 = 18;

/// SCL: wire 5.
const SCL: u8 = 20;

/// The probe's clock, Hz.
pub const PROBE_HZ: u32 = 100_000;

/// The microsecond clock the drivers judge freshness by.
pub(crate) fn now_us() -> u64 {
    // SAFETY: a plain read of IDF's microsecond timer.
    unsafe { sys::esp_timer_get_time() as u64 }
}

/// The test port as a running action's drivers see it ([`TestBus::guarded`]): once the wires are released (an ALERT,
/// a bus change) every transfer is refused at once without reaching the bus layer, so the action ends in microseconds
/// instead of timing out on floated pads and wedging the port again and again.
pub struct Guarded<'a> {
    /// The port.
    port: &'a mut I2cPort,
    /// [`wires::releases`] when the action began.
    armed: u32,
}

impl ErrorType for Guarded<'_> {
    type Error = I2cError;
}

impl I2c for Guarded<'_> {
    /// The port's transfer while the wires are the action's; a refusal (`ESP_ERR_INVALID_STATE`) after a release.
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), I2cError> {
        if wires::releases() != self.armed {
            return Err(I2cError::Driver(sys::ESP_ERR_INVALID_STATE));
        }
        self.port.transaction(address, operations)
    }
}

/// The SPI device as a running action's drivers see it ([`TestBus::spi_device`]): refused at once after a release,
/// as [`Guarded`] is.
pub struct GuardedSpi<'a> {
    /// The device on CS wire 7.
    handle: &'a mut SpiHandle,
    /// [`wires::releases`] when the action began.
    armed: u32,
}

impl embedded_hal::spi::ErrorType for GuardedSpi<'_> {
    type Error = SpiError;
}

impl SpiDevice for GuardedSpi<'_> {
    /// The device's frame while the wires are the action's; a refusal after a release.
    fn transaction(&mut self, operations: &mut [embedded_hal::spi::Operation<'_, u8>]) -> Result<(), SpiError> {
        if wires::releases() != self.armed {
            return Err(SpiError::Driver(sys::ESP_ERR_INVALID_STATE));
        }
        self.handle.transaction(operations)
    }
}

/// What a tune found.
pub struct Tuned {
    /// The verdict.
    pub verdict: Verdict,
    /// Why, in a few words.
    pub reason: String,
    /// The result page's lines.
    pub lines: Vec<String>,
    /// The steps as they ran.
    pub steps: Vec<Step>,
}

/// The test wires' bus peripherals: the I2C port or SPI2, never both (each takes wires 4 and 5), each with the release
/// it was made after.
pub struct TestBus {
    /// The port and [`wires::releases`] when it was made.
    port: Option<(I2cPort, u32)>,
    /// SPI2 on the test wires, its device on CS wire 7 (made on first use), and the release it was opened after.
    spi: Option<(SpiBus, Option<Device>, u32)>,
    /// The SPI clock (`spi speed`), Hz.
    spi_hz: u32,
    /// The SPI mode (`spi speed`), 0..=3.
    spi_mode: u8,
    /// UART1 on the test wires (TX wire 4, RX wire 5; swapped when crossed), made on first use, the release it was
    /// made after, and whether it is crossed.
    uart: Option<(UartDriver<'static>, u32, bool)>,
    /// Whether the UART runs crossed (RX on wire 4, TX on wire 5): the probe found the part's TX on wire 4.
    uart_crossed: bool,
    /// The module the last UART probe named, and whether it is a u-blox (it answered MON-VER).
    uart_module: Option<(String, bool)>,
    /// The UART rate (`uart speed`; the probe's found rate after a probe).
    uart_baud: u32,
    /// The plug-in an SD card answered in ([`proper_ui::power::Meter::plugged_at`]): the card stays in SPI mode
    /// until its unplug, answering the sensors' id reads with its own bytes, so the probe asks it first.
    card_plug: Option<u32>,
    /// The clock the port runs at (`i2c speed`), Hz.
    clock_hz: u32,
    /// [`wires::releases`] when the action now running began ([`TestBus::begin`]): a release since stops it.
    armed: u32,
}

impl Default for TestBus {
    fn default() -> TestBus {
        TestBus::new()
    }
}

impl TestBus {
    /// No port yet.
    pub fn new() -> TestBus {
        TestBus {
            port: None,
            spi: None,
            spi_hz: SPI_PROBE_HZ,
            spi_mode: SPI_MODE,
            uart: None,
            uart_baud: uart::RATES[0],
            uart_crossed: false,
            uart_module: None,
            card_plug: None,
            clock_hz: PROBE_HZ,
            armed: wires::releases(),
        }
    }

    /// The port, made on first use or again after a release.
    ///
    /// Errors: the driver refused the port.
    pub fn port(&mut self) -> Result<&mut I2cPort, String> {
        self.armed()?;
        self.close_spi();
        self.close_uart();
        let releases = wires::releases();
        if let Some((_, made)) = &self.port
            && *made != releases
            && let Some((stale, _)) = self.port.take()
        {
            stale.delete();
        }
        if self.port.is_none() {
            let port = I2cPort::create(PORT, SDA, SCL, self.clock_hz, false)
                .map_err(|error| format!("the test port: {error}"))?;
            self.port = Some((port, releases));
            drive_pad(XSHUT, true)?;
            std::thread::sleep(XSHUT_BOOT);
        }
        match &mut self.port {
            Some((port, _)) => Ok(port),
            None => Err("the test port is gone".into()),
        }
    }

    /// The clock for the transfers after (100 kHz .. 1 MHz).
    ///
    /// Errors: the handles could not be made at it.
    pub fn speed(&mut self, clock_hz: u32) -> Result<(), String> {
        self.clock_hz = clock_hz;
        self.port()?
            .configure(clock_hz)
            .map_err(|error| format!("{clock_hz} Hz: {error}"))
    }

    /// The lines' levels: SDA, SCL.
    fn lines() -> (bool, bool) {
        // SAFETY: plain level reads of the test wires' pads (the port's open-drain keeps their inputs on).
        unsafe {
            (
                sys::gpio_get_level(i32::from(SDA)) == 1,
                sys::gpio_get_level(i32::from(SCL)) == 1,
            )
        }
    }

    /// One scan: the addresses that answered.
    ///
    /// Errors: the bus failed four probes in a row (stuck or shorted).
    pub fn scan(&mut self) -> Result<Vec<u8>, String> {
        let addresses = self
            .port()?
            .scan()
            .map_err(|error| format!("the scan stopped: {error}"))?;
        Ok(addresses.iter().collect())
    }

    /// SDO (wire 6) driven to `level`, or floating (None, always allowed).
    ///
    /// Errors: the wires were released since the action began, or IDF refused the pad.
    pub fn strap(&mut self, level: Option<bool>) -> Result<(), String> {
        match level {
            Some(level) => {
                self.armed()?;
                drive_pad(SDO, level)
            }
            None => float_pad(SDO, Pull::None),
        }
    }

    /// An action begins: a release from here on (an ALERT, a bus change) stops it at its next transfer, and the port is
    /// made again only by the next action.
    pub fn begin(&mut self) {
        self.armed = wires::releases();
    }

    /// The port for the running action's drivers, refusing every transfer after a release.
    ///
    /// Errors: a release since [`TestBus::begin`], or the port could not be made.
    fn guarded(&mut self) -> Result<Guarded<'_>, String> {
        let armed = self.armed;
        Ok(Guarded {
            port: self.port()?,
            armed,
        })
    }

    /// The wires as the action found them; a release since floated them, and the stale peripherals go.
    ///
    /// Errors: a release since [`TestBus::begin`].
    fn armed(&mut self) -> Result<(), String> {
        if wires::releases() == self.armed {
            return Ok(());
        }
        self.delete_port();
        self.close_spi();
        self.close_uart();
        Err("the wires were released (an alert, a bus change): stopped".into())
    }

    /// The I2C port deleted, its pads floating again (IDF's teardown may leave a pull-up on).
    fn delete_port(&mut self) {
        if let Some((port, _)) = self.port.take() {
            port.delete();
            let _ = wires::float_all();
        }
    }

    /// UART1 deleted, its pads floating again.
    fn close_uart(&mut self) {
        if self.uart.take().is_some() {
            let _ = wires::float_all();
        }
    }

    /// UART1 at `baud` for the running action, made on first use or again after a release (the I2C port and SPI2
    /// closed first).
    ///
    /// Errors: a release since [`TestBus::begin`], or the driver refused.
    pub fn uart(&mut self, baud: u32) -> Result<&UartDriver<'static>, String> {
        self.armed()?;
        self.delete_port();
        self.close_spi();
        let releases = wires::releases();
        let crossed = self.uart_crossed;
        if self
            .uart
            .as_ref()
            .is_some_and(|(_, made, made_crossed)| *made != releases || *made_crossed != crossed)
        {
            self.close_uart();
        }
        if self.uart.is_none() {
            let config = UartConfig::default().baudrate(Hertz(baud)).rx_fifo_size(UART_BUFFER);
            // SAFETY: UART1 and wires 4 and 5 are the test bus's while the bus is uart: its I2C port and SPI2 are
            // closed above, and the driver is dropped at the next release or bus use.
            let (tx, rx) = if crossed { (RX, TX) } else { (TX, RX) };
            let (uart1, tx, rx) = unsafe { (UART1::steal(), AnyIOPin::steal(tx as u8), AnyIOPin::steal(rx as u8)) };
            let driver = UartDriver::new(
                uart1,
                tx,
                rx,
                Option::<AnyIOPin>::None,
                Option::<AnyIOPin>::None,
                &config,
            )
            .map_err(|error| format!("uart1: {error}"))?;
            self.uart = Some((driver, releases, crossed));
        }
        let Some((driver, _, _)) = &self.uart else {
            return Err("uart1 is gone".into());
        };
        driver
            .change_baudrate(Hertz(baud))
            .map_err(|error| format!("uart1 at {baud}: {error}"))?;
        Ok(driver)
    }

    /// Everything UART1 receives at `baud` for `ms`, counted ([`proper_ui::uart::Listener`]); what was waiting before
    /// is dropped when `fresh`.
    ///
    /// Errors: as [`TestBus::uart`].
    pub fn uart_listen(&mut self, baud: u32, ms: u32, fresh: bool) -> Result<(Heard, Vec<u8>), String> {
        let driver = self.uart(baud)?;
        if fresh {
            let _ = driver.clear_rx();
        }
        let mut listener = Listener::new();
        let mut kept = Vec::new();
        let mut buffer = [0u8; 256];
        let wait = TickType::new_millis(UART_READ_MS).ticks();
        let until = std::time::Instant::now() + std::time::Duration::from_millis(u64::from(ms));
        while std::time::Instant::now() < until {
            let count = driver.read(&mut buffer, wait).unwrap_or(0);
            listener.push(&buffer[..count]);
            if kept.len() < UART_BUFFER {
                kept.extend_from_slice(&buffer[..count]);
            }
        }
        self.armed()?;
        Ok((listener.finish(), kept))
    }

    /// `ms` of what UART1 receives at `baud`, every sentence through the flight GNSS engine as well (validate's read).
    ///
    /// Errors: as [`TestBus::uart`].
    fn uart_read(&mut self, baud: u32, ms: u32) -> Result<Heard, String> {
        let driver = self.uart(baud)?;
        let mut listener = Listener::with_engine();
        let mut buffer = [0u8; 256];
        let wait = TickType::new_millis(UART_READ_MS).ticks();
        let until = std::time::Instant::now() + std::time::Duration::from_millis(u64::from(ms));
        while std::time::Instant::now() < until {
            let count = driver.read(&mut buffer, wait).unwrap_or(0);
            listener.push_at(&buffer[..count], now_us());
        }
        self.armed()?;
        Ok(listener.finish())
    }

    /// validate on the UART (doc/specs/proper.md "validate"): the probe (the rate, the crossing, the module), then the
    /// module's flight setup at the fleet's rate (its driver's frames with their gap; never a save), on a u-blox the
    /// NAV5 poll, the answers heard, then [`uart::VALIDATE_MS`] of its output through the flight engine; the module's
    /// name and the verdict.
    ///
    /// Errors: a release since the action began, the driver refused, nothing to set up (silent, unnamed, or a module
    /// with no setup here).
    pub fn uart_validate(&mut self) -> Result<(String, PartValidation), String> {
        let probe = self.uart_probe()?;
        let module = probe.module().ok_or("no module named: nothing to set up")?;
        let rate = probe.rate.ok_or(format!("{module} sends nothing: nothing to read"))?;
        let setup = uart::flight_setup(&module).ok_or(format!("no flight setup for {module} here"))?;
        let mut at = rate;
        if let Some((frame, baud)) = &setup.port
            && *baud != at
        {
            // the port raised as the flight bring-up raises it: the frame at the module's rate, drained, the module
            // given time to re-open its port, then the UART at the new rate
            self.uart_send(at, frame)?;
            std::thread::sleep(PORT_SETTLE);
            at = *baud;
        }
        self.uart_baud = at;
        let _ = self.uart(at)?.clear_rx();
        for frame in &setup.frames {
            self.uart_send(at, frame)?;
            std::thread::sleep(std::time::Duration::from_millis(u64::from(setup.gap_ms)));
        }
        if probe.polled.version.is_some() {
            self.uart_send(at, &uart::navigation_poll())?;
        }
        let answered = self.uart_listen(at, uart::LISTEN_MS, false)?.0;
        let read = self.uart_read(at, uart::VALIDATE_MS)?;
        let validation = uart::validation(&module, &probe, &setup, &answered, &read);
        Ok((module, validation))
    }

    /// `ms` of what UART1 receives at the rate the probe or validate left (`uart speed`'s), into `listener` (the sky
    /// view's, its flight engine kept across reads).
    ///
    /// Errors: as [`TestBus::uart`].
    pub fn uart_feed(&mut self, listener: &mut Listener, ms: u32) -> Result<(), String> {
        let driver = self.uart(self.uart_baud)?;
        let mut buffer = [0u8; 256];
        let wait = TickType::new_millis(UART_READ_MS).ticks();
        let until = std::time::Instant::now() + std::time::Duration::from_millis(u64::from(ms));
        while std::time::Instant::now() < until {
            let count = driver.read(&mut buffer, wait).unwrap_or(0);
            listener.push_at(&buffer[..count], now_us());
        }
        self.armed()
    }

    /// The module the last UART probe named, and whether it is a u-blox.
    pub fn uart_module(&self) -> Option<(String, bool)> {
        self.uart_module.clone()
    }

    /// The UART rate the console's sends and listens run at.
    pub fn uart_baud(&self) -> u32 {
        self.uart_baud
    }

    /// `uart speed`: the rate for the sends and listens after.
    pub fn uart_speed(&mut self, baud: u32) {
        self.uart_baud = baud;
    }

    /// `bytes` sent on UART1 at `baud`, and their leaving waited for.
    ///
    /// Errors: as [`TestBus::uart`], or the write failed.
    pub fn uart_send(&mut self, baud: u32, bytes: &[u8]) -> Result<(), String> {
        let driver = self.uart(baud)?;
        driver.write(bytes).map_err(|error| format!("uart1: {error}"))?;
        let _ = driver.wait_tx_done(TickType::new_millis(500).ticks());
        Ok(())
    }

    /// The UART probe (doc/specs/proper.md "UART (GNSS)"): a listen at each rate until checksum-valid traffic comes;
    /// silent at every rate, the same again with RX and TX swapped (a part whose TX is on wire 4 is named, and its
    /// crossing reported); then the polls at that rate (u-blox MON-VER and MON-HW, CASIC PCAS06) and a listen for their
    /// answers; silent everywhere, MON-VER and MON-HW at 9600.
    ///
    /// Errors: a release since the action began, or the driver refused.
    pub fn uart_probe(&mut self) -> Result<UartReport, String> {
        let mut report = UartReport::default();
        'passes: for crossed in [false, true] {
            self.uart_crossed = crossed;
            for rate in uart::RATES {
                let (heard, _) = self.uart_listen(rate, uart::LISTEN_MS, true)?;
                if heard.valid() {
                    report.rate = Some(rate);
                    report.listened = heard;
                    report.crossed = crossed;
                    break 'passes;
                }
            }
        }
        self.uart_crossed = report.crossed;
        let at = report.rate.unwrap_or(uart::RATES[0]);
        let polls = if report.rate.is_some() {
            uart::polls()
        } else {
            uart::silent_polls()
        };
        let _ = self.uart(at)?.clear_rx();
        for poll in polls {
            self.uart_send(at, &poll)?;
            std::thread::sleep(POLL_GAP);
        }
        report.polled = self.uart_listen(at, uart::LISTEN_MS, false)?.0;
        self.uart_baud = at;
        self.uart_module = report.module().map(|module| (module, report.polled.version.is_some()));
        Ok(report)
    }

    /// SPI2 freed, its device first, the pads floating again (`spi_bus_free` resets them with the pull-up on).
    fn close_spi(&mut self) {
        if let Some((bus, handle, _)) = self.spi.take() {
            drop(handle);
            if let Err(error) = bus.close() {
                log::warn!("spi :: SPI2 would not close: {error}");
            }
            let _ = wires::float_all();
        }
    }

    /// The SPI device on CS wire 7 for the running action, SPI2 opened on first use or again after a release (the I2C
    /// port deleted first), the device at the SPI clock and mode.
    ///
    /// Errors: a release since [`TestBus::begin`], or the driver refused.
    pub fn spi_device(&mut self) -> Result<GuardedSpi<'_>, String> {
        self.spi_device_at(self.spi_hz)
    }

    /// The SPI device on CS wire 7 at `clock_hz` (validate's fleet clock, a tune step), made again when its clock
    /// differs; as [`TestBus::spi_device`] otherwise.
    ///
    /// Errors: a release since [`TestBus::begin`], or the driver refused.
    fn spi_device_at(&mut self, clock_hz: u32) -> Result<GuardedSpi<'_>, String> {
        self.armed()?;
        self.delete_port();
        self.close_uart();
        let releases = wires::releases();
        if self.spi.as_ref().is_some_and(|(_, _, made)| *made != releases) {
            self.close_spi();
        }
        if self.spi.is_none() {
            let core = sys::esp_intr_cpu_affinity_t_ESP_INTR_CPU_AFFINITY_AUTO;
            let bus =
                SpiBus::open(SPI_LINES, self.spi_mode, self.spi_hz, core).map_err(|error| format!("spi2: {error}"))?;
            self.spi = Some((bus, None, releases));
        }
        let armed = self.armed;
        let Some((bus, handle, _)) = &mut self.spi else {
            return Err("spi2 is gone".into());
        };
        if handle.as_ref().is_some_and(|(_, made_hz)| *made_hz != clock_hz) {
            // one handle a chip select: the old one leaves first
            *handle = None;
        }
        if handle.is_none() {
            let made = bus
                .handle_at(CS, clock_hz)
                .map_err(|error| format!("cs 7 at {clock_hz} Hz: {error}"))?;
            *handle = Some((made, clock_hz));
        }
        match handle {
            Some((handle, _)) => Ok(GuardedSpi { handle, armed }),
            None => Err("the spi device is gone".into()),
        }
    }

    /// validate on the SPI part `name`: its flight driver's setup, self-test and reads at the fleet's SPI clock;
    /// `supply_mv` is proper's own 3.3 V reading.
    ///
    /// Errors: no SPI driver for the part here, a release since the action began, or a driver refused.
    pub fn validate_spi(&mut self, name: &str, supply_mv: Option<i32>) -> Result<Validation, String> {
        let mut part = SpiPart::new(name).ok_or(format!("no spi driver for {name} here"))?;
        let validation = {
            let mut device = self.spi_device_at(validate::SPI_FLEET_HZ)?;
            validate::validate(
                &mut part,
                &mut device,
                &mut Delay::new_default(),
                &mut now_us,
                &mut Wire8 {
                    supply_mv,
                    pulled: false,
                },
                validate::READS,
            )
        };
        // a release during it: the action stopped, its counts are no verdict
        self.armed()?;
        Ok(validation)
    }

    /// tune on the SPI part `name`: its flight driver's setup at the probe's clock, then [`validate::ROUNDS`] rounds
    /// at each of `steps` (Hz), and one more round with an RMT receiver on SCK: the clock each step really ran.
    ///
    /// Errors: no SPI driver for the part here, a release since the action began, or a driver refused.
    pub fn tune_spi(&mut self, name: &str, steps: &[u32]) -> Result<Tuned, String> {
        let mut part = SpiPart::new(name).ok_or(format!("no spi driver for {name} here"))?;
        let setup = Runs::setup(
            &mut part,
            &mut self.spi_device_at(SPI_PROBE_HZ)?,
            &mut Delay::new_default(),
        );
        if let Err(fault) = setup {
            let reason = format!("setup: {fault}");
            return Ok(Tuned {
                verdict: Verdict::Reject,
                lines: vec![Verdict::Reject.word().into(), reason.clone()],
                reason,
                steps: Vec::new(),
            });
        }
        let mut ran = Vec::with_capacity(steps.len());
        for &clock_hz in steps {
            let tally = validate::step(
                &mut part,
                &mut self.spi_device_at(clock_hz)?,
                &mut Delay::new_default(),
                &mut now_us,
                validate::ROUNDS,
            );
            let measured_hz = self.measure_sck(&mut part, clock_hz);
            ran.push(Step {
                clock_hz,
                tally,
                wedges: 0,
                measured_hz,
            });
        }
        self.armed()?;
        let (verdict, reason, lines) = validate::tune_report(&ran, validate::SPI_FLEET_HZ);
        Ok(Tuned {
            verdict,
            reason,
            lines,
            steps: ran,
        })
    }

    /// The SCK one round of `part`'s reads runs at, asked `clock_hz`: an RMT receiver on SCK around the round, SPI2
    /// closed after (the receiver's teardown resets the pad); None when nothing usable came (the RMT's 50 ns filter
    /// takes a half period under it: past ~10 MHz).
    fn measure_sck(&mut self, part: &mut SpiPart, clock_hz: u32) -> Option<u32> {
        let (_, gpio, signal) = SPI_WATCHED[0];
        let levels = {
            let mut device = self.spi_device_at(clock_hz).ok()?;
            crate::pins::receive_around(i32::from(gpio), signal, false, CLOCK_WAIT_MS, || {
                validate::step(part, &mut device, &mut Delay::new_default(), &mut now_us, 1);
            })
        };
        self.close_spi();
        proper_ui::pins::clock_hz(&levels.ok()?, 12.5).map(|hz| hz as u32)
    }

    /// The SD card's init on the test wires (crate::sd_card), SPI2 handed over: the I2C port and the test bus's own
    /// SPI2 go first. A card that answers is remembered for the plug-in `plug`.
    ///
    /// Errors: a release since the action began, or no card answered.
    pub fn sd_identify(&mut self, plug: Option<u32>) -> Result<proper_ui::sd::Card, String> {
        self.armed()?;
        self.delete_port();
        self.close_spi();
        self.close_uart();
        let card = crate::sd_card::identify()?;
        self.card_plug = plug;
        Ok(card)
    }

    /// Whether an SD card answered in the plug-in `plug` (the part drawing now).
    pub fn card_seen(&self, plug: Option<u32>) -> bool {
        plug.is_some() && self.card_plug == plug
    }

    /// validate's card check (crate::sd_card), SPI2 handed over as for [`TestBus::sd_identify`].
    ///
    /// Errors: a release since the action began, no card, no FAT, or a read or write failed.
    pub fn sd_check(&mut self) -> Result<proper_ui::sd::CardCheck, String> {
        self.armed()?;
        self.delete_port();
        self.close_spi();
        self.close_uart();
        let checked = crate::sd_card::check();
        self.armed()?;
        checked
    }

    /// The card ladder (crate::sd_card), SPI2 handed over as for [`TestBus::sd_identify`].
    ///
    /// Errors: a release since the action began, or the reference could not be written.
    pub fn sd_ladder(&mut self, steps_hz: &[u32]) -> Result<Vec<crate::sd_card::Rung>, String> {
        self.armed()?;
        self.delete_port();
        self.close_spi();
        self.close_uart();
        let rungs = crate::sd_card::ladder(steps_hz);
        self.armed()?;
        rungs
    }

    /// One frame of `bytes` with an RMT receiver on SPI's output line `line` ([`SPI_WATCHED`]): that line's levels
    /// (12.5 ns ticks) and what came back; SPI2 closed after (the receiver's teardown resets the pad).
    ///
    /// Errors: no such line, a release since the action began, or a driver refused.
    pub fn spi_watch(&mut self, line: &str, bytes: &[u8]) -> Result<Watched, String> {
        let (_, gpio, signal) = SPI_WATCHED
            .iter()
            .find(|(name, _, _)| *name == line)
            .ok_or(format!("no spi line {line}"))?;
        let mut frame = bytes.to_vec();
        let mut transferred = Ok(());
        let levels = {
            let mut device = self.spi_device()?;
            crate::pins::receive_around(i32::from(*gpio), *signal, false, CLOCK_WAIT_MS, || {
                transferred = device
                    .transfer_in_place(&mut frame)
                    .map_err(|error| format!("cs 7: {error}"));
            })
        };
        self.close_spi();
        transferred?;
        Ok((levels?, frame))
    }

    /// The SPI clock and mode for the transfers after: SPI2 closed, reopened at them on the next use.
    pub fn spi_speed(&mut self, clock_hz: u32, mode: u8) {
        self.spi_hz = clock_hz;
        self.spi_mode = mode;
        self.close_spi();
    }

    /// The SPI probe: the id reads on CS wire 7 (the device's first use discards its 16 stale reads first).
    ///
    /// Errors: a release since the action began, or the driver refused.
    pub fn spi_probe(&mut self) -> Result<SpiReport, String> {
        Ok(identify_spi(&mut self.spi_device()?))
    }

    /// One full-duplex frame of `bytes` on CS wire 7: what came back.
    ///
    /// Errors: a release since the action began, or the driver refused.
    pub fn spi_transfer(&mut self, bytes: &[u8]) -> Result<Vec<u8>, String> {
        let mut frame = bytes.to_vec();
        self.spi_device()?
            .transfer_in_place(&mut frame)
            .map_err(|error| format!("cs 7: {error}"))?;
        Ok(frame)
    }

    /// The addresses that answered two scans.
    ///
    /// Errors: a scan stopped.
    pub fn scan_twice(&mut self) -> Result<Vec<u8>, String> {
        let first = self.scan()?;
        let second = self.scan()?;
        Ok(both(&first, &second))
    }

    /// The straps: SDO driven low, two scans, driven high, two scans, then floating; the addresses at each level.
    ///
    /// Errors: IDF refused the pad, or a scan stopped (SDO floats either way).
    pub fn straps(&mut self) -> Result<Straps, String> {
        let scanned = self.strap_scans();
        let floated = self.strap(None);
        let scanned = scanned?;
        floated?;
        Ok(scanned)
    }

    /// The straps' scans, SDO left driven high.
    fn strap_scans(&mut self) -> Result<Straps, String> {
        let mut found = Vec::with_capacity(2);
        for level in [false, true] {
            self.strap(Some(level))?;
            std::thread::sleep(STRAP_SETTLE);
            found.push(self.scan_twice()?);
        }
        let high = found.pop().unwrap_or_default();
        let low = found.pop().unwrap_or_default();
        Ok((low, high))
    }

    /// validate on the part `name` at `address`: its flight driver's setup, self-test and reads at the part's fleet
    /// clock; `supply_mv` is proper's own 3.3 V reading.
    ///
    /// Errors: no driver for the part here, the port could not be made, or not run at that clock.
    pub fn validate(&mut self, name: &str, address: u8, supply_mv: Option<i32>) -> Result<Validation, String> {
        let mut part = Part::new(name, address)
            .ok_or(format!("no driver for {name} here"))?
            .with_xshut(Wire9::new(|high| drive_pad(XSHUT, high)));
        let own_hz = self.clock_hz;
        let mut bus = self.guarded()?;
        let fleet_hz = part.fleet_hz();
        bus.port
            .retune(fleet_hz)
            .map_err(|error| format!("{fleet_hz} Hz: {error}"))?;
        let validation = validate::validate(
            &mut part,
            &mut bus,
            &mut Delay::new_default(),
            &mut now_us,
            &mut Wire8 {
                supply_mv,
                pulled: false,
            },
            validate::READS,
        );
        let _ = bus.port.retune(own_hz);
        // a release during it: the action stopped, its counts are no verdict
        self.armed()?;
        Ok(validation)
    }

    /// tune on the part `name` at `address`: its flight driver's setup at the port's own clock, then
    /// [`validate::ROUNDS`] rounds at each of `steps` (Hz), the wedges the bus layer cured in each counted, and one
    /// more round with an RMT receiver on SCL: the clock the step really ran (the C6 stretches each high by the
    /// line's rise time, so it runs slower than asked).
    ///
    /// Errors: no driver for the part here, the port could not be made, or a step's clock not set.
    pub fn tune(&mut self, name: &str, address: u8, steps: &[u32]) -> Result<Tuned, String> {
        let mut part = Part::new(name, address).ok_or(format!("no driver for {name} here"))?;
        let own_hz = self.clock_hz;
        if let Err(fault) = part.setup(&mut self.guarded()?, &mut Delay::new_default()) {
            let reason = format!("setup: {fault}");
            return Ok(Tuned {
                verdict: Verdict::Reject,
                lines: vec![Verdict::Reject.word().into(), reason.clone()],
                reason,
                steps: Vec::new(),
            });
        }
        let mut ran = Vec::with_capacity(steps.len());
        for &clock_hz in steps {
            let mut bus = self.guarded()?;
            if let Err(error) = bus.port.retune(clock_hz) {
                let _ = bus.port.retune(own_hz);
                return Err(format!("{clock_hz} Hz: {error}"));
            }
            let before = bus.port.figures().wedges;
            let tally = validate::step(
                &mut part,
                &mut bus,
                &mut Delay::new_default(),
                &mut now_us,
                validate::ROUNDS,
            );
            let wedges = bus.port.figures().wedges - before;
            let measured_hz = self.measure_clock(&mut part);
            ran.push(Step {
                clock_hz,
                tally,
                wedges,
                measured_hz,
            });
        }
        let _ = self.port()?.retune(own_hz);
        let (verdict, reason, lines) = validate::tune_report(&ran, part.fleet_hz());
        Ok(Tuned {
            verdict,
            reason,
            lines,
            steps: ran,
        })
    }

    /// The clock one round of `part`'s reads runs at, at the port's present clock: an RMT receiver on SCL around the
    /// round, then the port made again (the receiver's teardown resets the pad); None when nothing usable came.
    fn measure_clock(&mut self, part: &mut Part) -> Option<u32> {
        let speed_hz = self.port.as_ref().map(|(port, _)| port.figures().speed_hz)?;
        let armed = self.armed;
        let levels = {
            let (port, _) = self.port.as_mut()?;
            let mut bus = Guarded { port, armed };
            crate::pins::receive_around(i32::from(SCL), SCL_OUT_SIGNAL, true, CLOCK_WAIT_MS, || {
                validate::step(part, &mut bus, &mut Delay::new_default(), &mut now_us, 1);
            })
        };
        if let Some((port, _)) = self.port.take() {
            port.delete();
        }
        if let Ok(port) = self.port() {
            let _ = port.retune(speed_hz);
        }
        proper_ui::pins::clock_hz(&levels.ok()?, 12.5).map(|hz| hz as u32)
    }

    /// The parts `targets` on their flight drivers, set up for the live view (one that fails its setup is left out).
    ///
    /// Errors: the port could not be made.
    pub fn live_parts(&mut self, targets: &[(&'static str, u8)]) -> Result<Vec<Part>, String> {
        let mut bus = self.guarded()?;
        let mut delay = Delay::new_default();
        Ok(targets
            .iter()
            .filter_map(|(name, address)| Part::new(name, *address))
            .filter_map(|mut part| part.setup(&mut bus, &mut delay).is_ok().then_some(part))
            .collect())
    }

    /// One live read of each part: their lines, one after the other, and the first barometer's pressure, Pa.
    ///
    /// Errors: a release since the action began, or the port could not be made.
    pub fn live(&mut self, parts: &mut [Part]) -> Result<(Vec<String>, Option<f32>), String> {
        let mut bus = self.guarded()?;
        let lines = parts
            .iter_mut()
            .flat_map(|part| part.live(&mut bus, &mut Delay::new_default(), now_us()))
            .collect();
        self.armed()?;
        Ok((lines, parts.iter().find_map(Part::pressure_pa)))
    }

    /// Two scans with SDA and SCL crossed (wire 5 as SDA, wire 4 as SCL): what answers only so is wired the wrong way
    /// round. The crossed port is deleted after and wires 4 and 5 floated (a strap held on wire 6 stays), so the next
    /// transfer makes the port again.
    ///
    /// Errors: the crossed port could not be made, or a scan stopped.
    fn scan_crossed(&mut self) -> Result<Vec<u8>, String> {
        if let Some((port, _)) = self.port.take() {
            port.delete();
        }
        let mut crossed =
            I2cPort::create(PORT, SCL, SDA, PROBE_HZ, false).map_err(|error| format!("the crossed port: {error}"))?;
        let scans = [crossed.scan(), crossed.scan()];
        crossed.delete();
        for gpio in [SDA, SCL] {
            float_pad(i32::from(gpio), Pull::None)?;
        }
        let [first, second] = scans.map(|scan| scan.map(|addresses| addresses.iter().collect::<Vec<u8>>()));
        let (first, second) = (
            first.map_err(|error| format!("the crossed scan stopped: {error}"))?,
            second.map_err(|error| format!("the crossed scan stopped: {error}"))?,
        );
        Ok(both(&first, &second))
    }

    /// Whether SDA and SCL are bridged: the port deleted (the next use makes it again), each wire driven low in turn
    /// and the other read, then both floating on their 2.2 kOhm pull-ups. A bridge reads the other wire low too.
    ///
    /// Errors: IDF refused a pad.
    fn bridged(&mut self) -> Result<bool, String> {
        if let Some((port, _)) = self.port.take() {
            port.delete();
        }
        let (sda, scl) = (i32::from(SDA), i32::from(SCL));
        float_pad(sda, Pull::None)?;
        float_pad(scl, Pull::None)?;
        let mut bridged = false;
        for (driven, read) in [(scl, sda), (sda, scl)] {
            drive_pad(driven, false)?;
            std::thread::sleep(BRIDGE_SETTLE);
            // SAFETY: a level read of a test wire's pad, its input on (float_pad).
            bridged |= unsafe { sys::gpio_get_level(read) } == 0;
            float_pad(driven, Pull::None)?;
        }
        Ok(bridged)
    }

    /// The probe: the lines, two scans, each address that answered both identified; when nothing answered, two scans
    /// with SDA and SCL crossed.
    /// A scan that stops, or two that find nothing, get the bridge check ([`TestBus::bridged`]).
    ///
    /// Errors: the port could not be made, or a scan stopped.
    pub fn probe(&mut self) -> Result<Report, String> {
        let port = self.port()?;
        let mut report = Report::default();
        let (sda, scl) = TestBus::lines();
        if !(sda && scl) {
            report.cleared = true;
            let _ = port.clear();
        }
        (report.sda_high, report.scl_high) = TestBus::lines();
        if !(report.sda_high && report.scl_high) {
            return Ok(report);
        }
        let (first, second) = match (self.scan(), self.scan()) {
            (Ok(first), Ok(second)) => (first, second),
            (Err(why), _) | (_, Err(why)) => {
                if self.bridged()? {
                    report.bridged = true;
                    return Ok(report);
                }
                return Err(why);
            }
        };
        report.found = both(&first, &second);
        report.ghosts = first
            .iter()
            .chain(&second)
            .copied()
            .filter(|address| !report.found.contains(address))
            .collect();
        report.ghosts.sort_unstable();
        report.ghosts.dedup();
        // a part that answers at all on the straight wires is not crossed (a wandering address answers by turns); nothing
        // answering may be a bridge too: with no part on the cable, bridged wires NAK every address rather than stop
        // the scan (MEASURED with the SDP810's cable alone)
        if report.found.is_empty() && report.ghosts.is_empty() {
            if self.bridged()? {
                report.bridged = true;
                return Ok(report);
            }
            report.crossed = self.scan_crossed()?;
        }
        let mut bus = self.guarded()?;
        let mut delay = Delay::new_default();
        report.identities = if report.wandering().is_some() {
            // the part's address changes between transactions: its id read again until a read lands
            report
                .ghosts
                .iter()
                .find_map(|address| {
                    (0..WANDER_TRIES)
                        .map(|_| identify(&mut bus, &mut delay, *address))
                        .find(|identity| identity.part.is_some())
                })
                .into_iter()
                .collect()
        } else {
            let mut identities = Vec::with_capacity(report.found.len());
            for address in report.found.clone() {
                // the id read again: a part that names itself only by turns has a floating address strap
                let reads: Vec<_> = (0..STEADY_READS)
                    .map(|_| identify(&mut bus, &mut delay, address))
                    .collect();
                let named = reads.iter().filter(|identity| identity.part.is_some()).count();
                if named > 0 && named < STEADY_READS {
                    report.unsteady.push((address, named));
                }
                identities.extend(
                    reads
                        .iter()
                        .find(|identity| identity.part.is_some())
                        .or(reads.first())
                        .cloned(),
                );
            }
            identities
        };
        Ok(report)
    }
}
