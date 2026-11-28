//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The console: a USB CDC-ACM serial port the host opens as /dev/ttyACM*, serviced in USBCTRL_IRQ, so the measured
//! loops run without polling it themselves. A line waits for the host to take it, and is dropped after 100 ms when
//! nobody reads (a run goes on without a host; its dump repeats). A host that sets 1200 baud and drops DTR (the
//! Arduino/Pico convention) reboots the board into BOOTSEL, for the next flash (flash.sh).

use core::cell::RefCell;

use critical_section::Mutex;
use rp235x_hal as hal;
use usb_device::UsbError;
use usb_device::class_prelude::UsbBusAllocator;
use usb_device::prelude::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbVidPid};
use usbd_serial::SerialPort;

use hal::pac::{self, interrupt};

/// The bus, set once by [`start`] before the interrupt that uses it is unmasked.
static mut BUS: Option<UsbBusAllocator<hal::usb::UsbBus>> = None;

/// The device and its serial class, shared between the writer and the interrupt.
static PORT: Mutex<RefCell<Option<Port>>> = Mutex::new(RefCell::new(None));

/// The USB serial number: the chip's id from OTP, as hex.
static mut SERIAL: [u8; 16] = *b"0000000000000000";

/// How long a line waits for the host before it is dropped, µs.
const STALL_US: u32 = 100_000;

/// The USB device and its CDC-ACM port.
struct Port {
    /// The device.
    device: UsbDevice<'static, hal::usb::UsbBus>,
    /// The serial class.
    serial: SerialPort<'static, hal::usb::UsbBus>,
}

/// TIMER0's µs, low 32 bits.
pub fn micros() -> u32 {
    // SAFETY: a read of TIMER0's raw low count, which nothing writes.
    unsafe { (*pac::TIMER0::ptr()).timerawl().read().bits() }
}

/// The chip id (OTP CHIPID0..3, 16 bits a row) as 16 hex digits; zeros where a row does not read.
fn chip_id() -> [u8; 16] {
    let mut text = [b'0'; 16];
    for row in 0..4 {
        let word = hal::otp::read_raw_word(row).map_or(0, |word| word & 0xFFFF);
        for digit in 0..4 {
            let nibble = (word >> (12 - 4 * digit)) & 0xF;
            text[(3 - row) * 4 + digit] = b"0123456789abcdef"[nibble as usize];
        }
    }
    text
}

/// The USB serial device up on `usb`, its interrupt unmasked.
pub fn start(usb: pac::USB, dpram: pac::USB_DPRAM, clock: hal::clocks::UsbClock, resets: &mut pac::RESETS) {
    let bus = UsbBusAllocator::new(hal::usb::UsbBus::new(usb, dpram, clock, true, resets));
    // SAFETY: written once here, before the interrupt that reads PORT (and through it the bus) is unmasked.
    let (bus, serial_number): (&'static UsbBusAllocator<_>, &'static str) = unsafe {
        let serial = &mut *core::ptr::addr_of_mut!(SERIAL);
        *serial = chip_id();
        (
            (*core::ptr::addr_of_mut!(BUS)).insert(bus),
            core::str::from_utf8(serial).unwrap_or("coludo_bench"),
        )
    };
    let serial = SerialPort::new(bus);
    let strings = StringDescriptors::default()
        .manufacturer("Coludo")
        .product("coludo_bench")
        .serial_number(serial_number);
    let Ok(builder) = UsbDeviceBuilder::new(bus, UsbVidPid(0x16c0, 0x27dd)).strings(&[strings]) else {
        return;
    };
    let device = builder.device_class(usbd_serial::USB_CLASS_CDC).build();
    critical_section::with(|section| PORT.borrow_ref_mut(section).replace(Port { device, serial }));
    // SAFETY: the handler only touches PORT, under its critical section.
    unsafe { cortex_m::peripheral::NVIC::unmask(pac::Interrupt::USBCTRL_IRQ) };
}

/// Wait until the host has the port open (DTR raised), up to `timeout_us`.
pub fn wait_for_host(timeout_us: u32) {
    let start = micros();
    while micros().wrapping_sub(start) < timeout_us {
        let open = critical_section::with(|section| {
            PORT.borrow_ref(section)
                .as_ref()
                .is_some_and(|port| port.device.state() == UsbDeviceState::Configured && port.serial.dtr())
        });
        if open {
            return;
        }
        cortex_m::asm::wfi();
    }
}

/// One line to the host, `\r\n` after it (and the watchdog fed: a run that prints is alive).
pub fn line(text: &str) {
    crate::guard::feed();
    write(text.as_bytes());
    write(b"\r\n");
}

/// `bytes` to the host as it takes them; the rest dropped when it takes nothing for [`STALL_US`].
fn write(mut bytes: &[u8]) {
    let mut since = micros();
    while !bytes.is_empty() {
        let written = critical_section::with(|section| {
            PORT.borrow_ref_mut(section)
                .as_mut()
                .map(|port| port.serial.write(bytes))
        });
        match written {
            Some(Ok(count)) if count > 0 => {
                bytes = &bytes[count..];
                since = micros();
            }
            Some(Ok(_) | Err(UsbError::WouldBlock)) => {
                if micros().wrapping_sub(since) > STALL_US {
                    return;
                }
            }
            _ => return,
        }
    }
}

#[interrupt]
fn USBCTRL_IRQ() {
    critical_section::with(|section| {
        let mut port = PORT.borrow_ref_mut(section);
        let Some(port) = port.as_mut() else {
            return;
        };
        if port.device.poll(&mut [&mut port.serial]) {
            // input is not a thing this program reads
            let mut sink = [0u8; 64];
            let _ = port.serial.read(&mut sink);
        }
        if port.serial.line_coding().data_rate() == 1200 && !port.serial.dtr() {
            crate::guard::abandon();
            hal::reboot::reboot(
                hal::reboot::RebootKind::BootSel {
                    picoboot_disabled: false,
                    msd_disabled: false,
                },
                hal::reboot::RebootArch::Normal,
            );
        }
    });
}
