//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The QMI's two chip selects, beyond what the bootrom set up: the flash's JEDEC id (its maker and size) on chip
//! select 0, and a QSPI PSRAM on chip select 1 -- found by its id on each pin the RP2350 can give XIP_CS1 (GPIO 0, 8,
//! 19, 47; the WeAct RP2350B's footprint is GPIO0, per its MicroPython guide in ~/src/repos/weact-rp2350b-psram-
//! micropython), then set up for XIP as that guide's (Pimoroni's) code does: QPI mode, EBh reads with 6 dummy clocks,
//! 38h writes, the clock divided down to 133 MHz at most, writes enabled. It then reads at 0x11000000 like memory.
//!
//! The direct-mode transfers block XIP on both chip selects, so they run from RAM with interrupts off (the flash
//! cases' rule): the routines touch only the QMI's and XIP_CTRL's registers, with values computed before.

use alloc::format;

use coludo_bench::Report;
use rp235x_hal as hal;

use hal::pac;

use crate::probe::QMI;

/// The pins XIP_CS1 can be on.
const CS1_PINS: [usize; 4] = [0, 8, 19, 47];

/// PSRAM through the XIP cache.
pub const PSRAM_BASE: usize = 0x1100_0000;

/// DIRECT_CSR: direct mode on.
const EN: u32 = 1;
/// DIRECT_CSR: a transfer in progress.
const BUSY: u32 = 1 << 1;
/// DIRECT_CSR: chip select 0 held asserted.
const ASSERT_CS0N: u32 = 1 << 2;
/// DIRECT_CSR: chip select 1 held asserted.
const ASSERT_CS1N: u32 = 1 << 3;
/// DIRECT_CSR: chip select 1 asserted around each transfer.
const AUTO_CS1N: u32 = 1 << 7;
/// DIRECT_CSR: the transmit FIFO is empty.
const TXEMPTY: u32 = 1 << 11;
/// DIRECT_CSR: the clock divisor's field.
const CLKDIV_LSB: u32 = 22;
/// DIRECT_TX: drive the data lines (quad).
const OE: u32 = 1 << 19;
/// DIRECT_TX: four bits a clock.
const QUAD: u32 = 2 << 16;
/// DIRECT_TX: nothing is pushed to the receive FIFO.
const NOPUSH: u32 = 1 << 20;
/// XIP_CTRL CTRL: writes through chip select 1's window.
const WRITABLE_M1: u32 = 1 << 11;
/// XIP_CTRL's CTRL register.
const XIP_CTRL: usize = 0x400c_8000;

/// A register of the QMI.
#[inline(always)]
fn register(offset: usize) -> *mut u32 {
    (QMI + offset) as *mut u32
}

/// Wait for the QMI's direct transfer to finish.
///
/// # Safety
/// Direct mode is on.
#[inline(always)]
unsafe fn settle() {
    // SAFETY: a read of the QMI's direct-mode status.
    while unsafe { core::ptr::read_volatile(register(0x00)) } & BUSY != 0 {}
}

/// One byte out on the direct transmit FIFO, one back.
///
/// # Safety
/// Direct mode is on, a chip select asserted.
#[inline(always)]
unsafe fn exchange(byte: u32) -> u32 {
    // SAFETY: the QMI's direct FIFOs, as the routine's contract says.
    unsafe {
        core::ptr::write_volatile(register(0x04), byte);
        while core::ptr::read_volatile(register(0x00)) & TXEMPTY == 0 {}
        settle();
        core::ptr::read_volatile(register(0x08))
    }
}

/// The flash's JEDEC id (9Fh on chip select 0): maker, type, capacity (log2 bytes).
///
/// # Safety
/// Interrupts off, nothing else using the QMI, nothing running from flash on the other core.
#[inline(never)]
#[unsafe(link_section = ".data.coludo_qmi_flash_id")]
unsafe extern "C" fn flash_id(out: &mut [u8; 3]) {
    // SAFETY: as the function's contract says.
    unsafe {
        let csr = register(0x00);
        core::ptr::write_volatile(csr, 30 << CLKDIV_LSB | EN);
        settle();
        core::ptr::write_volatile(csr, core::ptr::read_volatile(csr) | ASSERT_CS0N);
        let _ = exchange(0x9F);
        out[0] = exchange(0xFF) as u8;
        out[1] = exchange(0xFF) as u8;
        out[2] = exchange(0xFF) as u8;
        core::ptr::write_volatile(csr, core::ptr::read_volatile(csr) & !(ASSERT_CS0N | EN));
    }
}

/// Whatever answers on chip select 1: out of QPI mode first (F5h, quad), then the id (9Fh, serial): the known-good-die
/// byte (0x5D for the ESP-PSRAM64H and the APS6404) and the one after it, whose top bits give the size.
///
/// # Safety
/// As [`flash_id`]; XIP_CS1 is on the pin being tried.
#[inline(never)]
#[unsafe(link_section = ".data.coludo_qmi_psram_id")]
unsafe extern "C" fn psram_id(out: &mut [u8; 2]) {
    // SAFETY: as the function's contract says.
    unsafe {
        let csr = register(0x00);
        core::ptr::write_volatile(csr, 30 << CLKDIV_LSB | EN);
        settle();
        core::ptr::write_volatile(csr, core::ptr::read_volatile(csr) | ASSERT_CS1N);
        core::ptr::write_volatile(register(0x04), OE | QUAD | 0xF5);
        settle();
        let _ = core::ptr::read_volatile(register(0x08));
        core::ptr::write_volatile(csr, core::ptr::read_volatile(csr) & !ASSERT_CS1N);
        core::ptr::write_volatile(csr, core::ptr::read_volatile(csr) | ASSERT_CS1N);
        let _ = exchange(0x9F);
        let _ = exchange(0xFF);
        let _ = exchange(0xFF);
        let _ = exchange(0xFF);
        let _ = exchange(0xFF);
        out[0] = exchange(0xFF) as u8;
        out[1] = exchange(0xFF) as u8;
        core::ptr::write_volatile(csr, core::ptr::read_volatile(csr) & !(ASSERT_CS1N | EN));
    }
}

/// The PSRAM into QPI mode (35h), chip select 1's XIP setup (`setup`: M1_TIMING, M1_RFMT, M1_RCMD, M1_WFMT, M1_WCMD)
/// written, direct mode off, writes through its window on.
///
/// # Safety
/// As [`psram_id`], the PSRAM found on the pin.
#[inline(never)]
#[unsafe(link_section = ".data.coludo_qmi_psram_setup")]
unsafe extern "C" fn psram_setup(setup: &[u32; 5]) {
    // SAFETY: as the function's contract says.
    unsafe {
        let csr = register(0x00);
        core::ptr::write_volatile(csr, 10 << CLKDIV_LSB | EN | AUTO_CS1N);
        settle();
        core::ptr::write_volatile(register(0x04), NOPUSH | 0x35);
        settle();
        core::ptr::write_volatile(register(0x20), setup[0]);
        core::ptr::write_volatile(register(0x24), setup[1]);
        core::ptr::write_volatile(register(0x28), setup[2]);
        core::ptr::write_volatile(register(0x2c), setup[3]);
        core::ptr::write_volatile(register(0x30), setup[4]);
        core::ptr::write_volatile(csr, 0);
        let ctrl = XIP_CTRL as *mut u32;
        core::ptr::write_volatile(ctrl, core::ptr::read_volatile(ctrl) | WRITABLE_M1);
    }
}

/// Bank 0 pin `pin` to IO function `function` (9 = XIP_CS1 on its pins, 31 = none), its pad out of isolation.
fn pin_function(pin: usize, function: u8) {
    // SAFETY: the pin is one of XIP_CS1's, which nothing else here drives.
    unsafe {
        let pads = &*pac::PADS_BANK0::ptr();
        pads.gpio(pin)
            .modify(|_, w| w.iso().clear_bit().ie().set_bit().od().clear_bit());
        let bank = &*pac::IO_BANK0::ptr();
        bank.gpio(pin).gpio_ctrl().write(|w| w.funcsel().bits(function));
    }
}

/// The flash's JEDEC id and its size in bytes (2^capacity), as probe lines; the size, when the id gives one.
pub fn probe_flash(report: &mut Report) -> Option<usize> {
    let mut id = [0u8; 3];
    // SAFETY: interrupts off; core 1 is not started at the probe.
    cortex_m::interrupt::free(|_| unsafe { flash_id(&mut id) });
    report.fact(
        "probe",
        "flash_id",
        &format!("0x{:02x}{:02x}{:02x}", id[0], id[1], id[2]),
        "JEDEC",
    );
    let known = (16..=27).contains(&id[2]);
    let size = if known { (1u32 << id[2]) >> 20 } else { 0 };
    report.probe(
        "flash",
        known,
        &format!("{size} MB from the JEDEC capacity 0x{:02x}", id[2]),
    );
    known.then(|| 1usize << id[2])
}

/// The QSPI PSRAM found and set up: its size in bytes and its pin; reported either way.
pub fn psram(report: &mut Report, system_hz: u32) -> Option<(usize, usize)> {
    for pin in CS1_PINS {
        pin_function(pin, 9);
        let mut id = [0u8; 2];
        // SAFETY: interrupts off; core 1 is not started at the probe; XIP_CS1 is on `pin`.
        cortex_m::interrupt::free(|_| unsafe { psram_id(&mut id) });
        let [good_die, eid] = id;
        if good_die != 0x5D {
            pin_function(pin, 31);
            continue;
        }
        let bytes = match eid >> 5 {
            _ if eid == 0x26 => 8 << 20,
            0 => 2 << 20,
            1 => 4 << 20,
            2 => 8 << 20,
            _ => 1 << 20,
        };
        let setup = timing(system_hz);
        // SAFETY: as above, the PSRAM answered on `pin`.
        cortex_m::interrupt::free(|_| unsafe { psram_setup(&setup) });
        let fine = pattern(bytes);
        report.probe(
            "psram",
            fine,
            &format!(
                "{} MB on GPIO{pin} (id 0x{good_die:02x} 0x{eid:02x}){}",
                bytes >> 20,
                if fine { "" } else { ", pattern failed" }
            ),
        );
        return fine.then_some((bytes, pin));
    }
    report.probe(
        "psram",
        false,
        "nothing answered on GPIO 0, 8, 19 or 47 (XIP_CS1's pins)",
    );
    None
}

/// Chip select 1's XIP setup for a QSPI PSRAM on a system clock of `hertz` (the guide's arithmetic): at most 133 MHz
/// on the wire, 8 us of select at most, 18 ns of deselect at least.
fn timing(hertz: u32) -> [u32; 5] {
    const QUAD_WIDTH: u32 = 2;
    let divisor = hertz.div_ceil(133_000_000).max(if hertz > 100_000_000 { 2 } else { 1 });
    let rxdelay = divisor + u32::from(hertz / divisor > 100_000_000);
    let period_fs = (1_000_000_000_000_000u64 / u64::from(hertz)) as u32;
    let max_select = 125_000_000 / period_fs;
    let min_deselect = 18_000_000u32.div_ceil(period_fs) - divisor.div_ceil(2);
    let timing = 1 << 30 | 2 << 28 | max_select << 17 | min_deselect << 12 | rxdelay << 8 | divisor;
    let widths = QUAD_WIDTH | QUAD_WIDTH << 2 | QUAD_WIDTH << 4 | QUAD_WIDTH << 6 | QUAD_WIDTH << 8 | 1 << 12;
    [timing, widths | 6 << 16, 0xEB, widths, 0x38]
}

/// Whether the PSRAM keeps a pattern: a word every 4 KB across it, written and read back through the uncached window
/// (0x15000000), so the cache cannot answer for it.
fn pattern(bytes: usize) -> bool {
    const UNCACHED: usize = 0x1500_0000;
    let word = |offset: usize| (offset as u32).wrapping_mul(0x9E37_79B9) ^ 0xC01D_BE4C;
    for offset in (0..bytes).step_by(4096) {
        // SAFETY: inside the PSRAM's window, which nothing else uses.
        unsafe { core::ptr::write_volatile((UNCACHED + offset) as *mut u32, word(offset)) };
    }
    (0..bytes).step_by(4096).all(|offset| {
        // SAFETY: as above.
        unsafe { core::ptr::read_volatile((UNCACHED + offset) as *const u32) == word(offset) }
    })
}
