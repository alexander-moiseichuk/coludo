//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The QSPI flash through the RP2350's QMI, on a scratch region past the image (COLUDO_BENCH_FLASH_SCRATCH at build
//! time, hex on a 64 KB block, else 2 MB in: the RP2350B boards here carry 16 MB). The region is erased only when it
//! lies past the image and inside the flash, and reads blank or starts with the pattern an earlier run leaves there;
//! anything else may be another program's data (the WeAct guide's MicroPython keeps its filesystem from 2 MB), and
//! the cases are skipped with the reason, unless the build says to erase it (COLUDO_BENCH_FLASH_OVERWRITE=1). Then:
//!  * XIP reads: the region through the cache (cold), a 4 KB block again (warm: inside the 16 KB XIP cache, which the
//!    loop's own code shares), and through the uncached alias;
//!  * the bootrom's erase and program, as the ESP runs time theirs: programmed 64 KB blocks, programmed and blank 4 KB
//!    sectors, 256 B pages, the sustained rate, and the ring's frames of 40-200 B at 8-byte-aligned offsets -- each one
//!    page program of 0xFF but the frame (NOR only clears bits, so a page takes several such programs, as the ring's
//!    appends do on the ESP32s), read back after.
//!
//! An erase or a program runs from a RAM routine with interrupts off and core 1 not started: the QMI is in direct
//! mode meanwhile, and nothing may fetch from flash. The bootrom's own XIP read modes keep an 8-bit command prefix
//! (the flash stays in its serial command state), so the QMI's chip-select-0 read setup, saved before, is written back
//! after, and code runs from flash at the bootrom's speed again.

use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

use coludo_bench::{Clock, Report, Samples};
use rp235x_hal as hal;

use crate::console::micros;
use crate::guard;
use crate::probe::QMI;

/// The group every line here goes under.
const GROUP: &str = "storage";

/// Flash through the XIP cache.
const XIP_BASE: usize = 0x1000_0000;

/// Flash past the XIP cache (the no-cache, no-allocate alias).
const XIP_NOCACHE: usize = 0x1400_0000;

/// The scratch region's offset in flash.
const SCRATCH: u32 = match option_env!("COLUDO_BENCH_FLASH_SCRATCH") {
    Some(text) => hex(text.as_bytes()),
    None => 0x20_0000,
};

/// Whether the build erases a scratch region that holds something else (COLUDO_BENCH_FLASH_OVERWRITE=1).
const OVERWRITE: bool = match option_env!("COLUDO_BENCH_FLASH_OVERWRITE") {
    Some(text) => text.len() == 1 && text.as_bytes()[0] == b'1',
    None => false,
};

/// The span of it the cases use.
const SPAN: usize = 256 << 10;

/// The most the bootrom's 3-byte addresses reach.
const REACH: usize = 16 << 20;

unsafe extern "C" {
    /// The end of the image in flash (memory.x: past its end block).
    static __flash_binary_end: u8;
}

/// `text` as a hex offset, `0x` optional, on a 64 KB block (the block erases are timed there); anything else stops the
/// build rather than falling back to a default the override was meant to move away from.
const fn hex(text: &[u8]) -> u32 {
    let mut index = if text.len() > 2 && text[0] == b'0' && (text[1] == b'x' || text[1] == b'X') {
        2
    } else {
        0
    };
    assert!(index < text.len(), "COLUDO_BENCH_FLASH_SCRATCH: no digits");
    let mut value: u32 = 0;
    while index < text.len() {
        let digit = match text[index] {
            byte @ b'0'..=b'9' => byte - b'0',
            byte @ b'a'..=b'f' => byte - b'a' + 10,
            byte @ b'A'..=b'F' => byte - b'A' + 10,
            _ => panic!("COLUDO_BENCH_FLASH_SCRATCH: not a hex number"),
        };
        assert!(value < 1 << 28, "COLUDO_BENCH_FLASH_SCRATCH: past 32 bits");
        value = value * 16 + digit as u32;
        index += 1;
    }
    assert!(
        value.is_multiple_of(0x1_0000),
        "COLUDO_BENCH_FLASH_SCRATCH: not on a 64 KB block"
    );
    value
}

/// The bootrom's flash functions, looked up (from flash) before the RAM routine runs.
struct Rom {
    /// Connect the QMI to the QSPI pads.
    connect: unsafe extern "C" fn(),
    /// The flash to its serial command state.
    exit_xip: unsafe extern "C" fn(),
    /// Erase (address, count, block size, block command).
    erase: unsafe extern "C" fn(u32, usize, u32, u8),
    /// Program (address, data, count).
    program: unsafe extern "C" fn(u32, *const u8, usize),
    /// Flush the XIP cache.
    flush: unsafe extern "C" fn(),
}

impl Rom {
    /// The functions' addresses.
    fn lookup() -> Rom {
        Rom {
            connect: hal::rom_data::connect_internal_flash::ptr(),
            exit_xip: hal::rom_data::flash_exit_xip::ptr(),
            erase: hal::rom_data::flash_range_erase::ptr(),
            program: hal::rom_data::flash_range_program::ptr(),
            flush: hal::rom_data::flash_flush_cache::ptr(),
        }
    }
}

/// One erase (`erase`) or program of `length` bytes at `address` (from `data`), from RAM: the flash out of XIP, the
/// operation, the cache flushed, the saved read setup (`xip`: M0_TIMING, M0_RFMT, M0_RCMD) back. Nothing in here
/// touches flash: the bootrom's functions through pointers, plain loads and volatile stores, no bounds checks.
///
/// # Safety
/// Interrupts off, nothing else running from flash or using the QMI, `data` valid for `length` bytes.
#[inline(never)]
#[unsafe(link_section = ".data.coludo_flash_operation")]
unsafe extern "C" fn operate(rom: &Rom, erase: bool, address: u32, data: *const u8, length: usize, xip: &[u32; 3]) {
    // SAFETY: as the function's contract says.
    unsafe {
        (rom.connect)();
        (rom.exit_xip)();
        if erase {
            (rom.erase)(address, length, 1 << 16, 0xD8);
        } else {
            (rom.program)(address, data, length);
        }
        (rom.flush)();
        core::ptr::write_volatile((QMI + 0x0c) as *mut u32, xip[0]);
        core::ptr::write_volatile((QMI + 0x10) as *mut u32, xip[1]);
        core::ptr::write_volatile((QMI + 0x14) as *mut u32, xip[2]);
    }
}

/// The flash, for erases and programs.
struct Flash {
    /// The bootrom's functions.
    rom: Rom,
    /// The read setup to put back.
    xip: [u32; 3],
}

impl Flash {
    /// The bootrom's functions and the read setup it left.
    fn new() -> Flash {
        // SAFETY: reads of the QMI's chip-select-0 read setup.
        let xip = unsafe {
            [
                core::ptr::read_volatile((QMI + 0x0c) as *const u32),
                core::ptr::read_volatile((QMI + 0x10) as *const u32),
                core::ptr::read_volatile((QMI + 0x14) as *const u32),
            ]
        };
        Flash {
            rom: Rom::lookup(),
            xip,
        }
    }

    /// µs of one operation at `offset` from the scratch region.
    fn timed(&self, erase: bool, offset: usize, data: &[u8], length: usize) -> u32 {
        let start = micros();
        cortex_m::interrupt::free(|_| {
            // SAFETY: interrupts are off, core 1 is not started, `data` is live for `length` bytes (unused for an
            // erase), and the region is the scratch region past the image.
            unsafe {
                operate(
                    &self.rom,
                    erase,
                    SCRATCH + offset as u32,
                    data.as_ptr(),
                    length,
                    &self.xip,
                )
            }
        });
        micros().wrapping_sub(start)
    }

    /// µs of an erase of `length` bytes at `offset`.
    fn erase(&self, offset: usize, length: usize) -> u32 {
        self.timed(true, offset, &[], length)
    }

    /// µs of a program of `data` (whole pages) at `offset`.
    fn program(&self, offset: usize, data: &[u8]) -> u32 {
        self.timed(false, offset, data, data.len())
    }
}

/// The word sum of `bytes` bytes at `address`, through whichever alias `address` is in.
fn sum(address: usize, bytes: usize) -> u32 {
    (0..bytes / 4).fold(0u32, |total, word| {
        // SAFETY: a read inside the flash's address window.
        total.wrapping_add(unsafe { core::ptr::read_volatile((address + word * 4) as *const u32) })
    })
}

/// MB/s and the word sum of reading `bytes` at `address`.
fn read_rate<C: Clock>(clock: &C, address: usize, bytes: usize) -> (f64, u32) {
    let start = clock.ticks();
    let total = sum(address, bytes);
    let took = coludo_bench::measure::nanoseconds(clock, u64::from(clock.ticks().wrapping_sub(start)));
    (bytes as f64 * 1e3 / took.max(1.0), total)
}

/// Why the scratch region may not be erased on a flash of `capacity` bytes, or None when it may: past the image,
/// inside the flash (and the bootrom's reach), and blank or holding only what the cases leave there (each 4 KB
/// sector of its first half blank or starting with the 256 B `pattern`) -- unless the build said to erase whatever
/// it holds.
fn refusal(capacity: Option<usize>, pattern: &[u8]) -> Option<String> {
    let image_end = (&raw const __flash_binary_end) as usize - XIP_BASE;
    let (start, end) = (SCRATCH as usize, SCRATCH as usize + SPAN);
    let Some(capacity) = capacity else {
        return Some("the flash's size is unknown".into());
    };
    if start < image_end {
        return Some(alloc::format!(
            "0x{start:x} is inside the image, which ends at 0x{image_end:x}"
        ));
    }
    if end > capacity.min(REACH) {
        return Some(alloc::format!(
            "0x{start:x} + {} KB is past the flash ({} MB, the bootrom reaching 16)",
            SPAN >> 10,
            capacity >> 20
        ));
    }
    // SAFETY: reads inside the flash's uncached window, the region inside the flash.
    let word = |offset: usize| unsafe { core::ptr::read_volatile((XIP_NOCACHE + start + offset) as *const u32) };
    // the bench's own, sector by sector: every 4 KB sector blank or starting with the pattern -- the only states the
    // read, erase and program cases leave, even cut off half way (by the guard's watchdog, the 1200-baud touch of a
    // flash, an unplug) -- or, in the second half, the ring's frames and nothing else (each frame programmed or still
    // blank, every byte between them blank). Both halves read: a filesystem that starts below 2 MB (a Pico 2's from
    // 1 MB) can hold live blocks behind a blank first half.
    let sector = |at: usize| {
        (0..256)
            .step_by(4)
            .all(|offset| word(at + offset).to_le_bytes() == pattern[offset..offset + 4])
            || (0..4096).step_by(4).all(|offset| word(at + offset) == u32::MAX)
    };
    // SAFETY: as `word`, a byte at a time.
    let byte = |offset: usize| unsafe { core::ptr::read_volatile((XIP_NOCACHE + start + offset) as *const u8) };
    let framed = || {
        let mut gap = SPAN / 2;
        for (offset, frame) in ring_frames(SPAN / 2, SPAN) {
            let written = frame
                .iter()
                .enumerate()
                .all(|(index, &value)| byte(offset + index) == value);
            if !(gap..offset).all(|between| byte(between) == 0xFF)
                || !(written || (offset..offset + frame.len()).all(|at| byte(at) == 0xFF))
            {
                return false;
            }
            gap = offset + frame.len();
        }
        (gap..SPAN).all(|after| byte(after) == 0xFF)
    };
    let first = || (0..SPAN / 2).step_by(4096).all(sector);
    let second = || (SPAN / 2..SPAN).step_by(4096).all(sector) || framed();
    (!OVERWRITE && !(first() && second())).then(|| {
        alloc::format!(
            "0x{start:x} holds data that is not this bench's (the WeAct guide's MicroPython keeps its filesystem from \
             2 MB): COLUDO_BENCH_FLASH_OVERWRITE=1 builds one that erases it"
        )
    })
}

/// Every flash case, on a flash of `capacity` bytes (the JEDEC id's, None when unknown).
pub fn run<C: Clock>(clock: &C, report: &mut Report, capacity: Option<usize>) {
    let pattern: Vec<u8> = (0..4096u32).map(|index| (index * 11 + 5) as u8).collect();
    if let Some(reason) = refusal(capacity, &pattern) {
        report.fact(GROUP, "scratch", "refused", &reason);
        report.note(&alloc::format!("storage: the flash cases skipped: {reason}"));
        return;
    }
    report.fact(
        GROUP,
        "scratch",
        &alloc::format!("0x{SCRATCH:x}"),
        &alloc::format!("{} KB", SPAN >> 10),
    );
    let flash = Flash::new();
    guard::case(report, 3, |report| {
        // every timed erase from the same state: the span erased and then programmed in full, untimed
        flash.erase(0, SPAN);
        for offset in (0..SPAN).step_by(4096) {
            flash.program(offset, &pattern);
        }
        reads(clock, report);
    });
    guard::case(report, 4, |report| erases(&flash, report, &pattern));
    guard::case(report, 5, |report| programs(&flash, report, &pattern));
    guard::case(report, 6, |report| frames(&flash, report));
}

/// Programmed 64 KB blocks, then sixteen programmed 4 KB sectors, then the same sixteen blank, each erase timed.
fn erases(flash: &Flash, report: &mut Report, pattern: &[u8]) {
    let mut blocks = Samples::new(1_000_000, 4);
    for block in 0..SPAN / (64 << 10) {
        blocks.push(flash.erase(block * (64 << 10), 64 << 10));
    }
    blocks.report(report, GROUP, "flash_erase_64k");
    for offset in (0..16 * 4096).step_by(4096) {
        flash.program(offset, pattern);
    }
    for name in ["flash_erase_4k", "flash_erase_4k_blank"] {
        let mut sectors = Samples::new(1_000_000, 16);
        for sector in 0..16 {
            sectors.push(flash.erase(sector * 4096, 4096));
        }
        sectors.report(report, GROUP, name);
    }
}

/// 256 pages of 256 B, each program timed, then the sustained rate of 4 KB programs.
fn programs(flash: &Flash, report: &mut Report, pattern: &[u8]) {
    let mut pages = Samples::new(1_000_000, 256);
    for page in 0..256 {
        pages.push(flash.program(page * 256, &pattern[..256]));
    }
    pages.report(report, GROUP, "flash_program_256");
    let start = micros();
    for block in 0..16 {
        flash.program((64 << 10) + block * 4096, pattern);
    }
    let took = micros().wrapping_sub(start).max(1);
    report.value(
        GROUP,
        "flash_program_rate",
        (16 * 4096) as f64 / f64::from(took),
        "MB/s",
    );
}

/// The XIP read rates over the programmed span: cold through the cache, warm (4 KB twice: a block as large as the
/// cache never stays in it), and uncached.
fn reads<C: Clock>(clock: &C, report: &mut Report) {
    let cached = XIP_BASE + SCRATCH as usize;
    let (cold, _) = read_rate(clock, cached, SPAN);
    report.value(GROUP, "flash_read_xip_cold", cold, "MB/s");
    let _ = sum(cached, 4 << 10);
    let (warm, _) = read_rate(clock, cached, 4 << 10);
    report.value(GROUP, "flash_read_xip_warm_4k", warm, "MB/s");
    let (uncached, _) = read_rate(clock, XIP_NOCACHE + SCRATCH as usize, SPAN);
    report.value(GROUP, "flash_read_uncached", uncached, "MB/s");
}

/// The ring's frames, one after another: (offset, frame) for up to 1000 frames of 40-200 B at 8-aligned offsets from
/// `base`, while they end before `end`; the same sequence every time, so the check regenerates them (1000 frames kept
/// would be ~120 KB: past this heap).
fn ring_frames(base: usize, end: usize) -> impl Iterator<Item = (usize, Vec<u8>)> {
    let (mut offset, mut seed) = (base, 0x2545_F491u32);
    (0..1_000u32).map_while(move |index| {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let length = 40 + (seed >> 8) as usize % 161;
        if offset + length > end {
            return None;
        }
        let frame: Vec<u8> = (0..length).map(|byte| (byte as u32 ^ index) as u8).collect();
        let at = offset;
        offset = (offset + length + 7) & !7;
        Some((at, frame))
    })
}

/// The ring's appends into the blank span from 128 KB on: each a page program of 0xFF but the frame (two when it
/// crosses a page), timed; then all read back uncached.
fn frames(flash: &Flash, report: &mut Report) {
    const BASE: usize = 128 << 10;
    let mut samples = Samples::new(1_000_000, 1_000);
    let mut page = vec![0xFFu8; 512];
    for (index, (offset, frame)) in ring_frames(BASE, SPAN).enumerate() {
        guard::feed();
        if index % 200 == 0 {
            report.note(&alloc::format!("storage: frame {index} at 0x{offset:x}"));
        }
        let first = offset & !255;
        let pages = if (offset + frame.len() - 1) / 256 > offset / 256 {
            2
        } else {
            1
        };
        page.fill(0xFF);
        page[offset - first..offset - first + frame.len()].copy_from_slice(&frame);
        samples.push(flash.program(first, &page[..pages * 256]));
    }
    samples.report(report, GROUP, "flash_append_frame");
    let intact = ring_frames(BASE, SPAN).all(|(offset, frame)| {
        frame.iter().enumerate().all(|(index, &byte)| {
            // SAFETY: a byte read inside the flash's uncached window.
            let read =
                unsafe { core::ptr::read_volatile((XIP_NOCACHE + SCRATCH as usize + offset + index) as *const u8) };
            read == byte
        })
    });
    report.value(GROUP, "flash_frames_intact", f64::from(u8::from(intact)), "bool");
}
