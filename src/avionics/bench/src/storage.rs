//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The flash as the ring uses it, on a scratch partition no board data lives in: the variant's table names one
//! `bench` (a data partition), else the second app slot `ota_1` (the WaveShare's flight table: flash.sh writes the
//! bench into ota_0 and invalidates ota_1 on every reflash anyway). Never the running image. One MB of it is erased
//! and written, first erased and programmed in full untimed, so every timed erase meets the same state whatever the
//! last run or the factory left there (an erase takes longer over programmed cells: 106 against 70 ms a block on the
//! v3.2's first and second runs before this):
//!  * erase latency of programmed 64 KB blocks, programmed 4 KB sectors, and the same sectors blank;
//!  * program latency of 256 B pages, and the sustained rate of 4 KB programs;
//!  * the ring's own pattern: frames of 40-200 B at 8-byte-aligned offsets, one program each (flash_ring's chunks);
//!  * read rate in 4 KB and 64 KB pieces into internal RAM;
//!  * the frames read back (`flash_frames_intact`, 1 = every byte as written).

use coludo_bench::{Clock, Report, Samples};
use esp_idf_svc::sys;

use crate::clock::micros;

/// The group every line here goes under.
const GROUP: &str = "storage";

/// The most of the scratch partition the cases use: 1 MB, or the partition rounded down to 64 KB (the C6's 960 KB).
const SPAN: usize = 1 << 20;

/// The frames' region starts here, after the page and the sustained programs.
const FRAMES_AT: usize = 320 << 10;

/// A data or app partition the cases may erase.
struct Scratch {
    /// The partition.
    partition: *const sys::esp_partition_t,
}

impl Scratch {
    /// The variant's `bench` partition, else `ota_1`; None when neither exists, or it is the running image.
    fn find() -> Option<Scratch> {
        // SAFETY: partition-table lookups; the label is a C string.
        let partition = unsafe {
            let bench = sys::esp_partition_find_first(
                sys::esp_partition_type_t_ESP_PARTITION_TYPE_DATA,
                sys::esp_partition_subtype_t_ESP_PARTITION_SUBTYPE_ANY,
                c"bench".as_ptr(),
            );
            if bench.is_null() {
                sys::esp_partition_find_first(
                    sys::esp_partition_type_t_ESP_PARTITION_TYPE_APP,
                    sys::esp_partition_subtype_t_ESP_PARTITION_SUBTYPE_APP_OTA_1,
                    core::ptr::null(),
                )
            } else {
                bench
            }
        };
        if partition.is_null() {
            return None;
        }
        // SAFETY: the running partition is IDF's static record.
        let running = unsafe { sys::esp_ota_get_running_partition() };
        // SAFETY: both are IDF's static partition records, `partition` not null here.
        let same = !running.is_null() && unsafe { (*running).address == (*partition).address };
        (!same).then_some(Scratch { partition })
    }

    /// The partition's label, start address and size.
    fn describe(&self) -> (String, u32, u32) {
        // SAFETY: IDF's static partition record; the label is NUL-terminated.
        unsafe {
            let record = &*self.partition;
            let label = std::ffi::CStr::from_ptr(record.label.as_ptr())
                .to_string_lossy()
                .into_owned();
            (label, record.address, record.size)
        }
    }

    /// Erase `size` bytes at `offset`.
    fn erase(&self, offset: usize, size: usize) -> bool {
        // SAFETY: inside the scratch partition, which holds nothing this board keeps.
        unsafe { sys::esp_partition_erase_range(self.partition, offset, size) == sys::ESP_OK }
    }

    /// Program `bytes` at `offset`.
    fn program(&self, offset: usize, bytes: &[u8]) -> bool {
        // SAFETY: as above; `bytes` is live for the call.
        unsafe { sys::esp_partition_write(self.partition, offset, bytes.as_ptr().cast(), bytes.len()) == sys::ESP_OK }
    }

    /// Read `bytes.len()` bytes at `offset`.
    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool {
        // SAFETY: as above.
        unsafe {
            sys::esp_partition_read(self.partition, offset, bytes.as_mut_ptr().cast(), bytes.len()) == sys::ESP_OK
        }
    }
}

/// µs of one call of `body`, and whether it succeeded.
fn timed(body: impl FnOnce() -> bool) -> (u32, bool) {
    let start = micros();
    let fine = body();
    ((micros() - start) as u32, fine)
}

/// Every flash case.
pub fn run<C: Clock>(_clock: &C, report: &mut Report) {
    let Some(scratch) = Scratch::find() else {
        report.note("storage: no scratch partition (a `bench` data partition, else ota_1, never the running image)");
        return;
    };
    let (label, address, size) = scratch.describe();
    report.fact(GROUP, "scratch", &label, &format!("0x{address:x} + 0x{size:x}"));
    let span = (size as usize).min(SPAN) & !0xFFFF;
    if span < 512 << 10 {
        report.note("storage: the scratch partition is under 512 KB");
        return;
    }
    // every timed erase starts from the same state, whatever the last run or the factory left there: the span erased
    // and then programmed in full (what the ring's eraser meets behind the saver), untimed
    let mut failures = u32::from(!scratch.erase(0, span));
    failures += fill(&scratch, 0, span);
    let mut blocks = Samples::new(1_000_000, 16);
    for block in 0..span / (64 << 10) {
        let (took, fine) = timed(|| scratch.erase(block * (64 << 10), 64 << 10));
        failures += u32::from(!fine);
        blocks.push(took);
    }
    blocks.report(report, GROUP, "flash_erase_64k");
    // sixteen programmed sectors, then the same sixteen blank (an erase the eraser repeats after a failed check)
    failures += fill(&scratch, 0, 16 * 4096);
    for name in ["flash_erase_4k", "flash_erase_4k_blank"] {
        let mut sectors = Samples::new(1_000_000, 16);
        for sector in 0..16 {
            let (took, fine) = timed(|| scratch.erase(sector * 4096, 4096));
            failures += u32::from(!fine);
            sectors.push(took);
        }
        sectors.report(report, GROUP, name);
    }
    failures += programs(&scratch, report);
    failures += frames(&scratch, report, span);
    failures += reads(&scratch, report, span);
    report.value(GROUP, "flash_call_failures", f64::from(failures), "calls");
}

/// Program `length` bytes from `offset` with a pattern in 4 KB pieces (untimed preconditioning); the failed calls.
fn fill(scratch: &Scratch, offset: usize, length: usize) -> u32 {
    let block: Vec<u8> = (0..4096u32).map(|index| (index * 11 + 5) as u8).collect();
    (offset..offset + length)
        .step_by(block.len())
        .map(|at| u32::from(!scratch.program(at, &block)))
        .sum()
}

/// 256 pages of 256 B into the first 64 KB, each timed, then 4 KB programs over the next 256 KB, the rate.
fn programs(scratch: &Scratch, report: &mut Report) -> u32 {
    let mut failures = 0u32;
    let page: Vec<u8> = (0..256u32).map(|index| (index * 13 + 1) as u8).collect();
    let mut pages = Samples::new(1_000_000, 256);
    for index in 0..256 {
        let (took, fine) = timed(|| scratch.program(index * 256, &page));
        failures += u32::from(!fine);
        pages.push(took);
    }
    pages.report(report, GROUP, "flash_program_256");
    let block: Vec<u8> = (0..4096u32).map(|index| (index * 7 + 3) as u8).collect();
    let start = micros();
    for index in 0..64 {
        failures += u32::from(!scratch.program((64 << 10) + index * 4096, &block));
    }
    let took = (micros() - start).max(1) as f64;
    report.value(GROUP, "flash_program_rate", (64 * 4096) as f64 / took, "MB/s");
    failures
}

/// The ring's frames, one after another: (offset, frame) for up to 2000 frames of 40-200 B at 8-aligned offsets from
/// `base`, while they end before `end`. The same sequence every time, so the check regenerates what the timed pass
/// wrote rather than keeping it (2000 frames are ~240 KB: past a C6's heap beside the flight cases' config).
fn ring_frames(base: usize, end: usize) -> impl Iterator<Item = (usize, Vec<u8>)> {
    let (mut offset, mut seed) = (base, 0x2545_F491u32);
    (0..2_000u32).map_while(move |index| {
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

/// The ring's appends from 320 KB to the span's end (512 KB at most), each one program, timed; then read back, every
/// byte checked.
fn frames(scratch: &Scratch, report: &mut Report, span: usize) -> u32 {
    let end = span.min(FRAMES_AT + (512 << 10));
    let mut failures = 0u32;
    let mut samples = Samples::new(1_000_000, 2_000);
    for (offset, frame) in ring_frames(FRAMES_AT, end) {
        let (took, fine) = timed(|| scratch.program(offset, &frame));
        failures += u32::from(!fine);
        samples.push(took);
    }
    samples.report(report, GROUP, "flash_append_frame");
    let mut back = vec![0u8; 256];
    let intact = ring_frames(FRAMES_AT, end).all(|(offset, frame)| {
        let piece = &mut back[..frame.len()];
        scratch.read(offset, piece) && piece == frame.as_slice()
    });
    report.value(GROUP, "flash_frames_intact", f64::from(u8::from(intact)), "bool");
    failures
}

/// Read rates: the whole span in 4 KB pieces, then in 64 KB pieces, into internal RAM.
fn reads(scratch: &Scratch, report: &mut Report, span: usize) -> u32 {
    let mut failures = 0u32;
    for piece in [4usize << 10, 64 << 10] {
        // SAFETY: a plain internal allocation, null checked, freed below.
        let buffer = unsafe { sys::heap_caps_malloc(piece, sys::MALLOC_CAP_INTERNAL | sys::MALLOC_CAP_8BIT) };
        if buffer.is_null() {
            report.note("storage: no internal buffer to read into");
            continue;
        }
        // SAFETY: the allocation is live and `piece` long until freed.
        let bytes = unsafe { core::slice::from_raw_parts_mut(buffer as *mut u8, piece) };
        let start = micros();
        for offset in (0..span).step_by(piece) {
            failures += u32::from(!scratch.read(offset, bytes));
        }
        let took = (micros() - start).max(1) as f64;
        report.value(
            GROUP,
            &format!("flash_read_{}k", piece >> 10),
            span as f64 / took,
            "MB/s",
        );
        // SAFETY: allocated above, freed once.
        unsafe { sys::heap_caps_free(buffer) };
    }
    failures
}
