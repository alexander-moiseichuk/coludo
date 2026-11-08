//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! Bandwidth and latency of one kind of RAM, over a buffer the runner allocated in it (internal SRAM, PSRAM, a
//! host's DRAM): sequential read, write and copy at sizes from cache-resident up to as large as the buffer allows,
//! and the latency of a dependent load at a random 64-byte line (a cache miss once the size passes the caches).
//! The runner decides how much it offers (all of a board's PSRAM, or a configured cap), so the same suite runs on a
//! board with 2 MB and one with 32 MB; a size past the buffer is simply not measured.

use alloc::format;
use core::hint::black_box;

use crate::measure::{Clock, cost_within};
use crate::report::Report;

/// The group every line here goes under.
const GROUP: &str = "memory";

/// The bandwidth sizes, bytes: inside the L1, inside the L2 (where there is one), past it, and large.
pub const SIZES: [usize; 5] = [4 << 10, 64 << 10, 512 << 10, 4 << 20, 16 << 20];

/// The latency sizes, bytes.
pub const LATENCY_SIZES: [usize; 4] = [16 << 10, 256 << 10, 4 << 20, 16 << 20];

/// A run's budget for the bandwidth and latency cases, µs: a large size takes several passes' time anyway.
const BUDGET_US: u32 = 20_000;

/// The cache line the latency chase steps by, in 32-bit words (64 bytes).
const LINE_WORDS: usize = 16;

/// A size's label: `4k`, `64k`, `4m`.
pub fn size_label(bytes: usize) -> alloc::string::String {
    if bytes >= 1 << 20 {
        format!("{}m", bytes >> 20)
    } else {
        format!("{}k", bytes >> 10)
    }
}

/// Every case over `buffer`, the RAM called `kind` (`internal`, `psram`, `dram`).
pub fn run<C: Clock>(clock: &C, report: &mut Report, kind: &str, buffer: &mut [u32]) {
    report.value(
        GROUP,
        &format!("{kind}_offered"),
        (buffer.len() * 4) as f64 / 1024.0,
        "KB",
    );
    // every word written once first: a host maps a calloc'd buffer it never wrote to its one shared zero page, so a
    // read of it would time that page in the cache, not the RAM
    black_box(&mut *buffer).fill(0x5A5A_5A5A);
    for size in SIZES {
        let words = size / 4;
        if words > buffer.len() {
            continue;
        }
        bandwidth(clock, report, kind, size, &mut buffer[..words]);
        if 2 * words <= buffer.len() {
            copy(clock, report, kind, size, &mut buffer[..2 * words]);
        }
    }
    for size in LATENCY_SIZES {
        let words = size / 4;
        if words <= buffer.len() {
            let nanoseconds = latency(clock, &mut buffer[..words]);
            report.value(
                GROUP,
                &format!("{kind}_latency_{}", size_label(size)),
                nanoseconds,
                "ns",
            );
        }
    }
}

/// MB/s of `bytes` moved per call of `nanoseconds`.
fn rate(bytes: usize, nanoseconds: f64) -> f64 {
    bytes as f64 * 1e3 / nanoseconds
}

/// Words a pass of the read and the write takes at once: the loop's own instructions a small share of each pass.
const UNROLL: usize = 8;

/// Read (a load of every word, UNROLL a pass, the values left unused) and write (a fill, UNROLL words a pass) of
/// `words`: each pass nothing but its loads or stores and the loop's two instructions, so where the RAM keeps up it
/// is the RAM that shows. One word a pass (suite 1) timed the loop, every ESP32 at exactly 4 cycles a word; an add a
/// word beside each load (suite 2) still did, every core reading at 1.74 bytes a cycle, half its write.
fn bandwidth<C: Clock>(clock: &C, report: &mut Report, kind: &str, size: usize, words: &mut [u32]) {
    let label = size_label(size);
    let read = cost_within(clock, BUDGET_US, &mut || {
        let (blocks, _) = black_box(&*words).as_chunks::<UNROLL>();
        for block in blocks {
            for word in block {
                // SAFETY: a live word of the buffer; volatile, so the load stays though its value goes unused.
                let _ = unsafe { core::ptr::read_volatile(word) };
            }
        }
    });
    report.value(GROUP, &format!("{kind}_read_{label}"), rate(size, read), "MB/s");
    let mut pattern = 0x5A5A_5A5Au32;
    let write = cost_within(clock, BUDGET_US, &mut || {
        pattern = pattern.rotate_left(1);
        let (blocks, _) = black_box(&mut *words).as_chunks_mut::<UNROLL>();
        for block in blocks {
            *block = [pattern; UNROLL];
        }
    });
    report.value(GROUP, &format!("{kind}_write_{label}"), rate(size, write), "MB/s");
}

/// A copy of the first half of `words` into the second (each byte read once and written once).
fn copy<C: Clock>(clock: &C, report: &mut Report, kind: &str, size: usize, words: &mut [u32]) {
    let (source, target) = words.split_at_mut(words.len() / 2);
    let copied = cost_within(clock, BUDGET_US, &mut || {
        black_box(&mut *target).copy_from_slice(black_box(&*source));
    });
    report.value(
        GROUP,
        &format!("{kind}_copy_{}", size_label(size)),
        rate(size, copied),
        "MB/s",
    );
}

/// Nanoseconds per dependent load over `words`: every line starts with the address of the next line, one random cycle
/// through all of them (Sattolo's shuffle), so each load waits on the one before, no prefetcher guesses it, and a hop
/// is that one load. An index there cost a scale, a bounds check and an add a hop besides: at a cache-resident size
/// those were most of the time, and one Zba instruction a cycle of it.
fn latency<C: Clock>(clock: &C, words: &mut [u32]) -> f64 {
    let lines = words.len() / LINE_WORDS;
    if lines < 2 {
        return f64::NAN;
    }
    let mut cursor = addresses(words, lines);
    let nanoseconds = cost_within(clock, BUDGET_US, &mut || {
        // a dozen loads a call, so the loop's own cost is a small part of each
        for _ in 0..12 {
            // SAFETY: `addresses` left every line's first slot holding the address of a line's first slot in
            // `words`, which this closure borrows for as long as it runs.
            cursor = unsafe { cursor.read() } as *const usize;
        }
    });
    black_box(cursor);
    nanoseconds / 12.0
}

/// The chase over the `lines` lines of `words` as addresses: line i's first slot (a `usize`, the words' alignment
/// enough on the 32-bit boards and checked on a host) holds the address of the next line's; the first line's.
fn addresses(words: &mut [u32], lines: usize) -> *const usize {
    assert!(
        (words.as_ptr() as usize).is_multiple_of(align_of::<usize>()),
        "the chase needs its buffer aligned for an address"
    );
    chain(words, lines);
    let base = words.as_mut_ptr();
    for line in 0..lines {
        // SAFETY: both offsets are line starts inside `words`, a line (64 bytes) holds a usize, and line `line`'s
        // index is read before its slot is written; a line is written only once.
        unsafe {
            let next = *base.add(line * LINE_WORDS) as usize;
            base.add(line * LINE_WORDS)
                .cast::<usize>()
                .write(base.add(next * LINE_WORDS) as usize);
        }
    }
    base as *const usize
}

/// Writes one random cycle through the `lines` lines of `words`: line i's first word names the next line.
pub fn chain(words: &mut [u32], lines: usize) {
    for line in 0..lines {
        words[line * LINE_WORDS] = line as u32;
    }
    let mut seed = 0x1234_5678u32;
    for index in (1..lines).rev() {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        // Sattolo: the partner is strictly below the index, so the permutation is a single cycle
        let partner = (seed >> 8) as usize % index;
        words.swap(index * LINE_WORDS, partner * LINE_WORDS);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_chase_visits_every_line_once_before_it_comes_back() {
        for lines in [2usize, 3, 64, 1000] {
            let mut words = alloc::vec![0u32; lines * LINE_WORDS];
            chain(&mut words, lines);
            let mut seen = alloc::vec![false; lines];
            let mut cursor = 0usize;
            for _ in 0..lines {
                assert!(!seen[cursor], "line {cursor} visited twice in {lines}");
                seen[cursor] = true;
                cursor = words[cursor * LINE_WORDS] as usize;
            }
            assert_eq!(cursor, 0, "the cycle closes after {lines} lines");
            // NEGATIVE: no line is skipped
            assert!(seen.iter().all(|&visited| visited));
        }
    }

    #[test]
    fn the_address_chase_visits_every_line_once_before_it_comes_back() {
        for lines in [2usize, 3, 64, 1000] {
            let mut words = alloc::vec![0u32; lines * LINE_WORDS];
            let first = addresses(&mut words, lines);
            let base = words.as_ptr() as usize;
            let mut seen = alloc::vec![false; lines];
            let mut cursor = first;
            for _ in 0..lines {
                let line = (cursor as usize - base) / (LINE_WORDS * 4);
                assert_eq!(
                    (cursor as usize - base) % (LINE_WORDS * 4),
                    0,
                    "a hop lands on a line's start"
                );
                assert!(!seen[line], "line {line} visited twice in {lines}");
                seen[line] = true;
                // SAFETY: the chase's own slots, inside `words`.
                cursor = unsafe { cursor.read() } as *const usize;
            }
            assert_eq!(cursor, first, "the cycle closes after {lines} lines");
            // NEGATIVE: no line is skipped
            assert!(seen.iter().all(|&visited| visited));
        }
    }

    #[test]
    fn the_unrolled_passes_cover_every_word() {
        // the sizes are whole 32-byte blocks, so the unrolled read and write leave no tail behind
        for size in SIZES {
            assert!((size / 4).is_multiple_of(UNROLL), "{size} B is whole passes");
        }
    }

    #[test]
    fn sizes_label_in_k_and_m() {
        assert_eq!(size_label(4 << 10), "4k");
        assert_eq!(size_label(512 << 10), "512k");
        assert_eq!(size_label(16 << 20), "16m");
    }
}
