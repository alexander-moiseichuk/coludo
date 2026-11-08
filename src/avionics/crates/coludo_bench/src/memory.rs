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

/// Read (a sum of every word) and write (a fill) of `words`.
fn bandwidth<C: Clock>(clock: &C, report: &mut Report, kind: &str, size: usize, words: &mut [u32]) {
    let label = size_label(size);
    let read = cost_within(clock, BUDGET_US, &mut || {
        let sum = black_box(&*words)
            .iter()
            .fold(0u32, |sum, &word| sum.wrapping_add(word));
        black_box(sum);
    });
    report.value(GROUP, &format!("{kind}_read_{label}"), rate(size, read), "MB/s");
    let mut pattern = 0x5A5A_5A5Au32;
    let write = cost_within(clock, BUDGET_US, &mut || {
        pattern = pattern.rotate_left(1);
        black_box(&mut *words).fill(pattern);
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

/// Nanoseconds per dependent load over `words`: every line's first word holds the next line's index, one random cycle
/// through all of them (Sattolo's shuffle), so each load waits on the one before and no prefetcher guesses it.
fn latency<C: Clock>(clock: &C, words: &mut [u32]) -> f64 {
    let lines = words.len() / LINE_WORDS;
    if lines < 2 {
        return f64::NAN;
    }
    chain(words, lines);
    let mut cursor = 0u32;
    let nanoseconds = cost_within(clock, BUDGET_US, &mut || {
        // a dozen loads a call, so the loop's own cost is a small part of each
        for _ in 0..12 {
            cursor = words[cursor as usize * LINE_WORDS];
        }
    });
    black_box(cursor);
    nanoseconds / 12.0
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
    fn sizes_label_in_k_and_m() {
        assert_eq!(size_label(4 << 10), "4k");
        assert_eq!(size_label(512 << 10), "512k");
        assert_eq!(size_label(16 << 20), "16m");
    }
}
