//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The same kernels on every platform: what the core does with integers and floats. Latency is one dependent
//! operation after another (loop and call included, as bench.rs and cases.rs time theirs, so the old numbers carry
//! over); throughput is independent chains, sixteen of them, which a pipelined core overlaps (a host's compiler may
//! vectorise them too: that is the platform's throughput for this code).
//!
//! The transcendentals go through libm, one pure-Rust algorithm everywhere, so their numbers rank the core and not
//! the platform's C library. A std platform adds its own library's (`_native`): that is what the flight code calls.

use core::hint::black_box;

use crate::measure::{Clock, cost};
use crate::report::Report;

/// The group every line here goes under.
const GROUP: &str = "cpu";

/// Rounds of the chains per call of a throughput kernel.
const ROUNDS: usize = 64;

/// The chains of a throughput kernel.
const CHAINS: usize = 16;

/// Every kernel, in order.
pub fn run<C: Clock>(clock: &C, report: &mut Report) {
    integers(clock, report);
    floats(clock, report);
    doubles(clock, report);
    crc(clock, report);
}

/// Millions of operations a second, for `operations` per call taking `nanoseconds`.
fn millions(operations: usize, nanoseconds: f64) -> f64 {
    operations as f64 * 1e3 / nanoseconds
}

/// 32- and 64-bit integers: add/xor/shift and multiply throughput, and the latency of a division and a 64-bit
/// multiply and division (software on a 32-bit core: every µs-to-ms conversion pays it).
fn integers<C: Clock>(clock: &C, report: &mut Report) {
    let mut lanes: [u32; CHAINS] = core::array::from_fn(|lane| lane as u32 * 0x0101_0101 + 1);
    let add = cost(clock, || {
        for _ in 0..ROUNDS {
            for lane in &mut lanes {
                *lane = lane.wrapping_add(0x9E37_79B9) ^ (*lane >> 7);
            }
        }
        black_box(&mut lanes);
    });
    report.value(GROUP, "i32_add_xor_shift", millions(ROUNDS * CHAINS * 3, add), "MOPS");
    let multiply = cost(clock, || {
        for _ in 0..ROUNDS {
            for lane in &mut lanes {
                *lane = lane.wrapping_mul(0x0100_0193).wrapping_add(*lane >> 3);
            }
        }
        black_box(&mut lanes);
    });
    report.value(GROUP, "i32_mul_add", millions(ROUNDS * CHAINS * 3, multiply), "MOPS");
    let mut word = 12_345u32;
    let divide = cost(clock, || {
        word = black_box(1_000_000_007 / (black_box(word) | 1)).wrapping_add(word)
    });
    report.value(GROUP, "i32_div", divide, "ns");
    let mut long = 0x0123_4567_89AB_CDEFu64;
    let multiply64 = cost(clock, || {
        long = black_box(black_box(long).wrapping_mul(0x9E37_79B9_7F4A_7C15) + 1)
    });
    report.value(GROUP, "i64_mul", multiply64, "ns");
    let divide64 = cost(clock, || {
        long = black_box(black_box(long) / 1_000 + 0x0123_4567_89AB_CDEF)
    });
    report.value(GROUP, "i64_div", divide64, "ns");
}

/// f32: add, multiply, divide latency, multiply-add throughput, and libm's sqrt, sin and atan2 (and the platform's
/// own, on std).
fn floats<C: Clock>(clock: &C, report: &mut Report) {
    let (mut value, other) = (1.000_1f32, 0.999_9f32);
    report.value(GROUP, "f32_add", cost(clock, || value = black_box(value + other)), "ns");
    // times the next float above one: the product grows an ulp a step and stays normal (a factor below one decays
    // into subnormals within a million steps, which a host's FPU takes 15x longer on)
    let mut product = 1.0f32;
    let growth = 1.0 + f32::EPSILON;
    report.value(
        GROUP,
        "f32_mul",
        cost(clock, || product = black_box(product * growth)),
        "ns",
    );
    // the op alone on the chain, no add beside it (on a core without the type, an add is a whole software call):
    // 1/x swings between two values, and sqrt settles on 1, which it still computes in full
    let divide = cost(clock, || value = black_box(1.0 / black_box(value)));
    report.value(GROUP, "f32_div", divide, "ns");
    let mut lanes: [f32; CHAINS] = core::array::from_fn(|lane| 1.0 + lane as f32 * 0.01);
    let multiply_add = cost(clock, || {
        for _ in 0..ROUNDS {
            for lane in &mut lanes {
                *lane = *lane * 0.999_9 + 0.000_1;
            }
        }
        black_box(&mut lanes);
    });
    report.value(
        GROUP,
        "f32_mul_add",
        millions(ROUNDS * CHAINS * 2, multiply_add),
        "MFLOPS",
    );
    let sqrt = cost(clock, || value = black_box(libm::sqrtf(black_box(value))));
    report.value(GROUP, "f32_sqrt_libm", sqrt, "ns");
    let sin = cost(clock, || value = black_box(libm::sinf(black_box(value))));
    report.value(GROUP, "f32_sin_libm", sin, "ns");
    let atan2 = cost(clock, || value = black_box(libm::atan2f(black_box(value), other)));
    report.value(GROUP, "f32_atan2_libm", atan2, "ns");
    #[cfg(feature = "flight")]
    {
        let sqrt = cost(clock, || value = black_box(black_box(value).sqrt()));
        report.value(GROUP, "f32_sqrt_native", sqrt, "ns");
        let sin = cost(clock, || value = black_box(black_box(value).sin()));
        report.value(GROUP, "f32_sin_native", sin, "ns");
        let atan2 = cost(clock, || value = black_box(black_box(value).atan2(other)));
        report.value(GROUP, "f32_atan2_native", atan2, "ns");
        let fused = cost(clock, || {
            for _ in 0..ROUNDS {
                for lane in &mut lanes {
                    *lane = lane.mul_add(0.999_9, 0.000_1);
                }
            }
            black_box(&mut lanes);
        });
        report.value(GROUP, "f32_fma_native", millions(ROUNDS * CHAINS * 2, fused), "MFLOPS");
    }
}

/// f64 (software on every core here but a host's): add, multiply, divide, libm's sqrt and sin, and the platform's
/// sin on std.
fn doubles<C: Clock>(clock: &C, report: &mut Report) {
    let (mut value, other) = (1.000_1f64, 0.999_9f64);
    report.value(GROUP, "f64_add", cost(clock, || value = black_box(value + other)), "ns");
    // as f32_mul: a factor above one, so the product never turns subnormal
    let mut product = 1.0f64;
    let growth = 1.0 + f64::EPSILON;
    report.value(
        GROUP,
        "f64_mul",
        cost(clock, || product = black_box(product * growth)),
        "ns",
    );
    // as f32: the op alone on the chain
    let divide = cost(clock, || value = black_box(1.0 / black_box(value)));
    report.value(GROUP, "f64_div", divide, "ns");
    let sqrt = cost(clock, || value = black_box(libm::sqrt(black_box(value))));
    report.value(GROUP, "f64_sqrt_libm", sqrt, "ns");
    let sin = cost(clock, || value = black_box(libm::sin(black_box(value))));
    report.value(GROUP, "f64_sin_libm", sin, "ns");
    #[cfg(feature = "flight")]
    {
        let sin = cost(clock, || value = black_box(black_box(value).sin()));
        report.value(GROUP, "f64_sin_native", sin, "ns");
    }
}

/// The recorder wire's CRC-32 (the ring's and the wrapper's, recorder_wire::crc32) over 16 KiB.
fn crc<C: Clock>(clock: &C, report: &mut Report) {
    let data: alloc::vec::Vec<u8> = (0..16_384u32).map(|index| (index * 31 + 7) as u8).collect();
    let nanoseconds = cost(clock, || {
        black_box(recorder_wire::crc32(0, black_box(&data)));
    });
    report.value(GROUP, "crc32_16k", data.len() as f64 * 1e3 / nanoseconds, "MB/s");
}
