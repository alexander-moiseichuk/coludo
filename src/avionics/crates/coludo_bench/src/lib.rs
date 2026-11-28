//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! coludo_bench (doc/benches/coludo): one benchmark suite for every board we fly or might, so boards rank on the
//! same code and a change to the flight code shows in every board's numbers. This crate holds what is portable:
//!  * [`report`]: the result lines (`coludo_bench;<group>;<name>;<value>;<unit>`), kept for the closing dump that
//!    tools/coludo_bench.py collects;
//!  * [`measure`]: the clock a runner provides (its cycle counter), the cost of a call (best of 5) and latency
//!    samples (p50 .. max);
//!  * [`cpu`]: integer and float kernels, the same code on every platform (transcendentals through libm);
//!  * [`memory`]: bandwidth and latency over a buffer the runner allocates in each kind of RAM it has;
//!  * [`codec`]: the no_std flight crates' own code -- the recorder wire's row and wrapper, the flash ring's chunk
//!    and block header, the CC protocol;
//!  * [`flight`] (std): the flight code itself on the TMS-8 config: the databoard, the PID, the mixer, the attitude
//!    filter and the whole control tick (crates/controller `ControlCore`, the board's and the SITL's), stage by stage.
//!
//! The runners add their platform's own cases (flash, timer pacing, threads, die temperature): src/avionics/bench
//! for ESP-IDF, src/avionics/bench_rp2350 for the RP2350; a host runs `cargo run --release -p coludo_bench`.

#![cfg_attr(not(feature = "flight"), no_std)]

extern crate alloc;

pub mod codec;
pub mod cpu;
#[cfg(feature = "flight")]
pub mod flight;
pub mod measure;
pub mod memory;
pub mod report;

pub use measure::{Clock, Samples, cost};
pub use report::Report;

/// The suite's version: a new case or a changed one bumps it, so the cross-check compares like with like. 2
/// (2026-11-08): memory read and write unrolled, the latency chase on addresses, divide and sqrt without an add on
/// their chains, the flight's tick as two series (with a fresh frame, and between), the ESP32s' 1 kHz lateness
/// against the earliest ISR in cycles, the RP2350's warm XIP read on 4 KB. 3 (2026-11-08, after a review of 2): the
/// memory read a load a word and nothing else (2's add a word held it at 1.74 bytes a cycle on every core), the ESP32s'
/// lateness grid a least-squares line (2's line through the first, cold, ISR made every sample a ramp).
pub const SUITE_VERSION: &str = "3";
