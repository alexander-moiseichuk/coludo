//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! coludo_bench on a host (Linux, any architecture): the portable suite and the flight code on a build machine, for
//! the sessions' own comparison of the hosts. Its log is a build machine's and stays out of the repository:
//! `cargo run --release -p coludo_bench > <log>`, then `tools/coludo_bench.py parse <log> <folder> --board <host>`
//! with the folder in ~/src/dooing/claude/<project>/data/ (parse refuses a folder inside the repository). A host has
//! no flash or pacing cases: its runner is std alone.

use std::time::Instant;

use coludo_bench::report::Report;
use coludo_bench::{Clock, SUITE_VERSION, codec, cpu, flight, memory};

/// The monotonic clock in nanoseconds, wrapping at 2^32 (4.3 s: no run lasts that long).
struct Monotonic(Instant);

impl Clock for Monotonic {
    fn ticks(&self) -> u32 {
        self.0.elapsed().as_nanos() as u32
    }

    fn hertz(&self) -> u32 {
        1_000_000_000
    }
}

/// The DRAM the memory group gets: 64 MB, past any host's caches.
const DRAM_BYTES: usize = 64 << 20;

/// The CPU's model, as /proc/cpuinfo names it (the first `model name`, else `Model`, else `uarch`).
fn cpu_model() -> String {
    let text = std::fs::read_to_string("/proc/cpuinfo").unwrap_or_default();
    ["model name", "Model", "uarch"]
        .iter()
        .find_map(|key| {
            text.lines()
                .find(|line| line.starts_with(key))
                .and_then(|line| line.split_once(':'))
                .map(|(_, value)| value.trim().to_string())
        })
        .unwrap_or_else(|| "unknown".to_string())
}

/// One command's first line of output, or `unknown`.
fn first_line(program: &str, arguments: &[&str]) -> String {
    std::process::Command::new(program)
        .args(arguments)
        .output()
        .ok()
        .filter(|output| output.status.success())
        .and_then(|output| String::from_utf8(output.stdout).ok())
        .and_then(|text| text.lines().next().map(str::to_string))
        .unwrap_or_else(|| "unknown".to_string())
}

/// What the host binary is made of, from the repository's top: the crates (this one with them), the workspace's
/// manifest and lock, and the TMS-8 config the flight cases fly.
const SOURCES: [&str; 4] = [
    "src/avionics/crates",
    "src/avionics/Cargo.toml",
    "src/avionics/Cargo.lock",
    "launches/20261205/TMS-8/tms8.config",
];

/// The commit of the tree the run is started in, `-dirty` when what the binary is made of changed (SOURCES alone, as
/// the board runners' build scripts check: a README a collect regenerated is not that; the host runs where it
/// builds, so it asks git at the run).
fn commit() -> String {
    let commit = first_line("git", &["rev-parse", "--short=12", "HEAD"]);
    let top = first_line("git", &["rev-parse", "--show-toplevel"]);
    let changed = std::process::Command::new("git")
        .args(["-C", &top, "status", "--porcelain", "--untracked-files=no", "--"])
        .args(SOURCES)
        .output()
        .is_ok_and(|output| !output.stdout.is_empty());
    format!("{commit}{}", if changed { "-dirty" } else { "" })
}

fn main() {
    let mut sink = |line: &str| println!("{line}");
    let mut report = Report::new(&mut sink);
    let clock = Monotonic(Instant::now());
    report.meta("suite", SUITE_VERSION);
    report.meta("platform", &format!("host-{}", std::env::consts::ARCH));
    report.meta("chip", &cpu_model());
    report.meta("os", std::env::consts::OS);
    let cores = std::thread::available_parallelism().map_or(0, usize::from);
    report.meta("cores", &cores.to_string());
    report.meta("clock", "monotonic ns");
    report.meta("commit", &commit());
    report.meta("rustc", &first_line("rustc", &["-V"]));
    cpu::run(&clock, &mut report);
    let mut dram = vec![0u32; DRAM_BYTES / 4];
    memory::run(&clock, &mut report, "dram", &mut dram);
    drop(dram);
    codec::run(&clock, &mut report);
    flight::run(&clock, &mut report);
    report.dump();
}
