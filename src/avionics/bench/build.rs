//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The ESP-IDF link arguments esp-idf-sys computed, the chip as a cfg (`bench_mcu`, from MCU, which bench/build.sh
//! sets from the variant), and the facts a run reports about its own build: the variant, the commit, the compiler
//! and the target features the code was produced with (stage 2 of doc/benches/coludo).

use std::process::Command;

/// One command's whole output, None when it did not run.
fn output(program: &str, arguments: &[&str]) -> Option<String> {
    let output = Command::new(program).args(arguments).output().ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_string())
}

/// What the binary is made of, from the repository's top: this runner, the crates it links, the workspace's manifest
/// and lock, and the TMS-8 config the flight cases fly (the S31's binary also of its own workspace, S31_SOURCES).
const SOURCES: [&str; 5] = [
    "src/avionics/bench",
    "src/avionics/crates",
    "src/avionics/Cargo.toml",
    "src/avionics/Cargo.lock",
    "launches/20261205/TMS-8/tms8.config",
];

/// What the S31's binary is made of besides SOURCES: its workspace (manifest, lock, the esp-idf-svc stand-in, the
/// esp-idf-sys patch).
const S31_SOURCES: [&str; 1] = ["src/avionics/bench_s31"];

fn main() {
    embuild::espidf::sysenv::output();
    for variable in [
        "MCU",
        "COLUDO_BENCH_VARIANT",
        "COLUDO_BENCH_PSRAM_MB",
        "CARGO_ENCODED_RUSTFLAGS",
    ] {
        println!("cargo:rerun-if-env-changed={variable}");
    }
    let mcu = std::env::var("MCU").unwrap_or_default();
    println!("cargo:rustc-cfg=bench_mcu=\"{mcu}\"");
    println!("cargo:rustc-env=BENCH_MCU={mcu}");
    let variant = std::env::var("COLUDO_BENCH_VARIANT").unwrap_or_else(|_| "unnamed".to_string());
    println!("cargo:rustc-env=BENCH_VARIANT={variant}");
    let psram = std::env::var("COLUDO_BENCH_PSRAM_MB").unwrap_or_else(|_| "0".to_string());
    println!("cargo:rustc-env=BENCH_PSRAM_MB={psram}");
    // the commit, marked when what the binary is made of had changes: a number belongs to the code that made it (a
    // README a collect regenerates is not that, so the check looks at SOURCES alone), and the stamp again whenever
    // it can change -- a commit or checkout, the index, an edit to a source (any rerun-if line ends cargo's own scan
    // of the package, so each one is named)
    let top = output("git", &["rev-parse", "--show-toplevel"]).unwrap_or_else(|| "..".to_string());
    let commit = output("git", &["rev-parse", "--short=12", "HEAD"]).unwrap_or_else(|| "unknown".to_string());
    let mut sources = SOURCES.to_vec();
    if mcu == "esp32s31" {
        sources.extend(S31_SOURCES);
    }
    let mut status = vec!["-C", &top, "status", "--porcelain", "--untracked-files=no", "--"];
    status.extend(&sources);
    let dirty = output("git", &status).is_some_and(|text| !text.is_empty());
    println!(
        "cargo:rustc-env=BENCH_COMMIT={commit}{}",
        if dirty { "-dirty" } else { "" }
    );
    for path in [".git/logs/HEAD", ".git/index"].iter().chain(sources.iter()) {
        println!("cargo:rerun-if-changed={top}/{path}");
    }
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".to_string());
    let version = output(&rustc, &["-V"]).unwrap_or_else(|| "unknown".to_string());
    println!("cargo:rustc-env=BENCH_RUSTC={version}");
    let features = std::env::var("CARGO_CFG_TARGET_FEATURE").unwrap_or_default();
    println!("cargo:rustc-env=BENCH_TARGET_FEATURES={features}");
}
