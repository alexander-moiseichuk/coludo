//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! memory.x where cortex-m-rt's link.x finds it, and the facts a run reports about its own build: the variant, the
//! commit, the compiler, the target features and the HAL features the code was produced with.

use std::process::Command;

/// One command's whole output, None when it did not run.
fn output(program: &str, arguments: &[&str]) -> Option<String> {
    let output = Command::new(program).args(arguments).output().ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_string())
}

fn main() {
    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").expect("OUT_DIR"));
    std::fs::write(out.join("memory.x"), include_bytes!("memory.x")).expect("memory.x");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    for variable in [
        "COLUDO_BENCH_VARIANT",
        "COLUDO_BENCH_FLASH_SCRATCH",
        "COLUDO_BENCH_FLASH_OVERWRITE",
        "CARGO_ENCODED_RUSTFLAGS",
    ] {
        println!("cargo:rerun-if-env-changed={variable}");
    }
    let variant = std::env::var("COLUDO_BENCH_VARIANT").unwrap_or_else(|_| "rp2350b".to_string());
    println!("cargo:rustc-env=BENCH_VARIANT={variant}");
    let commit = output("git", &["rev-parse", "--short=12", "HEAD"]).unwrap_or_else(|| "unknown".to_string());
    let dirty = output("git", &["status", "--porcelain", "--untracked-files=no"]).is_some_and(|text| !text.is_empty());
    println!(
        "cargo:rustc-env=BENCH_COMMIT={commit}{}",
        if dirty { "-dirty" } else { "" }
    );
    if let Some(top) = output("git", &["rev-parse", "--show-toplevel"]) {
        println!("cargo:rerun-if-changed={top}/.git/logs/HEAD");
    }
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".to_string());
    let version = output(&rustc, &["-V"]).unwrap_or_else(|| "unknown".to_string());
    println!("cargo:rustc-env=BENCH_RUSTC={version}");
    let features = std::env::var("CARGO_CFG_TARGET_FEATURE").unwrap_or_default();
    println!("cargo:rustc-env=BENCH_TARGET_FEATURES={features}");
    let fast = std::env::var_os("CARGO_FEATURE_DCP_FAST_F64").is_some();
    println!("cargo:rustc-env=BENCH_DCP_FAST_F64={fast}");
}
