//! Hand the ESP-IDF link arguments that esp-idf-sys computed to this binary, and write the firmware's version.

use std::path::Path;
use std::process::Command;

fn main() {
    embuild::espidf::sysenv::output();
    let generated = Path::new(&std::env::var("OUT_DIR").expect("cargo sets OUT_DIR")).join("version.rs");
    let source = format!(
        "/// The firmware's name on the wire, the hub's version column (build.rs).\n\
         pub const FIRMWARE_VERSION: &str = {:?};\n",
        version()
    );
    std::fs::write(&generated, source).expect("write the firmware's version.rs");
}

/// `avionics-YYYY.MM.DD.<12-hex commit>`: the last commit that touched src/avionics, by its commit date, as plan B's
/// deploy stamped its own, so one commit is one version and the tools and docs elsewhere do not move it (the
/// operator, 2026-11-27). It is written at build time into OUT_DIR, outside the repository, and cargo re-runs this
/// when HEAD or the branch moves. Without git it is the crate's version.
fn version() -> String {
    let avionics = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let git = |arguments: &[&str]| -> Option<String> {
        let output = Command::new("git")
            .arg("--no-optional-locks")
            .arg("-C")
            .arg(&avionics)
            .args(arguments)
            .output()
            .ok()?;
        output
            .status
            .success()
            .then(|| String::from_utf8_lossy(&output.stdout).trim().to_string())
    };
    let branch = git(&["symbolic-ref", "-q", "HEAD"]);
    for name in ["HEAD", "packed-refs"].into_iter().chain(branch.as_deref()) {
        // only what exists: cargo re-runs on every build for a path that does not (a packed branch, no packed-refs)
        let path =
            git(&["rev-parse", "--path-format=absolute", "--git-path", name]).filter(|path| Path::new(path).exists());
        if let Some(path) = path {
            println!("cargo:rerun-if-changed={path}");
        }
    }
    git(&[
        "log",
        "-1",
        "--date=format:%Y.%m.%d",
        "--format=%cd.%h",
        "--abbrev=12",
        "--",
        ".",
    ])
    .filter(|stamp| !stamp.is_empty())
    .map_or_else(
        || format!("avionics-{}", env!("CARGO_PKG_VERSION")),
        |stamp| format!("avionics-{stamp}"),
    )
}
