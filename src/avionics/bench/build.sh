#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# Build coludo_bench for one board kind: build.sh <variant> [cargo build arguments]. variants/<variant>.env names the
# chip (MCU), the Rust target and its codegen features; variants/<variant>.defaults the sdkconfig lines on top of
# sdkconfig.defaults (variants/<defaults>.defaults when the env names another variant's, as p4-v3-zb takes p4-v3's).
# Each variant builds in its own target dir, src/avionics/target/bench-<variant>, a link to
# ~/build/bench-<variant> on the local disk (esp-idf-sys finds the workspace from the target dir, so the link stays
# inside it), so switching variants never rebuilds another's ESP-IDF.
#
# COLUDO_BENCH_PSRAM_MB caps the PSRAM the memory cases take (0 or unset: all of it but 1 MB).
# COLUDO_BENCH_TARGET_FEATURES overrides the variant's codegen features: stage 2's tuned build after the probe
# (e.g. +zcb,+zba,+zbb,+zbs once a board passes those probes). Prints the ELF's path last.
# COLUDO_BENCH_CARGO runs another cargo command the same way (clippy, check). COLUDO_BENCH_TARGET_DIR replaces the target
# dir (possu.sh: a first build on possu, in target/possu-bench-<variant>).
# A variant on a chip the crates.io releases do not know yet (the S31) names an ESP-IDF tree of its own under
# ~/.espressif/esp-idf (`idf`, with its Python env `idf_python_env`), which is activated for the build, and a workspace
# of its own beside this one (`workspace`), which builds instead of this folder.
# A variant on a chip Rust's own LLVM cannot target (the S3's Xtensa) names the Rust toolchain that can (`toolchain`:
# espup's `esp`), which builds it, with that toolchain's libclang for esp-idf-sys's bindings.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
variant=${1:?usage: build.sh <variant> (one of: $(cd "$here/variants" && ls *.env | sed 's/\.env$//' | tr '\n' ' '))}
shift
settings="$here/variants/$variant.env"
[ -f "$settings" ] || { echo "no variant $variant ($settings)" >&2; exit 1; }
# shellcheck source=/dev/null
source "$settings"
# the variant's own ESP-IDF tree, activated: esp-idf-sys takes it as it is (fromenv in the workspace's cargo config)
if [ -n "${idf:-}" ]; then
    export IDF_PATH=$HOME/.espressif/esp-idf/$idf IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/$idf_python_env
    [ -d "$IDF_PATH" ] || { echo "no ESP-IDF tree $IDF_PATH on $(hostname): the $variant variant builds where it is" >&2; exit 1; }
    set +u
    # shellcheck source=/dev/null
    . "$IDF_PATH/export.sh" > /dev/null
    set -u
fi
export PATH=$HOME/.cargo/bin:$PATH
# the variant's own Rust toolchain (it wins over rust-toolchain.toml and possu.sh's pin), and an Xtensa-capable
# libclang from espup's install of it: the host's libclang knows no Xtensa target
if [ -n "${toolchain:-}" ]; then
    rustup run "$toolchain" rustc -V > /dev/null 2>&1 ||
        { echo "no Rust toolchain $toolchain on $(hostname): the $variant variant builds on possu (bench/possu.sh $variant)" >&2; exit 1; }
    export RUSTUP_TOOLCHAIN=$toolchain
    libclang=$(ls -d "$HOME/.rustup/toolchains/$toolchain"/xtensa-esp32-elf-clang/*/esp-clang/lib 2> /dev/null | sort | tail -1)
    [ -n "$libclang" ] && export LIBCLANG_PATH=$libclang
fi
export MCU=$mcu COLUDO_BENCH_VARIANT=$variant
export ESP_IDF_SDKCONFIG_DEFAULTS="$here/sdkconfig.defaults;$here/variants/${defaults:-$variant}.defaults"
features=${COLUDO_BENCH_TARGET_FEATURES:-$target_features}
flags="--cfg espidf_time64"
[ -n "$features" ] && flags="$flags -C target-feature=$features"
export "CARGO_TARGET_$(tr 'a-z-' 'A-Z_' <<< "$target")_RUSTFLAGS=$flags"
avionics=$(dirname "$here")
target_dir=${COLUDO_BENCH_TARGET_DIR:-$avionics/target/bench-$variant}
if [ -z "${COLUDO_BENCH_TARGET_DIR:-}" ] && [ ! -e "$target_dir" ]; then
    mkdir -p "$HOME/build/bench-$variant"
    ln -s "$HOME/build/bench-$variant" "$target_dir"
fi
export CARGO_TARGET_DIR=$target_dir
# the variant's own workspace: its esp-idf-sys copy made first, and named to esp-idf-sys as the one holding the root crate
workspace_dir=$here
if [ -n "${workspace:-}" ]; then
    workspace_dir=$avionics/$workspace
    "$workspace_dir/vendor.sh"
    export CARGO_WORKSPACE_DIR=$workspace_dir
fi
cd "$workspace_dir"
cargo "${COLUDO_BENCH_CARGO:-build}" --release --target "$target" "$@" >&2
echo "$target_dir/$target/release/coludo_bench"
