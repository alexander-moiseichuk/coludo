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
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
variant=${1:?usage: build.sh <variant> (one of: $(cd "$here/variants" && ls *.env | sed 's/\.env$//' | tr '\n' ' '))}
shift
settings="$here/variants/$variant.env"
[ -f "$settings" ] || { echo "no variant $variant ($settings)" >&2; exit 1; }
# shellcheck source=/dev/null
source "$settings"
export PATH=$HOME/.cargo/bin:$PATH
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
cd "$here"
cargo "${COLUDO_BENCH_CARGO:-build}" --release --target "$target" "$@" >&2
echo "$target_dir/$target/release/coludo_bench"
