#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# A variant's first, full build on cheeta (the operator, 2026-11-08: first-time platform builds go to cheeta, incremental
# ones stay on panda): cheeta.sh <variant> [cargo build arguments]. It builds in cheeta's local $HOME/tmp/bench-<variant>
# through a link inside the workspace (target/cheeta-bench-<variant>: esp-idf-sys finds the workspace from the target
# dir; on panda the link leads nowhere), with cheeta's nightly-2026-10-05 (its plain `nightly` is older and panics in
# esp-idf-svc), then copies the ELF and the bootloader into the NFS tree, target/bench-<variant>-cheeta, where
# flash.sh on panda finds them. Prints the ELF's path there last.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
variant=${1:?usage: cheeta.sh <variant>}
shift
# shellcheck source=/dev/null
source "$here/variants/$variant.env"
avionics=$(dirname "$here")
link=$avionics/target/cheeta-bench-$variant
out=$avionics/target/bench-$variant-cheeta
ssh cheeta bash -s -- "$here" "$variant" "$link" "$out" "$target" "$@" >&2 <<'REMOTE'
set -euo pipefail
here=$1 variant=$2 link=$3 out=$4 target=$5
shift 5
mkdir -p "$HOME/tmp/bench-$variant"
ln -sfn "$HOME/tmp/bench-$variant" "$link"
cd "$here"
RUSTUP_TOOLCHAIN=nightly-2026-10-05 COLUDO_BENCH_TARGET_DIR="$link" ./build.sh "$variant" "$@" > /dev/null
release=$link/$target/release
loader=$(find "$release/build" -path '*esp-idf-sys*/out/build/bootloader/bootloader.bin' -printf '%T@ %p\n' |
    sort -n | tail -1 | cut -d' ' -f2)
[ -n "$loader" ] || { echo "no bootloader.bin in the cheeta build" >&2; exit 1; }
rm -rf "$out"
relative=${loader#"$release"/}
mkdir -p "$out/$(dirname "$relative")"
cp "$release/coludo_bench" "$out/"
cp "$loader" "$out/$relative"
REMOTE
echo "$out/coludo_bench"
