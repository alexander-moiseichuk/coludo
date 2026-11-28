#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# Build bench_gcc for one chip: build.sh <esp32s3|esp32p4|esp32c5>, where ESP-IDF v5.5.5 is (possu: possu.sh runs it
# there). The run's variant is the Rust variant it mirrors with -gcc (s3-gcc, p4-v1-gcc, c5-gcc), so bench/flash.sh
# <that Rust variant> <elf> flashes it, checked against the same chip, flash and table. The build goes into
# src/avionics/target/possu-bench-gcc-<chip>, its sdkconfig with it; the commit is stamped as the Rust runner stamps
# it, -dirty when what the binary is made of has changes. Prints the ELF's path last.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
target=${1:?usage: build.sh <esp32s3|esp32p4|esp32c5>}
case $target in
    esp32s3) variant=s3-gcc ;;
    esp32p4) variant=p4-v1-gcc ;;
    esp32c5) variant=c5-gcc ;;
    *) echo "no bench_gcc settings for $target" >&2; exit 1 ;;
esac
idf=$HOME/.espressif/esp-idf/v5.5.5
[ -d "$idf" ] || { echo "no ESP-IDF v5.5.5 on $(hostname)" >&2; exit 1; }
# espup's Xtensa GCC (for Rust, a newer one) must not shadow the one ESP-IDF v5.5.5 checks for
PATH=$(tr ':' '\n' <<< "$PATH" | grep -v '/\.rustup/toolchains/' | paste -sd: -)
set +u
# shellcheck source=/dev/null
. "$idf/export.sh" > /dev/null
set -u
# the chip's GCC at the version ESP-IDF recommends: export.sh exports the compilers of the chips ESP-IDF was installed
# for only (possu's v5.5.5: the RISC-V ones), while embuild fetched the Xtensa one for the Rust S3 build beside them
case $target in
    esp32s3) tool=xtensa-esp-elf ;;
    *) tool=riscv32-esp-elf ;;
esac
version=$(python3 -c 'import json, sys; tools = json.load(open(sys.argv[1]))["tools"]
print(next(v["name"] for t in tools if t["name"] == sys.argv[2] for v in t["versions"] if v.get("status") == "recommended"))' \
    "$idf/tools/tools.json" "$tool")
compiler=$HOME/.espressif/tools/$tool/$version/$tool/bin
[ -d "$compiler" ] || { echo "no $tool $version under ~/.espressif/tools on $(hostname)" >&2; exit 1; }
PATH=$compiler:$PATH
avionics=$(dirname "$here")
top=$(git -C "$here" rev-parse --show-toplevel)
commit=$(git -C "$top" rev-parse --short=12 HEAD)
sources=(src/avionics/bench_gcc src/avionics/bench/partitions src/avionics/firmware/partitions.csv)
[ -n "$(git -C "$top" status --porcelain --untracked-files=no -- "${sources[@]}")" ] && commit=$commit-dirty
build=$avionics/target/possu-bench-gcc-$target
cd "$here"
idf.py -B "$build" -D SDKCONFIG="$build/sdkconfig" -D IDF_TARGET="$target" -D COLUDO_BENCH_COMMIT="$commit" \
    -D COLUDO_BENCH_VARIANT="$variant" build >&2
echo "$build/bench_gcc.elf"
