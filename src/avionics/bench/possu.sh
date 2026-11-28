#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# A variant's first, full build on possu (the operator, 2026-11-14: possu, the host that serves ~/src, takes the heavy
# builds; incremental ones stay on panda): possu.sh <variant> [cargo build arguments]. ~/src is possu's own disk, so
# the build goes straight into the workspace, target/possu-bench-<variant>: a directory, not a link, which panda reads
# over NFS, so flash.sh there takes the ELF where it is. It builds with nightly-2026-10-05, panda's compiler (possu's
# plain `nightly` is a later one), unless the variant names a toolchain of its own (the S3: `esp`, on possu alone).
# Prints the ELF's path last.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
variant=${1:?usage: possu.sh <variant> [cargo build arguments]}
shift
[ -f "$here/variants/$variant.env" ] || { echo "no variant $variant ($here/variants/$variant.env)" >&2; exit 1; }
target_dir=$(dirname "$here")/target/possu-bench-$variant
remote="cd $(printf %q "$here") && RUSTUP_TOOLCHAIN=nightly-2026-10-05 COLUDO_BENCH_TARGET_DIR=$(printf %q "$target_dir")"
remote="$remote ./build.sh $(printf '%q ' "$variant" "$@")"
ssh possu "$remote"
