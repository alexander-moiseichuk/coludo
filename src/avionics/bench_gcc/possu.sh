#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# bench_gcc's build on possu (the operator: heavy builds there, ~/src its own disk): possu.sh <chip>. Prints the ELF's
# path last, which panda reads over NFS for bench/flash.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
ssh possu "$(printf %q "$here/build.sh") $(printf %q "${1:?usage: possu.sh <esp32s3|esp32p4|esp32c5>}")"
