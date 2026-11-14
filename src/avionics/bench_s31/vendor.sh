#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# esp-idf-sys 0.38.1 with the ESP32-S31 in its chip table, for this workspace's [patch.crates-io]: vendor.sh copies the
# release out of cargo's registry (fetching the main workspace's crates first when it is not there) into esp-idf-sys/
# and applies esp-idf-sys-s31.patch. bench/build.sh runs it before an s31 build; once the copy is in place it returns
# at once. The copy is made under a temporary name and renamed when patched, so a stopped run leaves no half copy.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
version=0.38.1
copy=$here/esp-idf-sys
[ -f "$copy/.coludo-patched" ] && exit 0
registry=${CARGO_HOME:-$HOME/.cargo}/registry/src
find_release() { find "$registry" -maxdepth 2 -type d -name "esp-idf-sys-$version" 2>/dev/null | head -1; }
release=$(find_release)
if [ -z "$release" ]; then
    cargo fetch --manifest-path "$here/../Cargo.toml" >&2
    release=$(find_release)
fi
[ -n "$release" ] || { echo "no esp-idf-sys $version under $registry" >&2; exit 1; }
rm -rf "$copy.incoming"
cp -R "$release" "$copy.incoming"
chmod -R u+w "$copy.incoming"
patch --quiet -d "$copy.incoming" -p1 < "$here/esp-idf-sys-s31.patch"
touch "$copy.incoming/.coludo-patched"
rm -rf "$copy"
mv "$copy.incoming" "$copy"
echo "vendored esp-idf-sys $version with the ESP32-S31 into $copy" >&2
