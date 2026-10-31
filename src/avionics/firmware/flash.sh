#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# Flash the avionics firmware: the cargo runner (`cargo run --release`), or by hand with an .elf path.
#
# The same steps ESP-IDF itself takes: esptool elf2image makes the app image (stamped for chip revisions
# v1.0..v1.99, as the sdkconfig selects -- the fleet's v1.3), IDF's gen_esp32part.py the partition table, and
# esptool writes them with the bootloader esp-idf-sys built for THIS sdkconfig. espflash is not used: it
# rejects custom partition subtypes and cannot package an XIP-from-PSRAM image.
#
# The app goes to the first OTA slot (ota_0, partitions.csv) and otadata is written erased, so the bootloader boots
# exactly that image whatever an earlier OTA selected. Only the bootloader, the table, otadata and ota_0 are written:
# the settings (cfg, nvs) and the telemetry ring survive a reflash.
# PORT overrides the serial port (default /dev/ttyACM0), BAUD the flashing rate (default 921600).
#
# The board is checked first, before a byte is written:
# - the silicon: this build is for P4 revision v1.x only (sdkconfig ESP32P4_SELECTS_REV_LESS_V3; IDF supports v1.x and
#   v3.x in mutually exclusive builds). The fleet has both: the v1.3 WaveShare boards and five bought in October 2026
#   of v3.2, whose bootloader would never start this image;
# - the flash: partitions.csv needs the WaveShare P4-WIFI6's 32 MB (two 4 MB app slots and the 20 MiB ring); other P4
#   boards carry 16 MB.
set -euo pipefail
elf=${1:?usage: flash.sh <elf>}
port=${PORT:-/dev/ttyACM0}
chip=$(esptool --chip esp32p4 --port "$port" --baud 115200 flash-id 2>&1 | sed 's/\x1b\[[0-9;]*[A-Za-z]//g' || true)
revision=$(sed -n 's/.*(revision v\([0-9]*\.[0-9]*\)).*/\1/p' <<< "$chip" | head -1)
size=$(sed -n 's/.*Detected flash size: *\([0-9]*MB\).*/\1/p' <<< "$chip" | head -1)
refuse() {
    echo "$port: $*; nothing written" >&2
    exit 1
}
case "$revision" in
    1.*) ;;
    '') echo "esptool said:" >&2
        echo "$chip" >&2
        refuse "no chip revision read (is the board in download mode?)" ;;
    *) refuse "ESP32-P4 revision v$revision -- this build is for v1.x only (the v3.x boards need their own build," \
        "sdkconfig ESP32P4_SELECTS_REV_LESS_V3 off)" ;;
esac
[ "$size" = 32MB ] || refuse "flash ${size:-unknown} -- partitions.csv needs 32 MB (the WaveShare P4-WIFI6)"
echo "$port: ESP32-P4 revision v$revision, flash $size"
here=$(cd "$(dirname "$0")" && pwd)
build=$(dirname "$elf")
# the newest: cargo keeps one build dir per esp-idf-sys configuration (build/esp-idf-sys/<hash>/out/...)
idf_build=$(find "$build/build" -path '*esp-idf-sys*/out/build/bootloader/bootloader.bin' -printf '%T@ %p\n' |
    sort -n | tail -1 | cut -d' ' -f2 | xargs -r dirname | xargs -r dirname)
[ -n "$idf_build" ] || { echo "no bootloader.bin under $build/build -- build first" >&2; exit 1; }
idf_path=$(grep -m1 '^IDF_PATH:' "$idf_build/CMakeCache.txt" 2>/dev/null | cut -d= -f2 || true)
idf_path=${idf_path:-$HOME/.espressif/esp-idf/v5.5.5}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
esptool --chip esp32p4 elf2image --flash-mode qio --flash-freq 80m --flash-size 32MB \
    --min-rev-full 100 --max-rev-full 199 --elf-sha256-offset 0xb0 -o "$work/app.bin" "$elf" >/dev/null
python3 "$idf_path/components/partition_table/gen_esp32part.py" -q "$here/partitions.csv" "$work/partitions.bin"
# the slots' offsets come from the table itself, never a second copy of them here
otadata=$(awk -F, '$1 ~ /^otadata/ {gsub(/ /, "", $4); print $4}' "$here/partitions.csv")
ota_0=$(awk -F, '$1 ~ /^ota_0/ {gsub(/ /, "", $4); print $4}' "$here/partitions.csv")
ota_1=$(awk -F, '$1 ~ /^ota_1/ {gsub(/ /, "", $4); print $4}' "$here/partitions.csv")
otadata_size=$(awk -F, '$1 ~ /^otadata/ {gsub(/ /, "", $5); print $5}' "$here/partitions.csv")
[ -n "$otadata" ] && [ -n "$ota_0" ] && [ -n "$ota_1" ] || { echo "partitions.csv has no otadata/ota_0/ota_1" >&2; exit 1; }
# erased otadata = no OTA selection recorded: the bootloader boots ota_0, the image written here. A selection an
# earlier OTA left would otherwise keep booting that older build from the other slot.
head -c $((otadata_size)) /dev/zero | tr '\0' '\377' > "$work/otadata.bin"
# ...and the other slot's image header erased, so no fallback or rollback can ever land on a stale build there
head -c 4096 /dev/zero | tr '\0' '\377' > "$work/invalid.bin"
esptool --chip esp32p4 --port "$port" --baud "${BAUD:-921600}" write-flash \
    0x2000 "$idf_build/bootloader/bootloader.bin" 0x8000 "$work/partitions.bin" \
    "$otadata" "$work/otadata.bin" "$ota_0" "$work/app.bin" "$ota_1" "$work/invalid.bin"
