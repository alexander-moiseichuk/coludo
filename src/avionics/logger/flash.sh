#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# Flash the nose logger onto the ESP32-C6 SuperMini: the bootloader esp-idf-sys built for THIS sdkconfig (4 MB flash),
# partitions.csv's table (PARTITIONS names another: proper/flash.sh), and the app in the factory slot. esptool, not
# espflash: espflash's transfers failed on this board. Through a USB hub a long transfer to the C6's own USB corrupts
# (2026-10-18, the logger behind the bench hub: "the chip stopped responding" every time), so when the one write fails
# the app goes again in verified 16 KB pieces, each retried, and the whole flash is verified by digest at the end.
# PORT names the serial port: find the C6 by its USB serial in /sys/class/tty/ttyACM*/device/../serial, never by
# probing every port with esptool (its connect resets any ESP32 it reaches).
set -euo pipefail
elf=${1:?usage: PORT=/dev/ttyACMn flash.sh <elf>}
port=${PORT:?PORT=/dev/ttyACMn: the C6, by its USB serial}
here=$(cd "$(dirname "$0")" && pwd)
partitions=${PARTITIONS:-$here/partitions.csv}
build=$(dirname "$elf")
idf_build=$(find "$build/build" -path '*esp-idf-sys*/out/build/bootloader/bootloader.bin' -printf '%T@ %p\n' |
    sort -n | tail -1 | cut -d' ' -f2 | xargs -r dirname | xargs -r dirname)
[ -n "$idf_build" ] || { echo "no bootloader.bin under $build/build -- build first" >&2; exit 1; }
idf_path=$(grep -m1 '^IDF_PATH:' "$idf_build/CMakeCache.txt" 2>/dev/null | cut -d= -f2 || true)
idf_path=${idf_path:-$HOME/.espressif/esp-idf/v5.5.6}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
esptool --chip esp32c6 elf2image --flash-size 4MB -o "$work/app.bin" "$elf" >/dev/null
python3 "$idf_path/components/partition_table/gen_esp32part.py" -q "$partitions" "$work/partitions.bin"
factory=$(awk -F, '$1 ~ /^factory/ {gsub(/ /, "", $4); print $4}' "$partitions")
# every esptool call under a timeout: behind the hub a call can also hang for good (seen after "Running stub
# flasher"), not only fail; a direct port writes the whole image in ~20 s
if ! timeout 180 esptool --chip esp32c6 --port "$port" write-flash --flash-size 4MB \
    0x0 "$idf_build/bootloader/bootloader.bin" 0x8000 "$work/partitions.bin" "$factory" "$work/app.bin"; then
    echo "flash.sh: the one write failed (a hub?): writing in verified 16 KB pieces" >&2
    for attempt in $(seq 1 12); do
        sleep 2
        timeout 30 esptool --chip esp32c6 --port "$port" write-flash --flash-size 4MB \
            0x0 "$idf_build/bootloader/bootloader.bin" 0x8000 "$work/partitions.bin" >"$work/piece.log" 2>&1 &&
            [ "$(grep -c 'Hash of data verified' "$work/piece.log")" -eq 2 ] && break
        [ "$attempt" -lt 12 ] || { tail -3 "$work/piece.log" >&2; echo "flash.sh: the bootloader failed 12 times" >&2; exit 1; }
    done
    split -b 16384 -d -a 3 "$work/app.bin" "$work/piece_"
    for piece in "$work"/piece_*; do
        offset=$(printf '0x%x' $((factory + 10#${piece##*_} * 16384)))
        for attempt in $(seq 1 12); do
            if timeout 25 esptool --chip esp32c6 --port "$port" write-flash --flash-size 4MB "$offset" "$piece" \
                >"$work/piece.log" 2>&1 && grep -q 'Hash of data verified' "$work/piece.log"; then
                break
            fi
            [ "$attempt" -lt 12 ] || { tail -3 "$work/piece.log" >&2; echo "flash.sh: $offset failed 12 times" >&2; exit 1; }
            sleep 3
        done
    done
    for attempt in 1 2 3 4 5; do
        timeout 60 esptool --chip esp32c6 --port "$port" verify-flash \
            0x0 "$idf_build/bootloader/bootloader.bin" 0x8000 "$work/partitions.bin" "$factory" "$work/app.bin" && break
        [ "$attempt" -lt 5 ] || exit 1
        sleep 3
    done
fi
