#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# Flash coludo_bench: PORT=<the board's port, by id> flash.sh <variant> <elf>. The board is checked against the variant
# before a byte is written -- the chip, its silicon revision (the P4's v1.x and v3.x builds are mutually exclusive),
# that its flash is at least the variant's, and that it already holds the variant's partition table or none -- then
# the steps ESP-IDF takes: esptool elf2image for the app, IDF's gen_esp32part.py for the variant's table, and the
# bootloader esp-idf-sys built for this variant's sdkconfig.
#
# The table check guards what the run itself overwrites: the app slot, and the scratch region its flash cases erase.
# Both are free only on a board already on this table; on another one they can hold data -- MicroPython's filesystem
# past its app, a logger's records. Such a board is refused with its table printed, until OVERWRITE=yes says the
# operator has looked (a board's first bench run over its factory app, say).
#
# A chip whose read-flash returns wrong data (the S31's ROM: one stream at every address) has its table checked by the
# ROM's MD5 instead (`flash_read=md5` in the variant), and a variant may hold esptool at one baud (`baud`).
#
# Written: the bootloader, the table, an erased otadata (so the bootloader boots the first app slot) and the app into
# that slot. Nothing else: on the WaveShare's flight table the settings (nvs, cfg), the panic log and the telemetry
# ring stay as they are, and firmware/flash.sh puts the flight firmware back the same way.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
variant=${1:?usage: PORT=/dev/serial/by-id/... flash.sh <variant> <elf>}
elf=${2:?usage: PORT=/dev/serial/by-id/... flash.sh <variant> <elf>}
port=${PORT:?PORT names the board, by id (never probe every port: esptool resets what it reaches)}
# shellcheck source=/dev/null
source "$here/variants/$variant.env"
refuse() {
    echo "$port: $*; nothing written" >&2
    exit 1
}
# esptool's flasher stub, unless the variant has the chip's ROM loader do it all (stub=no). A ROM-only chip also stays
# in its ROM loader from the first session to the last (no reset into the app between them): the XIAO C5's
# USB-Serial/JTAG wedged, stub or none, when the second session reset it while the first one's reset had the app
# booting. `held` keeps the ROM loader up after a session, `kept` joins the one up, and `leave` ends the last with
# a watchdog reset: a plain RTS reset there brought the C5 straight back to download mode, silent.
loader=() held=() kept=() leave=()
if [ "${stub:-yes}" = no ]; then
    loader=(--no-stub)
    held=(--after no-reset)
    kept=(--before no-reset)
    leave=(--after watchdog-reset)
fi
answer=$(esptool --chip "$mcu" --port "$port" --baud 115200 "${loader[@]}" "${held[@]}" flash-id 2>&1 |
    sed 's/\x1b\[[0-9;]*[A-Za-z]//g' || true)
found=$(sed -n 's/.*(revision v\([0-9]*\.[0-9]*\)).*/\1/p' <<< "$answer" | head -1)
size=$(sed -n 's/.*Detected flash size: *\([0-9]*\)MB.*/\1/p' <<< "$answer" | head -1)
[ -n "$found" ] || { echo "$answer" >&2; refuse "no $mcu answered (wrong chip, or not in download mode?)"; }
if [ "$revision" != any ] && [ "${found%%.*}" != "$revision" ]; then
    refuse "$mcu revision v$found -- the $variant build is for v$revision.x"
fi
[ -n "$size" ] && [ "$size" -ge "${flash_size%MB}" ] || refuse "flash ${size:-unknown} MB -- the $variant table needs $flash_size"
echo "$port: $mcu revision v$found, flash ${size} MB"
build=$(dirname "$elf")
if [ -f "$build/bootloader/bootloader.bin" ] && [ -f "$build/CMakeCache.txt" ]; then
    # an ESP-IDF project's own build (bench_gcc): the ELF beside its bootloader and CMake cache
    idf_build=$build
else
    idf_build=$(find "$build/build" -path '*esp-idf-sys*/out/build/bootloader/bootloader.bin' -printf '%T@ %p\n' |
        sort -n | tail -1 | cut -d' ' -f2 | xargs -r dirname | xargs -r dirname)
fi
[ -n "$idf_build" ] || { echo "no bootloader.bin under $build/build -- build first" >&2; exit 1; }
idf_path=$(grep -m1 '^IDF_PATH:' "$idf_build/CMakeCache.txt" 2>/dev/null | cut -d= -f2 || true)
idf_path=${idf_path:-$HOME/.espressif/esp-idf/v5.5.5}
# a tree only the build host holds (the S31's ESP-IDF master on possu): any ESP-IDF's table tool writes the same table
[ -d "$idf_path" ] || idf_path=$HOME/.espressif/esp-idf/v5.5.5
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
image=(--flash-size "$flash_size" --elf-sha256-offset 0xb0)
[ -n "$flash_mode" ] && image+=(--flash-mode "$flash_mode")
[ -n "$flash_freq" ] && image+=(--flash-freq "$flash_freq")
[ -n "$rev_min_full" ] && image+=(--min-rev-full "$rev_min_full" --max-rev-full "$rev_max_full")
esptool --chip "$mcu" elf2image "${image[@]}" -o "$work/app.bin" "$elf" >/dev/null
table=$here/$partitions
python3 "$idf_path/components/partition_table/gen_esp32part.py" -q "$table" "$work/partitions.bin"
# the board's own table: the variant's, byte for byte, or none (all erased); anything else only with OVERWRITE=yes
overwrite="the run would overwrite its app slot and erase its scratch region; OVERWRITE=yes once you have looked"
if [ "${flash_read:-}" = md5 ]; then
    # the ROM's MD5 of the table's region, against the variant's table and then against an erased one
    head -c "$(stat -c %s "$work/partitions.bin")" /dev/zero | tr '\0' '\377' > "$work/erased.bin"
    holds() {
        esptool --chip "$mcu" --port "$port" --baud 115200 "${loader[@]}" "${kept[@]}" "${held[@]}" verify-flash 0x8000 \
            "$1" > /dev/null 2>&1
    }
    if ! holds "$work/partitions.bin" && ! holds "$work/erased.bin"; then
        echo "$port holds another partition table (this chip's read-flash cannot show which)" >&2
        [ "${OVERWRITE:-}" = yes ] || refuse "$overwrite"
    fi
else
    esptool --chip "$mcu" --port "$port" --baud 115200 "${loader[@]}" "${kept[@]}" "${held[@]}" read-flash 0x8000 0xc00 \
        "$work/board.bin" > /dev/null 2>&1 || refuse "its partition table could not be read"
    if ! cmp -s "$work/board.bin" "$work/partitions.bin" && [ "$(tr -d '\377' < "$work/board.bin" | wc -c)" -gt 0 ]; then
        echo "$port holds another partition table:" >&2
        python3 "$idf_path/components/partition_table/gen_esp32part.py" -q "$work/board.bin" >&2 2> /dev/null ||
            echo "(not one gen_esp32part.py reads)" >&2
        [ "${OVERWRITE:-}" = yes ] || refuse "$overwrite"
    fi
fi
# the first app slot, and otadata when the table has one, from the table itself
field() { awk -F, -v name="$1" -v column="$2" '$1 ~ "^"name {gsub(/ /, "", $column); print $column; exit}' "$table"; }
app=$(field ota_0 4)
app=${app:-$(field factory 4)}
[ -n "$app" ] || { echo "$table has no ota_0 or factory slot" >&2; exit 1; }
writes=("$bootloader_offset" "$idf_build/bootloader/bootloader.bin" 0x8000 "$work/partitions.bin")
otadata=$(field otadata 4)
if [ -n "$otadata" ]; then
    head -c $(($(field otadata 5))) /dev/zero | tr '\0' '\377' > "$work/otadata.bin"
    writes+=("$otadata" "$work/otadata.bin")
fi
writes+=("$app" "$work/app.bin")
esptool --chip "$mcu" --port "$port" --baud "${BAUD:-${baud:-921600}}" "${loader[@]}" "${kept[@]}" "${leave[@]}" write-flash \
    "${writes[@]}"
