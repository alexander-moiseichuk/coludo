#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# Flash coludo_bench onto an RP2350 board: [PORT=<its port, by id>] flash.sh [elf]. The ELF becomes a UF2
# (elf2uf2.py) that is copied onto the BOOTSEL drive (label RP2350). A board running coludo_bench is put into BOOTSEL
# by a 1200-baud touch on PORT; otherwise hold BOOTSEL while plugging it in (or BOOT + RESET). The bootrom reboots
# into the new image once the copy completes. The drive is mounted with sudo (passwordless on panda) and unmounted.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
elf=${1:-$here/../target/bench-rp2350/thumbv8m.main-none-eabihf/release/coludo_bench}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
python3 "$here/elf2uf2.py" "$elf" "$work/coludo_bench.uf2"
drive() { lsblk -rpno NAME,LABEL | awk '$2 == "RP2350" {print $1}' | head -1; }
if [ -z "$(drive)" ] && [ -n "${PORT:-}" ] && [ -e "$PORT" ]; then
    python3 -c "import serial, sys; link = serial.Serial(sys.argv[1], 1200); link.dtr = False; link.close()" "$PORT" || true
fi
for _ in $(seq 60); do
    [ -n "$(drive)" ] && break
    sleep 0.5
done
device=$(drive)
[ -n "$device" ] || { echo "no RP2350 BOOTSEL drive: hold BOOTSEL while plugging the board in" >&2; exit 1; }
mount=$work/mount
mkdir -p "$mount"
sudo mount "$device" "$mount"
sudo cp "$work/coludo_bench.uf2" "$mount/"
sync
sudo umount "$mount" 2>/dev/null || true
echo "$device: coludo_bench copied; the board reboots into it"
