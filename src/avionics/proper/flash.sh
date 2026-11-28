#!/bin/bash
# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# Flash proper onto its XIAO ESP32-C6: the nose logger's flash.sh (the same C6 and 4 MB flash, esptool, the hub
# fallback) with proper's partition table. Nothing is erased: NVS (0x9000) keeps the dividers' trims and the
# cable's colours.
# PORT names the serial port: find proper by its USB serial in /sys/class/tty/ttyACM*/device/../serial.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
PARTITIONS="$here/partitions.csv" exec "$here/../logger/flash.sh" "$@"
