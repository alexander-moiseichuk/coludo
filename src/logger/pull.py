#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

Read the Rust nose logger out (doc/specs/logger.md "Text export"): its console prints each flash sector as a text
segment of the old CLG3 records, and this writes them back as `bBBBBB_sSSSS.bin` files that decode.py, flight.py and
flight_plots.py read as they read the MicroPython logger's.

    python3 src/logger/pull.py -o launches/<date>/<airframe>/logger           # the newest boot
    python3 src/logger/pull.py -o <dir> --boot 7                               # one boot
    python3 src/logger/pull.py -o <dir> --all                                  # every boot on the flash

A segment is `segment <boot> <number> <period_us> <mcu_ms>`, its rows `<ms>;<ax>;<ay>;<az>;<gx>;<gy>;<gz>;<pressure>;
<temperature>`, its events `event <name> <ms>`, and `end <rows> <crc32>` (zlib's CRC-32 over the rows, each with its
`\\n`). The console's text is not byte-exact (it turns `\\n` into `\\r\\n`, and a USB hub drops bytes), so every segment
is checked, and one that fails, or never arrives (the closing `export :: <n> segments` counts them), is asked
for again (`export <boot> <number>`).

Consecutive segments of a boot go into one CLG3 file until it holds 12,000 records (~15 s at the full rate), as the old
logger's segments held ~15 s. The CLG3 header's period is the millisecond the timestamps resolve (1 at 800 Hz); its
MCU clock is the clock at the file's last record as the last sector's opening clock gives it, so decode.py's "sensor
timeline vs MCU clock" reads the sensor clock's drift. The events go to `events.txt` beside the files (`boot ms
name`).

The port is the Espressif USB console that answers `status` as the logger does (the flight recorder's C6 answers
otherwise); --port names one. It is opened with DTR and RTS both asserted: releasing them one after the other passes
through "RTS alone", which resets the board.
"""
import argparse
import binascii
import glob
import os
import re
import struct
import sys
import time

_PRODUCT: str = 'USB JTAG/serial debug unit'
_LOG_LINE: re.Pattern = re.compile(r'^[EWIDV] \(\d+\) ')
_RECORD: struct.Struct = struct.Struct('<I6hii')
_HEADER: struct.Struct = struct.Struct('<4sHHHHII')
_FILE_RECORDS: int = 12000
_RETRIES: int = 20  # behind the bench hub ~1 try in 3 of a full-rate segment came back whole (2026-10-18)
_TIMEOUT_S: float = 120.0


def parse_segments(text: str) -> tuple:
    """
    The segments in a console text, checked, and the numbers of those that failed.

    Returns:
        (segments, failed): segments maps a segment's number to a dict of boot, number, period_us, mcu_ms, records
        (the row tuples) and events ((name, ms) pairs), for each segment whose count and CRC matched; failed is the
        numbers of the segments that began but did not check out.
    """
    segments, failed = {}, []
    current = None
    for line in text.replace('\r', '').split('\n'):
        if _LOG_LINE.match(line):
            continue
        if line.startswith('segment '):
            if current is not None:
                failed.append(current['number'])
            fields = line.split()
            if len(fields) != 5 or not all(field.isdigit() for field in fields[1:]):
                current = None
                continue
            boot, number, period_us, mcu_ms = (int(field) for field in fields[1:])
            current = {'boot': boot, 'number': number, 'period_us': period_us, 'mcu_ms': mcu_ms, 'records': [],
                       'events': [], 'text': []}
        elif current is None:
            continue
        elif line.startswith('event '):
            fields = line.split()
            if len(fields) == 3 and fields[2].isdigit():
                current['events'].append((fields[1], int(fields[2])))
        elif line.startswith('end '):
            fields = line.split()
            rows = ''.join(row + '\n' for row in current['text'])
            good = (len(fields) == 3 and fields[1].isdigit() and int(fields[1]) == len(current['text'])
                    and '%08x' % binascii.crc32(rows.encode()) == fields[2])
            if good:
                try:
                    current['records'] = [tuple(int(cell) for cell in row.split(';')) for row in current['text']]
                except ValueError:
                    good = False
                good = good and all(len(record) == 9 for record in current['records'])
            if good:
                del current['text']
                segments[current['number']] = current
            else:
                failed.append(current['number'])
            current = None
        elif line:
            # a row, or a fragment of one the way damaged: the count and the CRC tell
            current['text'].append(line)
    if current is not None:
        failed.append(current['number'])
    return segments, failed


def clg3_files(boot: int, segments: list) -> list:
    """
    `segments` (one boot's, in order) as CLG3 files: (name, bytes) pairs of at most _FILE_RECORDS records each, cut
    only between segments.
    """
    files, group = [], []

    def close() -> None:
        records = [record for segment in group for record in segment['records']]
        if not records:
            return
        period_ms = max(1, group[0]['period_us'] // 1000)
        # the MCU clock at the last record, as the old header's: the last sector's opening clock moved on by the
        # sensor's time since that sector's first record, so decode.py's check reads the drift up to that opening
        last = [segment for segment in group if segment['records']][-1]
        mcu = last['mcu_ms'] + ((records[-1][0] - last['records'][0][0]) & 0xFFFFFFFF)
        header = _HEADER.pack(b'CLG3', _RECORD.size, period_ms, boot & 0xFFFF, len(files), len(records),
                              mcu & 0xFFFFFFFF)
        body = b''.join(_RECORD.pack(*record) for record in records)
        files.append(('b%05d_s%04d.bin' % (boot, len(files)), header + body))

    count = 0
    for segment in segments:
        if group and count + len(segment['records']) > _FILE_RECORDS:
            close()
            group, count = [], 0
        group.append(segment)
        count += len(segment['records'])
    close()
    return files


def find_ports() -> list:
    """The Espressif USB console ports, by their USB product."""
    ports = []
    for tty in sorted(glob.glob('/sys/class/tty/ttyACM*')):
        try:
            with open(os.path.join(tty, 'device', '..', 'product')) as product:
                if product.read().strip() == _PRODUCT:
                    ports.append('/dev/' + os.path.basename(tty))
        except OSError:
            continue
    return ports


class Console:
    """The logger's console: a command, then everything it printed until its `<command> ::` or `err` line."""

    def __init__(self, port: str) -> None:
        import serial  # only here: the parsers above are host-testable without pyserial
        self._serial = serial.Serial()
        self._serial.port = port
        self._serial.baudrate = 115200
        self._serial.timeout = 0.2
        self._serial.dtr = True
        self._serial.rts = True
        self._serial.open()
        time.sleep(0.3)
        self._serial.reset_input_buffer()

    def ask(self, line: str, timeout_s: float = _TIMEOUT_S) -> str:
        """Send `line`; return the text until its reply ends (`<command> ::` or `err <command>`), or the timeout."""
        command = line.split()[0]
        self._serial.write((line + '\n').encode())
        received = bytearray()
        deadline = time.monotonic() + timeout_s
        ends = (('\n%s ::' % command).encode(), ('\nerr %s' % command).encode())
        while time.monotonic() < deadline:
            received += self._serial.read(1 << 16)
            tail = received[-4096:]
            if received.endswith(b'\n') and any(end in tail for end in ends):
                break
        return received.decode(errors='replace')

    def close(self) -> None:
        """The port closed, DTR and RTS left as they were."""
        self._serial.close()


def logger_port(port: str) -> Console:
    """The console on `port`, or on the one Espressif port that answers `status` as the logger does."""
    candidates = [port] if port else find_ports()
    for candidate in candidates:
        console = Console(candidate)
        # three tries: a reply can be lost on the way, as any line can
        if any('status :: boot' in console.ask('status', 3.0) for _try in range(3)):
            return console
        console.close()
    raise SystemExit('no nose logger answered on %s -- name its port with --port' % (candidates or 'no port'))


def pull(console: Console, boot: int, out: str) -> tuple:
    """`boot`'s segments read, checked and asked again where they failed; its CLG3 files and events written."""
    text = console.ask('export %d' % boot)
    segments, failed = parse_segments(text)
    # a segment whose whole text the way lost never began: the closing count names it
    total = re.search(r'^export :: (\d+) segments', text.replace('\r', ''), re.M)
    if total:
        failed += [number for number in range(int(total.group(1))) if number not in segments]
    for number in sorted(set(failed)):
        for _attempt in range(_RETRIES):
            again, _ = parse_segments(console.ask('export %d %d' % (boot, number)))
            if number in again:
                segments[number] = again[number]
                break
        else:
            raise SystemExit('boot %d segment %d never read back whole in %d tries' % (boot, number, _RETRIES))
    ordered = [segments[number] for number in sorted(segments)]
    numbers = [segment['number'] for segment in ordered]
    if numbers != list(range(len(numbers))):
        missing = sorted(set(range(max(numbers) + 1)) - set(numbers)) if numbers else []
        raise SystemExit('boot %d: segments %s never arrived' % (boot, missing))
    os.makedirs(out, exist_ok=True)
    files = clg3_files(boot, ordered)
    for name, data in files:
        with open(os.path.join(out, name), 'wb') as handle:
            handle.write(data)
    events = [(boot, ms, name) for segment in ordered for name, ms in segment['events']]
    if events:
        with open(os.path.join(out, 'events.txt'), 'a') as handle:
            for event in events:
                handle.write('%d %d %s\n' % event)
    records = sum(len(segment['records']) for segment in ordered)
    return len(ordered), records, len(files), events, len(set(failed))


def main() -> None:
    """Command line: find the logger, read the boots asked for, write their files."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('-o', '--out', required=True, help='the folder the .bin files go to')
    parser.add_argument('--boot', type=int, help='one boot (default: the newest)')
    parser.add_argument('--all', action='store_true', help='every boot on the flash')
    parser.add_argument('--port', help='the logger\'s port (default: the Espressif console that answers as one)')
    args = parser.parse_args()
    console = logger_port(args.port)
    boots = [int(match) for match in re.findall(r'^boot (\d+) ', console.ask('list', 10.0).replace('\r', ''), re.M)]
    if not boots:
        raise SystemExit('the logger holds no boot')
    chosen = boots if args.all else [args.boot if args.boot is not None else boots[-1]]
    for boot in chosen:
        if boot not in boots:
            raise SystemExit('boot %d is not on the flash (it holds %s)' % (boot, boots))
        segments, records, files, events, retried = pull(console, boot, args.out)
        print('boot %d: %d segments, %d records -> %d files in %s (%d segments asked again)%s' % (
            boot, segments, records, files, args.out, retried,
            ''.join('; %s at %d ms' % (name, ms) for _boot, ms, name in events)))
    console.close()


if __name__ == '__main__':
    sys.exit(main())
