#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

proper's kept state from the host, over its USB console (doc/specs/proper.md "Command line: GCL"): a backup before its
XIAO ESP32-C6 is replaced, and the restore onto the new one.

  tools/proper_backup.py backup [-o <dir>] [--raw]  # settings.json + field_log.txt (+ nvs.bin, log.bin with --raw)
  tools/proper_backup.py restore <dir>              # the settings and the cable's colours written back, read back

What NVS keeps (proper/src/settings.rs): the INA226's `zero_ua` and `current_ppm`, the dividers' `vbus_ppm` and
`cell_ppm`, the cable's colours. The backup reads them as the console shows them (`settings`, `cable`), the field log
as text (`log read`), and with --raw the two partitions' images through esptool (whose connect resets proper; the
images are what `esptool write-flash 0x9000 nvs.bin` puts back when the console cannot). The ALERT's limit is not
kept across a reset, so it is shown, never restored.

The restore goes through `settings set` and `cable colour`, the commands the settings page and the operator use, each
held to its bounds on proper. The INA226 and its shunt stay on the perfboard, so `zero_ua` and `current_ppm` carry
over as they are; the divider trims fold in the C6's own ADC, so after a module swap a meter check (`power trim
vbus_mv= cell_mv=`) is worth its minute.

The backups are kept OUT of git: by default under ~/src/dooing/device_backups/coludo/proper/<time>/, the boards'
backups folder (its readme.md indexes them).

The port is found by its USB product (Espressif's "USB JTAG/serial debug unit": proper, the nose logger and the
flight recorder all show it) and the one answering `settings` as proper does; --port names one. It is opened with
DTR and RTS both asserted, which never resets the C6.
"""

import argparse
import glob
import json
import os
import subprocess
import sys
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'glider'))
import cc_protocol  # noqa: E402 -- the shared protocol module, from the firmware's tree

_PRODUCT: str = 'USB JTAG/serial debug unit'
_KEPT: tuple = ('zero_ua', 'current_ppm', 'vbus_ppm', 'cell_ppm')
_WIRES: range = range(1, 10)
_REPLY_S: float = 3.0
_LOG_CHUNK: int = 16384
_PARTITIONS: tuple = (('nvs.bin', 0x9000, 0x6000), ('log.bin', 0x210000, 0x1F0000))
_DEFAULT_ROOT: str = os.path.expanduser('~/src/dooing/device_backups/coludo/proper')


class Console:
    """proper's console on one port: a command sent, its reply line (and the lines it printed before) read."""

    def __init__(self, port: str):
        self.port: str = port
        self.link: serial.Serial = serial.Serial()
        self.link.port = port
        self.link.baudrate = 115200
        self.link.dtr = True
        self.link.rts = True
        self.link.timeout = 0.1
        self.link.open()
        time.sleep(0.3)
        self.link.reset_input_buffer()

    def ask(self, line: str) -> tuple:
        """
        Sends `line` and reads until its reply.

        Args:
            line - the command.

        Returns:
            (the reply line, `ok ...` or `err ...`; the lines printed before it, the log lines left out).

        Raises:
            TimeoutError - no reply in time.
        """
        self.link.write(line.encode() + b'\n')
        printed = []
        pending = b''
        deadline = time.time() + _REPLY_S
        while time.time() < deadline:
            pending += self.link.read(4096)
            while b'\n' in pending:
                raw, pending = pending.split(b'\n', 1)
                text = raw.decode(errors='replace').rstrip('\r')
                if text.startswith(('ok', 'err')):
                    return text, printed
                if text and text[:3] not in ('I (', 'W (', 'E (', 'D (', 'V ('):
                    printed.append(text)
        raise TimeoutError('%s: no reply to %r' % (self.port, line))

    def close(self) -> None:
        """The port closed."""
        self.link.close()


def readable(reply: str) -> str:
    """A reply line with its encoded tokens decoded, for the operator."""
    message = cc_protocol.parse(reply)
    words = [message.command or ''] + message.args + ['%s=%s' % pair for pair in message.named.items()]
    return ' '.join(words)


def candidates() -> list:
    """The ports whose USB product is an Espressif C6's, with their USB serials: [(port, serial)]."""
    found = []
    for tty in sorted(glob.glob('/sys/class/tty/ttyACM*')):
        device = os.path.join(tty, 'device', '..')
        try:
            with open(os.path.join(device, 'product')) as product:
                if product.read().strip() != _PRODUCT:
                    continue
            with open(os.path.join(device, 'serial')) as number:
                found.append(('/dev/' + os.path.basename(tty), number.read().strip()))
        except OSError:
            continue
    return found


def open_proper(port: str) -> tuple:
    """
    proper's console: on `port`, else the one C6 port that answers `settings` as proper does.

    Args:
        port - the port named, or None.

    Returns:
        (the Console, the module's USB serial or None).

    Raises:
        SystemExit - none, or more than one, answers.
    """
    if port:
        return Console(port), None
    answering = []
    for candidate, number in candidates():
        console = Console(candidate)
        reply = ''
        # proper's first reply after a power-on boot can stall ~2 s in the C6's TX FIFO (proper/src/console.rs), so
        # a second ask reads it
        for _ in range(2):
            try:
                reply, _ = console.ask('settings')
                break
            except TimeoutError:
                continue
        if reply.startswith('ok settings') and 'current_ppm=' in reply:
            answering.append((console, number))
        else:
            console.close()
    if len(answering) != 1:
        for console, _ in answering:
            console.close()
        raise SystemExit('proper ports: %s -- name one with --port' % ([c.port for c, _ in answering] or 'none'))
    return answering[0]


def settings_of(console: Console) -> dict:
    """
    What `settings` and `cable` show.

    Returns:
        {'settings': {key: int} for the kept keys, 'limit_ma': int or None, 'colours': {wire: name}}.

    Raises:
        RuntimeError - a reply that is not ok.
    """
    reply, _ = console.ask('settings')
    message = cc_protocol.parse(reply)
    if message.command != 'ok' or any(key not in message.named for key in _KEPT):
        raise RuntimeError('settings: %s' % reply)
    reply, _ = console.ask('cable')
    cable = cc_protocol.parse(reply)
    if cable.command != 'ok':
        raise RuntimeError('cable: %s' % reply)
    colours = {}
    for wire in _WIRES:
        name = cable.named.get('wire%d' % wire)
        if name:
            colours[str(wire)] = name
    limit = message.named.get('limit_ma')
    return {
        'settings': {key: int(message.named[key]) for key in _KEPT},
        'limit_ma': int(limit) if limit is not None else None,
        'colours': colours,
    }


def field_log(console: Console) -> str:
    """
    The field log's text, read in chunks of whole lines.

    Raises:
        RuntimeError - a reply that is not ok.
    """
    lines = []
    offset = 0
    while True:
        reply, printed = console.ask('log read from=%d bytes=%d' % (offset, _LOG_CHUNK))
        message = cc_protocol.parse(reply)
        if message.command != 'ok':
            raise RuntimeError('log read: %s' % reply)
        lines.extend(line[len('log;') :] for line in printed if line.startswith('log;'))
        if int(message.named['bytes']) == 0:
            return ''.join(line + '\n' for line in lines)
        offset = int(message.named['next'])


def backup(arguments: argparse.Namespace) -> int:
    """The `backup` command: the settings and the field log written to a fresh directory."""
    console, number = open_proper(arguments.port)
    try:
        kept = settings_of(console)
        text = field_log(console)
    finally:
        console.close()
    directory = arguments.output or os.path.join(_DEFAULT_ROOT, time.strftime('%Y%m%d-%H%M%S'))
    os.makedirs(directory, exist_ok=True)
    document = {
        'taken': time.strftime('%Y-%m-%dT%H:%M:%S'),
        'port': console.port,
        'module': number,
        **kept,
    }
    with open(os.path.join(directory, 'settings.json'), 'w') as out:
        json.dump(document, out, indent=2)
        out.write('\n')
    with open(os.path.join(directory, 'field_log.txt'), 'w') as out:
        out.write(text)
    print('%s: settings %s, colours %s, field log %d bytes' % (directory, kept['settings'], kept['colours'], len(text)))
    if arguments.raw:
        for name, offset, size in _PARTITIONS:
            subprocess.run(
                [
                    'esptool',
                    '--chip',
                    'esp32c6',
                    '--port',
                    console.port,
                    'read-flash',
                    hex(offset),
                    hex(size),
                    os.path.join(directory, name),
                ],
                check=True,
                stdout=subprocess.DEVNULL,
            )
        print('%s: nvs.bin and log.bin read (proper was reset)' % directory)
    return 0


def restore(arguments: argparse.Namespace) -> int:
    """The `restore` command: the backup's settings and colours written through the console, then read back."""
    with open(os.path.join(arguments.directory, 'settings.json')) as source:
        document = json.load(source)
    console, number = open_proper(arguments.port)
    try:
        for key in _KEPT:
            reply, _ = console.ask('settings set key=%s value=%d' % (key, document['settings'][key]))
            print('%s: %s' % (key, readable(reply)))
        for wire, name in sorted(document['colours'].items()):
            reply, _ = console.ask('cable colour wire=%s name=%s' % (wire, cc_protocol.encode(name)))
            print('wire%s: %s' % (wire, readable(reply)))
        now = settings_of(console)
    finally:
        console.close()
    differing = {
        key: (document['settings'][key], now['settings'][key])
        for key in _KEPT
        if now['settings'][key] != document['settings'][key]
    }
    missing = {wire: name for wire, name in document['colours'].items() if now['colours'].get(wire) != name}
    if document.get('module') and number and document['module'] != number:
        print(
            'module %s restored from %s: re-check the divider trims with a meter (power trim vbus_mv= cell_mv=)'
            % (number, document['module'])
        )
    if differing or missing:
        print('NOT restored: settings %s, colours %s' % (differing, missing))
        return 1
    print('restored and read back: %s, colours %s' % (now['settings'], now['colours']))
    return 0


def main() -> int:
    """The command line."""
    parser = argparse.ArgumentParser(description="proper's kept state: backup and restore over its console")
    parser.add_argument('--port', help='the console port (default: the one C6 answering as proper)')
    commands = parser.add_subparsers(dest='command', required=True)
    taking = commands.add_parser('backup', help='settings.json and field_log.txt into a fresh directory')
    taking.add_argument('-o', '--output', help='the directory (default: %s/<time>)' % _DEFAULT_ROOT)
    taking.add_argument('--raw', action='store_true', help="also the nvs and log partitions' images (resets proper)")
    putting = commands.add_parser('restore', help='the settings and colours of a backup written back')
    putting.add_argument('directory', help='a backup directory')
    arguments = parser.parse_args()
    return backup(arguments) if arguments.command == 'backup' else restore(arguments)


if __name__ == '__main__':
    sys.exit(main())
