#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

A bench board's session kept short (the operator, 2026-10-24: a fresh session before any testing, and periodically).
A board left powered runs one session for days, and its stream files grow to gigabytes, where the saver's appends
slow down until it falls behind the writer and the flash ring overwrites what it never saved. MEASURED on the taster:
a 4.6-day session, its IMU files ~2.5 GB, the saver 62 h behind, 1.7 M blocks lost. A reboot starts a new session.

The card keeps only the newest sessions (the operator, 2026-10-31: the cards filled at ~2.5 GB a day, and a full card
stops the recording): after each rotation tools/board_clean.py removes the rest for good. A session worth keeping is
pulled first, to ~/tmp on this host; a rotation is at least --hours apart, so --keep 8 holds about two idle days.

  tools/session_rotate.py [board ...] [--hours 6] [--keep 8] [--dry-run]    # default board: taster

Each board named is rebooted over the hub only when all of these hold: it is online, in SETTING and disarmed, its
session (its boot) is older than --hours, and no test tool runs on this host (the HITL harness, the soak, a flash, a
card clean). Hourly from cron:

  0 * * * * python3 <repo>/tools/session_rotate.py taster >> ~/src/dooing/claude/coludo/session_rotate.log 2>&1

Before a test, `--hours 0` rotates at once (the same checks).
"""

import argparse
import json
import os
import socket
import subprocess
import sys
import time

_HUB: tuple = ('127.0.0.1', 1235)
_REPLY_S: float = 10.0
_BACK_S: float = 180.0
_CLEAN_S: float = 1800.0
_BOARD_CLEAN: str = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'board_clean.py')
# a test tool's command line: while one runs, no board is rebooted under it
_BUSY: tuple = (
    'hitl_host.py',
    'hitl_cycle',
    'hitl_matrix',
    'soak.py',
    'sitl_ab.py',
    'board_clean.py',
    'flash.sh',
    'esptool',
    'proper_backup.py',
    'flight_campaign.py',
)


def say(text: str) -> None:
    """One log line, stamped."""
    print('%s %s' % (time.strftime('%Y-%m-%d %H:%M:%S'), text), flush=True)


def hub(line: str) -> str:
    """One line to the hub's operator port; its reply line."""
    with socket.create_connection(_HUB, timeout=_REPLY_S) as link:
        link.sendall((line + '\n').encode())
        link.settimeout(_REPLY_S)
        data = b''
        while b'\n' not in data:
            chunk = link.recv(65536)
            if not chunk:
                break
            data += chunk
    return data.decode(errors='replace').split('\n')[0]


def boards() -> dict:
    """The hub's boards by id ('list')."""
    reply = hub('list')
    return {entry['id']: entry for entry in json.loads(reply[reply.find('[') :])}


def session(board: str):
    """The board's recorder session ('stats recorder'), or None."""
    reply = hub('%s stats recorder' % board)
    try:
        return json.loads(reply[reply.find('{') :]).get('session')
    except ValueError:
        return None


def busy() -> list:
    """The test tools running on this host."""
    listing = subprocess.run(['pgrep', '-af', '.'], capture_output=True, text=True).stdout.splitlines()
    return [line for line in listing if any(tool in line for tool in _BUSY) and 'session_rotate' not in line]


def prune(board: str, keep: int) -> None:
    """The board's card down to the newest `keep` sessions; a failed clean is tried again at the next rotation."""
    try:
        done = subprocess.run(
            [sys.executable, _BOARD_CLEAN, board, '--keep', str(keep)], capture_output=True, text=True, timeout=_CLEAN_S
        )
    except subprocess.TimeoutExpired:
        say('%s: the clean took over %d s, left to the next rotation' % (board, _CLEAN_S))
        return
    say('%s: clean rc=%d: %s' % (board, done.returncode, (done.stdout + done.stderr).strip()[-300:]))


def rotate(board: str, hours: float, keep: int, dry_run: bool) -> bool:
    """
    The board rebooted into a new session when it may be, its card then pruned; whether it was (or would be, with
    `dry_run`).
    """
    entry = boards().get(board)
    if not entry or not entry.get('online'):
        say('%s: offline, left alone' % board)
        return False
    age_h = (entry.get('uptime') or 0) / 3.6e6
    if entry.get('stage') != 'setting' or entry.get('armed'):
        say('%s: %s%s, left alone' % (board, entry.get('stage'), ', armed' if entry.get('armed') else ''))
        return False
    if age_h < hours:
        say('%s: session %.1f h old (limit %g), left alone' % (board, age_h, hours))
        return False
    running = busy()
    if running:
        say('%s: a test tool runs (%s), left alone' % (board, running[0][:80]))
        return False
    old = session(board)
    if dry_run:
        say('%s: would reboot (session %s, %.1f h old)' % (board, old, age_h))
        return True
    say('%s: rebooting (session %s, %.1f h old): %s' % (board, old, age_h, hub('%s reboot' % board)))
    deadline = time.time() + _BACK_S
    while time.time() < deadline:
        time.sleep(5)
        try:
            new = session(board) if boards().get(board, {}).get('online') else None
        except OSError:
            new = None
        if new and new != old:
            say('%s: new session %s' % (board, new))
            prune(board, keep)
            return True
    say('%s: NOT back with a new session within %d s' % (board, _BACK_S))
    return False


def main() -> int:
    """The command line."""
    parser = argparse.ArgumentParser(description='a bench board rebooted into a new session when idle and old enough')
    parser.add_argument('boards', nargs='*', default=['taster'], help="the boards' ids on the hub (default taster)")
    parser.add_argument('--hours', type=float, default=6.0, help='the longest session left running, hours')
    parser.add_argument('--keep', type=int, default=8, help='the newest earlier sessions left on the card')
    parser.add_argument('--dry-run', action='store_true', help='say what would happen, reboot nothing')
    arguments = parser.parse_args()
    for board in arguments.boards:
        try:
            rotate(board, arguments.hours, arguments.keep, arguments.dry_run)
        except OSError as error:
            say('%s: the hub did not answer (%s)' % (board, error))
    return 0


if __name__ == '__main__':
    sys.exit(main())
