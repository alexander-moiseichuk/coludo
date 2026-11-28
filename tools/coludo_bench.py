#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

coludo_bench's host side (doc/benches/coludo): take a board's run, file it, and write the reports.

  tools/coludo_bench.py collect <port> <board dir> --board taster   # read the console until the closing dump
  tools/coludo_bench.py parse <console log> <board dir> --board taster  # the same, from a saved console log
  tools/coludo_bench.py report <board dir>                          # <board dir>/README.md: that board's latest run
  tools/coludo_bench.py compare                                     # doc/benches/coludo/README.md: the cross-check

A run prints `coludo_bench;<group>;<name>;<value>;<unit>` lines, then dumps every kept line between
`coludo_bench;begin;<lines>` and `coludo_bench;end;<lines>;<crc32>` (zlib's CRC-32 of the dumped lines, each with its
newline), and repeats the dump every 30 s: `collect` waits for one that checks, so it may attach late. A board's
folder (`<chip>_<vendor>`, e.g. rp2350b_WeAct) keeps every run as `<date>T<hhmmss>_<commit>_<variant>.csv`
(`group;name;value;unit`) and `.log` (the console as read, boot logs and trapped probes included): the history a later
change is compared to. A host's own run (platform host-<arch>, `cargo run --release -p coludo_bench`) is a build
machine's log: it stays out of the repository, and filing one inside it is refused.

The cross-check scores each board against the reference board (the first in REFERENCE that has a run): per group, the
geometric mean of value/reference (MB/s, MOPS, MFLOPS, MHz: more is better) or reference/value (ns, us: less is
better) over the metrics both have, times 100; p99 and worse are reported, not scored (one stray interrupt is not a
board's speed). A board that lacks a group (no PSRAM, no std for the flight code) has no score there, and its overall
score is over the groups it has, which the table says.
"""

import argparse
import binascii
import csv
import datetime
import math
import os
import sys
import time

TAG = 'coludo_bench'
REPOSITORY: str = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROOT = os.path.join(REPOSITORY, 'doc', 'benches', 'coludo')
# the reference row of the cross-check: the board the fleet flies today
REFERENCE = ('esp32p4v1.3_WaveShare',)
# units by direction; anything else is a fact or a count, never scored
HIGHER = {'MB/s', 'MOPS', 'MFLOPS', 'MHz'}
LOWER = {'ns', 'us', 'ms'}
# latency suffixes kept out of the scores
UNSCORED = ('_p99', '_p999', '_max')
GROUPS = ('cpu', 'memory', 'psram', 'codec', 'flight', 'storage', 'timing')
# the groups whose code is the same on every board (crates/coludo_bench): the ranking's
PORTABLE = ('cpu', 'memory', 'codec')
GENERATED_BEGIN = '<!-- coludo_bench: generated, tools/coludo_bench.py -->'
GENERATED_END = '<!-- coludo_bench: end of the generated part -->'
# the cross-check's rows: one line per question a hardware choice asks (group, name)
CROSS_CHECK = (
    ('meta', 'cpu_clock_measured'),
    ('meta', 'cores'),
    ('cpu', 'i32_add_xor_shift'),
    ('cpu', 'f32_mul_add'),
    ('cpu', 'f32_add'),
    ('cpu', 'f32_div'),
    ('cpu', 'f32_sin_native'),
    ('cpu', 'f32_sin_libm'),
    ('cpu', 'f64_add'),
    ('cpu', 'crc32_16k'),
    ('memory', 'internal_read_64k'),
    ('memory', 'internal_latency_256k'),
    ('memory', 'psram_read_4m'),
    ('memory', 'psram_copy_4m'),
    ('memory', 'psram_latency_4m'),
    ('codec', 'row_13_cells'),
    ('codec', 'cc_build_reply'),
    ('flight', 'boot_config_parse'),
    ('flight', 'databoard_read_2_sources'),
    ('flight', 'pid_step'),
    ('flight', 'attitude_step'),
    # suite 2 on: the ticks with a fresh frame and those between; suite 1: one series over both
    ('flight', 'tick_setting_frame_mean'),
    ('flight', 'tick_gliding_frame_mean'),
    ('flight', 'tick_gliding_frame_p99'),
    ('flight', 'tick_gliding_between_mean'),
    ('flight', 'tick_setting_mean'),
    ('flight', 'tick_gliding_mean'),
    ('flight', 'tick_gliding_p99'),
    ('storage', 'flash_erase_64k_p50'),
    ('storage', 'flash_program_256_p50'),
    ('storage', 'flash_append_frame_p99'),
    ('storage', 'flash_read_64k'),
    ('timing', 'gptimer_isr_to_task_p50'),
    ('timing', 'notify_round_trip_same_core_p50'),
    ('timing', 'notify_round_trip_cross_core_p50'),
    ('timing', 'mutex_lock_unlock'),
)
# the rates the ESP runners pace coludo's control loop at (the flight ticks at 100 Hz), and the most of a period the
# loop may take at p99 for a rate to count as held: the rest is for what the bench does not run (the sensors, the
# recorder, the link)
CONTROL_RATES = (100, 400)
CONTROL_SHARE = 0.5
# the least rate a board must hold to fly coludo: twice the flight's 100 Hz tick (the operator, 2026-11-08)
COLUDO_FLOOR = 200
# the flight's stages, each with its whole-tick series in the flight group
STAGES = ('setting', 'boosting', 'gliding', 'landing', 'done')


def count(text: str) -> int | None:
    """`text` as a line count, or None when it is not one (a damaged or merged console line)."""
    return int(text) if text.isascii() and text.isdigit() else None


def dump_of(lines: list[str]) -> list[str] | None:
    """The last complete dump in `lines` (each without its newline): its lines, or None when none checks out. A begin
    or end line that is damaged only drops its own dump, so a good one later in the console still counts."""
    found = None
    body: list[str] | None = None
    expected = None
    for line in lines:
        if line.startswith(f'{TAG};begin;'):
            fields = line.split(';')
            expected = count(fields[2]) if len(fields) == 3 else None
            body = [] if expected is not None else None
        elif line.startswith(f'{TAG};end;') and body is not None:
            fields = line.split(';')
            text = ''.join(entry + '\n' for entry in body)
            crc = f'{binascii.crc32(text.encode()):08x}'
            if len(fields) == 4 and count(fields[2]) == len(body) == expected and fields[3] == crc:
                found = body
            body = None
        elif body is not None:
            body.append(line)
    return found


def rows_of(dump: list[str]) -> list[tuple[str, str, str, str]]:
    """A dump's lines as (group, name, value, unit)."""
    rows = []
    for line in dump:
        fields = line.split(';')
        if len(fields) == 5 and fields[0] == TAG:
            rows.append((fields[1], fields[2], fields[3], fields[4]))
    return rows


def fact(rows: list[tuple[str, str, str, str]], group: str, name: str) -> str:
    """The value of (group, name), or ''."""
    return next((value for row_group, row_name, value, _ in rows if (row_group, row_name) == (group, name)), '')


def inside(path: str, folder: str) -> bool:
    """Whether `path` is `folder` or lies below it, links resolved (a path not made yet resolves as far as it
    exists)."""
    path, folder = os.path.realpath(path), os.path.realpath(folder)
    return os.path.commonpath([path, folder]) == folder


def file_run(lines: list[str], folder: str, board: str, when: datetime.datetime) -> str:
    """Write a run's console `lines` and its dump into `folder` as <date>T<hhmmss>_<commit>_<variant>.log/.csv (`when`
    it ran, so the names sort in time order, and two variants run in one minute keep their own files); the CSV's
    path. The board's own name goes in as a meta row, first. A host's run (platform host-<arch>) is a build machine's
    log: a `folder` inside the repository raises ValueError before anything is written."""
    dump = dump_of(lines)
    if dump is None:
        raise ValueError('no complete dump (begin, lines, end with a matching count and CRC)')
    rows = rows_of(dump)
    commit = fact(rows, 'meta', 'commit') or 'unknown'
    platform = fact(rows, 'meta', 'platform') or 'unknown'
    if platform.startswith('host-') and inside(folder, REPOSITORY):
        raise ValueError(
            f"a {platform} run is a build machine's log and stays out of the repository: file it in the "
            "Claude sessions' shared folder, ~/src/dooing/claude/<project>/data/<topic>-<date>/"
        )
    stem = f'{when:%Y-%m-%dT%H%M%S}_{commit}_{platform}'
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, stem + '.log'), 'w') as log:
        log.writelines(line + '\n' for line in lines)
    path = os.path.join(folder, stem + '.csv')
    with open(path, 'w', newline='') as handle:
        writer = csv.writer(handle, delimiter=';', lineterminator='\n')
        writer.writerow(['group', 'name', 'value', 'unit'])
        writer.writerow(['meta', 'board', board, ''])
        writer.writerows(rows)
    return path


def collect(port: str, timeout: float) -> list[str]:
    """The console of `port` read until a dump checks out, or `timeout` seconds: every line read. The port is opened
    with DTR and RTS asserted (releasing them resets a CH343 board), and reopened when a USB console re-enumerates."""
    import serial  # noqa: PLC0415 -- only collect needs pyserial

    lines: list[str] = []
    deadline = time.time() + timeout
    link = None
    pending = b''
    while time.time() < deadline:
        if link is None:
            try:
                link = serial.Serial()
                link.port, link.baudrate, link.timeout = port, 115200, 0.5
                link.dtr = link.rts = True
                link.open()
            except (OSError, serial.SerialException):
                link = None
                time.sleep(0.5)
                continue
        try:
            pending += link.read(4096)
        except (OSError, serial.SerialException):
            link = None
            continue
        while b'\n' in pending:
            raw, pending = pending.split(b'\n', 1)
            line = raw.decode('utf-8', 'replace').rstrip('\r')
            lines.append(line)
            print(line, flush=True)
            if line.startswith(f'{TAG};end;') and dump_of(lines) is not None:
                return lines
    raise TimeoutError(f'{port}: no complete dump within {timeout:.0f} s')


def latest(folder: str, suite: str | None = None) -> str | None:
    """The newest run's CSV in `folder` (by name: <date>T<hhmmss>_...), of `suite` when given (its meta;suite), or
    None."""
    runs = sorted(name for name in os.listdir(folder) if name.endswith('.csv')) if os.path.isdir(folder) else []
    for name in reversed(runs):
        path = os.path.join(folder, name)
        if suite is None or fact(read_run(path), 'meta', 'suite') == suite:
            return path
    return None


def newest_suite(folder: str) -> str:
    """The highest suite among `folder`'s runs (meta;suite as a number), so a reproduced run of an older suite never
    turns the cross-check back; the newest run's when none is a number."""
    runs = sorted(name for name in os.listdir(folder) if name.endswith('.csv')) if os.path.isdir(folder) else []
    suites = [fact(read_run(os.path.join(folder, name)), 'meta', 'suite') for name in runs]
    numbered = [suite for suite in suites if suite.isdigit()]
    return max(numbered, key=int) if numbered else (suites[-1] if suites else '')


def read_run(path: str) -> list[tuple[str, str, str, str]]:
    """A filed run's rows."""
    with open(path, newline='') as handle:
        reader = csv.reader(handle, delimiter=';')
        next(reader, None)
        return [(row[0], row[1], row[2], row[3]) for row in reader if len(row) == 4]


def number(value: str) -> float | None:
    """`value` as a finite number, or None."""
    try:
        parsed = float(value)
    except ValueError:
        return None
    return parsed if math.isfinite(parsed) else None


def scored(name: str, unit: str) -> bool:
    """Whether a metric counts in the scores: never a tail latency (UNSCORED); nor what times the platform's own C
    library rather than the same code on every board -- a `_native` case (only std boards have one) or a copy (its
    memcpy); nor the 1 kHz lateness, a few cycles of jitter whose ratios between boards are noise."""
    return (
        (unit in HIGHER or unit in LOWER)
        and not name.endswith(UNSCORED)
        and not name.endswith('_native')
        and '_copy_' not in name
        and '_lateness_' not in name
    )


def scoring_group(group: str, name: str) -> str:
    """The group a metric is scored in: the memory group's PSRAM lines apart (`psram`), so a board is ranked on the
    RAM every board has, and a PSRAM is compared with the PSRAMs."""
    return 'psram' if group == 'memory' and name.startswith('psram_') else group


def geometric_mean(values: list[float]) -> float:
    """The geometric mean of positive `values`."""
    return math.exp(sum(math.log(value) for value in values) / len(values))


def score(
    rows: list[tuple[str, str, str, str]], reference: list[tuple[str, str, str, str]], group: str
) -> tuple[float, int] | None:
    """`rows`' score in `group` against `reference` (100 = the same), and over how many metrics; None with none
    shared."""
    known = {
        (name, unit): number(value)
        for row_group, name, value, unit in reference
        if scoring_group(row_group, name) == group
    }
    logs = []
    for row_group, name, value, unit in rows:
        if scoring_group(row_group, name) != group or not scored(name, unit):
            continue
        mine, theirs = number(value), known.get((name, unit))
        if mine is None or theirs is None or mine <= 0 or theirs <= 0:
            continue
        logs.append(math.log(mine / theirs if unit in HIGHER else theirs / mine))
    if not logs:
        return None
    return 100 * math.exp(sum(logs) / len(logs)), len(logs)


def board_table(rows: list[tuple[str, str, str, str]]) -> list[str]:
    """A run as Markdown: the probe, then each group's metrics."""
    out = ['| probe | result | detail |', '|---|---|---|']
    out += [f'| `{name}` | {value} | {unit} |' for group, name, value, unit in rows if group == 'probe']
    out += ['', '| build and chip | |', '|---|---|']
    out += [
        f'| `{name}` | {value} {unit} |'.replace(' |', ' |') for group, name, value, unit in rows if group == 'meta'
    ]
    for wanted in ('guard', *GROUPS, 'thermal'):
        selected = [(name, value, unit) for group, name, value, unit in rows if group == wanted]
        if selected:
            out += ['', f'**{wanted}**', '', '| metric | value | unit |', '|---|---:|---|']
            out += [f'| `{name}` | {value} | {unit} |' for name, value, unit in selected]
    return out


def splice(path: str, generated: list[str], title: str) -> None:
    """Write `generated` between the markers of the README at `path`, keeping what is around them (a new README gets
    `title` above them)."""
    if os.path.exists(path):
        with open(path) as handle:
            text = handle.read()
    else:
        text = f'# {title}\n\n{GENERATED_BEGIN}\n{GENERATED_END}\n'
    if GENERATED_BEGIN not in text or GENERATED_END not in text:
        text += f'\n{GENERATED_BEGIN}\n{GENERATED_END}\n'
    head, rest = text.split(GENERATED_BEGIN, 1)
    _, tail = rest.split(GENERATED_END, 1)
    with open(path, 'w') as handle:
        handle.write(head + GENERATED_BEGIN + '\n' + '\n'.join(generated) + '\n' + GENERATED_END + tail)


def report(folder: str) -> str:
    """The board's README.md from its newest run; its path."""
    path = latest(folder)
    if path is None:
        raise ValueError(f'{folder}: no run filed')
    rows = read_run(path)
    name = os.path.basename(os.path.normpath(folder))
    generated = [
        f'The latest run: [`{os.path.basename(path)}`]({os.path.basename(path)}) '
        f'(console: [`{os.path.basename(path)[:-4]}.log`]({os.path.basename(path)[:-4]}.log)), '
        f'board `{fact(rows, "meta", "board")}`, variant `{fact(rows, "meta", "platform")}`, '
        f'commit `{fact(rows, "meta", "commit")}`.',
        '',
    ]
    generated += board_table(rows)
    readme = os.path.join(folder, 'README.md')
    splice(readme, generated, f'coludo_bench: {name}')
    return readme


def control_table(boards: dict[str, list[tuple[str, str, str, str]]]) -> list[str]:
    """Which boards can fly coludo's control loop, as a table: per board (hosts aside) its measured clock, the timer
    interrupt's wake of the loop (p99), the flight's whole tick at its worst stage (p99), the loop paced at each of
    CONTROL_RATES (the p99 from the timer's interrupt to the tick's end, its share of the period, the periods missed),
    the longest step, the most a loop could be paced at on its one core with that p99 in CONTROL_SHARE of the period (a
    second core does not multiply it: the tick is one thread), and the verdict against coludo's floor, COLUDO_FLOOR Hz:
    nothing missed, the p99 within CONTROL_SHARE of its period, no step over the period. The step costs the same at
    every rate measured, so the floor's verdict follows from them."""
    floor = 1e6 / COLUDO_FLOOR
    rates = ' and '.join(str(rate) for rate in CONTROL_RATES)
    out = [
        f'**Which board can fly the coludo control loop.** coludo needs {COLUDO_FLOOR} Hz at least '
        f"({floor / 1000:g} ms): twice the flight's 100 Hz tick. The bench paces the flight tick (the TMS-8 config, "
        f'the real code, the sensors aside) by a hardware timer at {rates} Hz; a step costs the same at each, so the '
        f'{COLUDO_FLOOR} Hz verdict follows from those runs. It passes when no '
        f'period was missed, the p99 from the timer interrupt to the end of the step is within '
        f'{CONTROL_SHARE:.0%} of {floor / 1000:g} ms (the rest is for what the bench does not run: the sensors, the '
        f'recorder, the link) and no step took longer than {floor / 1000:g} ms. The max rate is the rate whose '
        f'{CONTROL_SHARE:.0%} that p99 would just fill; the margin, it over {COLUDO_FLOOR} Hz: the spare. Both are one '
        "core's: the paced loop runs in one thread (on core 1 of a dual-core ESP32, the other core idle; the tick "
        'column comes from the flight group, on core 0), and a second core does not multiply them.',
        '',
        '| board | clock | timer ISR to loop, p99 | tick p99, worst stage | '
        + ' | '.join(f'{rate} Hz: ISR-to-done p99 (of {1000 / rate:g} ms), missed' for rate in CONTROL_RATES)
        + f' | longest step | max rate | coludo {COLUDO_FLOOR} Hz |',
        '|---|---:|---:|---:|' + '---:|' * len(CONTROL_RATES) + '---:|---:|---|',
    ]
    for name, rows in boards.items():
        if name.startswith('host_'):
            continue
        clock = number(fact(rows, 'meta', 'cpu_clock_measured'))
        wake = number(fact(rows, 'timing', 'gptimer_isr_to_task_p99') or fact(rows, 'timing', 'timer_isr_to_loop_p99'))
        # the flight's ticks with a fresh frame (suite 2 on), else the one series over both (suite 1)
        series = [f'tick_{stage}_frame_p99' for stage in STAGES] + [f'tick_{stage}_p99' for stage in STAGES]
        ticks = [tick for tick in (number(fact(rows, 'flight', name)) for name in series) if tick]
        cells = [
            f'`{name}`',
            f'{clock:.0f} MHz' if clock else '--',
            f'{wake:.2f} us' if wake is not None else '--',
            f'{max(ticks):.0f} us' if ticks else '--',
        ]
        p99s, longest, missed_any = [], [], 0.0
        for rate in CONTROL_RATES:
            period = 1e6 / rate
            # the steps with a frame, the longer ones (suite 2 on), else every step (suite 1)
            p99 = number(
                fact(rows, 'timing', f'control_{rate}hz_frame_total_p99')
                or fact(rows, 'timing', f'control_{rate}hz_total_p99')
            )
            step = number(
                fact(rows, 'timing', f'control_{rate}hz_frame_total_max')
                or fact(rows, 'timing', f'control_{rate}hz_total_max')
            )
            missed = number(fact(rows, 'timing', f'control_{rate}hz_missed'))
            if p99 is None or missed is None:
                cells.append('--')
                continue
            cells.append(f'{p99:.0f} us ({p99 / period:.0%}), {missed:.0f}')
            p99s.append(p99)
            missed_any += missed
            if step is not None:
                longest.append(step)
        if not p99s:
            cells += ['--', '--', 'not measured' if ticks else 'not measured: no flight group']
        else:
            worst = max(p99s)
            top = CONTROL_SHARE * 1e6 / worst
            cells.append(f'{max(longest):.0f} us' if longest else '--')
            cells.append(f'{top:,.0f} Hz')
            if missed_any > 0:
                cells.append(f'**fail**: {missed_any:.0f} missed')
            elif worst > CONTROL_SHARE * floor:
                cells.append(f'**fail**: p99 {worst / floor:.0%} of {floor / 1000:g} ms')
            elif longest and max(longest) > floor:
                cells.append(f'**fail**: a step of {max(longest) / 1000:.1f} ms')
            else:
                cells.append(
                    f'**pass**: {top / COLUDO_FLOOR:.1f}x margin, the p99 {worst / floor:.0%} of {floor / 1000:g} ms'
                )
        out.append('| ' + ' | '.join(cells) + ' |')
    return out


def instruction_sets(boards: dict[str, list[tuple[str, str, str, str]]], baseline: str) -> list[str]:
    """The RISC-V boards' instruction probes (`rv_*`: an instruction of each extension, run or trapped) against
    `baseline`'s, as a table: yes or no per extension, a difference marked + (runs what the baseline traps) or -
    (traps what it runs), each board's differences in one row, its misa letters and core ids below; the baseline's
    column first. Nothing when no board probed RISC-V; the first RISC-V board stands in for a baseline that did not."""
    risc_v = [name for name, rows in boards.items() if any(row[0] == 'probe' and row[1][:3] == 'rv_' for row in rows)]
    if not risc_v:
        return []
    if baseline not in risc_v:
        baseline = risc_v[0]
    names = [baseline] + [name for name in risc_v if name != baseline]
    probes: list[str] = []
    for name in names:
        probes += [row[1] for row in boards[name] if row[0] == 'probe' and row[1][:3] == 'rv_' and row[1] not in probes]

    def runs(name: str, probe: str) -> bool | None:
        return {'pass': True, 'fail': False}.get(fact(boards[name], 'probe', probe))

    def extension(probe: str) -> str:
        letters = probe.split('_')[1]
        return letters.upper() if len(letters) == 1 else letters.capitalize()

    def differs(name: str, probe: str) -> bool:
        mine, theirs = runs(name, probe), runs(baseline, probe)
        return None not in (mine, theirs) and mine != theirs

    def cell(name: str, probe: str) -> str:
        mine = runs(name, probe)
        if mine is None:
            return '--'
        word = 'yes' if mine else 'no'
        return f'**{word} {"+" if mine else "-"}**' if differs(name, probe) else word

    def differences(name: str) -> str:
        if name == baseline:
            return 'the baseline'
        changes = [('+' if runs(name, probe) else '-') + extension(probe) for probe in probes if differs(name, probe)]
        return ' '.join(changes) or 'the same'

    def misa(name: str) -> str:
        return next((row[3] for row in boards[name] if row[:2] == ('probe', 'misa')), '') or '--'

    out = [
        f'RISC-V instruction sets against `{baseline}`: the probe runs one instruction of each extension, and one that '
        'traps is not there. **+** runs what the baseline traps, **-** traps what it runs.',
        '',
        '| extension | ' + ' | '.join(f'`{name}`' for name in names) + ' |',
        '|---|' + '---|' * len(names),
    ]
    for probe in probes:
        out.append(f'| {extension(probe)} (`{probe}`) | ' + ' | '.join(cell(name, probe) for name in names) + ' |')
    out.append(f'| against `{baseline}` | ' + ' | '.join(differences(name) for name in names) + ' |')
    out.append('| `misa` letters | ' + ' | '.join(misa(name) for name in names) + ' |')
    cores = [
        f'{fact(boards[name], "probe", "marchid") or "--"}, {fact(boards[name], "probe", "mimpid") or "--"}'
        for name in names
    ]
    out.append('| `marchid`, `mimpid` | ' + ' | '.join(cores) + ' |')
    return out


def compare(root: str) -> str:
    """The cross-check in root/README.md: every board's newest run of the reference's suite side by side (a board not
    yet run on that suite is named, its older numbers left out: a changed case is not the same metric), the scores and
    the ranking, the control loop each holds, the RISC-V boards' instruction sets against the reference's; its
    path."""
    folders = [name for name in sorted(os.listdir(root)) if latest(os.path.join(root, name)) is not None]
    if not folders:
        raise ValueError(f'{root}: no board has a run')
    reference_name = next((name for name in REFERENCE if name in folders), folders[0])
    suite = newest_suite(os.path.join(root, reference_name))
    boards = {}
    for name in folders:
        path = latest(os.path.join(root, name), suite)
        if path is not None:
            boards[name] = read_run(path)
    behind = [name for name in folders if name not in boards]
    reference = boards[reference_name]
    names = list(boards)
    out = [
        f"Each board's newest run of suite {suite or '?'}, scored against **{reference_name}** (= 100; more is "
        'faster). Regenerate with `tools/coludo_bench.py compare`.'
        + (
            f' Not yet run on suite {suite or "?"} (their older runs measure some cases differently, so they are '
            'left out): ' + ', '.join(f'`{name}`' for name in behind) + '.'
            if behind
            else ''
        ),
        '',
    ]
    totals = {}
    out += ['| score | ' + ' | '.join(f'`{name}`' for name in names) + ' |', '|---|' + '---:|' * len(names)]
    for group in GROUPS:
        cells = []
        for name in names:
            result = score(boards[name], reference, group)
            cells.append('--' if result is None else f'{result[0]:.0f} ({result[1]})')
            if result is not None:
                totals.setdefault(name, []).append(result[0])
        out.append(f'| {group} | ' + ' | '.join(cells) + ' |')
    overall = {name: geometric_mean(values) for name, values in totals.items()}
    portable = {}
    for name in names:
        values = [result[0] for result in (score(boards[name], reference, group) for group in PORTABLE) if result]
        if values:
            portable[name] = (geometric_mean(values), len(values))
    cells = [f'**{portable[name][0]:.0f}** ({portable[name][1]})' if name in portable else '--' for name in names]
    out.append('| **portable** (cpu, memory, codec) | ' + ' | '.join(cells) + ' |')
    out.append(
        '| overall (every group it has) | '
        + ' | '.join(f'{overall[name]:.0f} ({len(totals[name])})' if name in overall else '--' for name in names)
        + ' |'
    )
    # a host is the reference a laptop gives, not a board to fly: in the table, out of the ranking; and a board ranks
    # only on every portable group, so a run that skipped one (a case the guard caught) is never ranked on the rest
    complete = [name for name in portable if not name.startswith('host_') and portable[name][1] == len(PORTABLE)]
    ranking = sorted(complete, key=lambda name: portable[name][0], reverse=True)
    unranked = [
        f'`{name}` (' + ', '.join(group for group in PORTABLE if score(boards[name], reference, group) is None) + ')'
        for name in names
        if not name.startswith('host_') and name not in complete
    ]
    out += [
        '',
        'Ranking of the boards by the portable score, the same code on every board, so it ranks the hardware. Flight '
        '(std boards only), storage and timing depend on the runner and its OS (a FreeRTOS task switch against a '
        'bare-metal loop), so they are compared in their rows, not ranked: '
        + ', '.join(f'{index + 1}. `{name}` {portable[name][0]:.0f}' for index, name in enumerate(ranking))
        + ('. Not ranked, a portable group missing from the run: ' + ', '.join(unranked) if unranked else ''),
        '',
        *control_table(boards),
        '',
    ]
    out += ['| metric | unit | ' + ' | '.join(f'`{name}`' for name in names) + ' |', '|---|---|' + '---:|' * len(names)]
    for group, metric in CROSS_CHECK:
        unit = next((row[3] for rows in boards.values() for row in rows if row[:2] == (group, metric)), '')
        cells = [fact(boards[name], group, metric) or '--' for name in names]
        # a row no board here has (another suite's name) is left out
        if any(cell != '--' for cell in cells):
            out.append(f'| {group} `{metric}` | {unit} | ' + ' | '.join(cells) + ' |')
    sets = instruction_sets(boards, reference_name)
    if sets:
        out += ['', *sets]
    out += ['', '| probe | ' + ' | '.join(f'`{name}`' for name in names) + ' |', '|---|' + '---|' * len(names)]
    probes = []
    for rows in boards.values():
        probes += [name for group, name, _, _ in rows if group == 'probe' and name not in probes]
    for probe in probes:
        out.append(f'| `{probe}` | ' + ' | '.join(fact(boards[name], 'probe', probe) or '--' for name in names) + ' |')
    readme = os.path.join(root, 'README.md')
    splice(readme, out, 'coludo_bench')
    return readme


def main() -> int:
    """The command line."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    take = commands.add_parser('collect', help='read a board console until its closing dump, and file the run')
    take.add_argument('port')
    take.add_argument('folder', help='the board folder, e.g. doc/benches/coludo/esp32p4v1.3_WaveShare')
    take.add_argument('--board', required=True, help="this board's own name (taster, 7F, ...)")
    take.add_argument('--timeout', type=float, default=900.0)
    read = commands.add_parser('parse', help='file a run from a saved console log')
    read.add_argument('log')
    read.add_argument('folder')
    read.add_argument('--board', required=True)
    write = commands.add_parser('report', help="a board folder's README.md from its newest run")
    write.add_argument('folder')
    check = commands.add_parser('compare', help='the cross-check in doc/benches/coludo/README.md')
    check.add_argument('--root', default=ROOT)
    arguments = parser.parse_args()
    if arguments.command in ('collect', 'parse'):
        if arguments.command == 'collect':
            lines = collect(arguments.port, arguments.timeout)
            when = datetime.datetime.now()
        else:
            with open(arguments.log, errors='replace') as handle:
                lines = [line.rstrip('\r\n') for line in handle]
            when = datetime.datetime.fromtimestamp(os.path.getmtime(arguments.log))
        try:
            print(file_run(lines, arguments.folder, arguments.board, when))
        except ValueError as error:
            print(f'not filed: {error}', file=sys.stderr)
            return 1
        print(report(arguments.folder))
    elif arguments.command == 'report':
        print(report(arguments.folder))
    else:
        print(compare(arguments.root))
    return 0


if __name__ == '__main__':
    sys.exit(main())
