# Coludo — Development & Testing Guide

How we build, flash, and test Coludo across its components. This captures the working
conventions; the architecture itself lives in [`doc/specs/`](doc/specs/) (`coludo.md`,
`board-config.md`, `cc-protocol.md`).

## Repository layout

| Path | Contents |
|------|----------|
| `src/glider/` | Main Controller firmware — **MicroPython**, runs on the ESP32-P4 / ESP32-C6 board |
| `src/glider/test/` | Test cases for every glider module (**required** — see [Testing](#testing-requirements)) |
| `src/control/` | Control Center (CC) application — **Python**, runs on the host/PC |
| `src/camera/` | Recorder module (Luckfox Pico) — already implemented |
| `doc/specs/` | Architecture & protocol specs |
| `doc/`, `models/`, `videos/` | Hardware notes, STL models, flight footage |

New controller code goes under `src/glider/`; **all Control Center code goes under
`src/control/`**.

## Working with a connected board

A board is normally connected over USB serial (115200 baud). Use whichever tool fits the
task — **`ampy`, `mpremote`, or `rshell`** are all fine for pushing files, opening the REPL,
and inspecting the on-device filesystem. `mpremote` is the most capable for quick loops
(`mpremote cp`, `run`, `ls`, `mount`).

## Build: compile to `.mpy` with `mpy-cross`

Compile modules ahead of flashing:

```
mpy-cross -O3 module.py -o module.mpy
```

Why this is the default:

- **Catches syntax / compile errors on the host** before anything reaches the board.
- **Much faster upload** — `.mpy` bytecode is smaller than source, which matters a lot over
  the 115200 link.
- **Faster import and lower RAM** on the device (no on-device compile step).
- `-O3` is the highest optimization level (drops assertions, `__debug__` blocks, and source
  line numbers). Trade-off: tracebacks lose line numbers, so develop against `.py` source and
  ship `-O3` `.mpy`.

Keep `.py` as the source of truth and treat `.mpy` as build artifacts (don't hand-edit; they
can be gitignored). Upload `.mpy` to the board.

## Test network

An ad-hoc test Wi-Fi network, **SSID `panda`**, is available for connectivity testing
(board ↔ CC links, telemetry, console). The password is **not a secret** — ask if you need it.

Point a board at it via the `wifi` section of its `board.config` (`ssid=panda`, plus
`cc_host`/`cc_port` for the running CC instance). See `board-config.md`.

## Testing requirements

**Every module under `src/glider/` must have comprehensive test cases under
`src/glider/test/`.** A new module and its tests land in the same change.

This dovetails with the task model in `coludo.md`, where each task exposes `testing()` and
`validate()`. Tests should cover:

- `setup()` / `run()` / `validate()` happy paths and resets,
- edge cases and **degraded / failure paths** (sensor timeout, missing component, bad data),
- **sensor-fusion selection** (priority + timeout ordering, switch to backup),
- **config parsing and validation** (pin uniqueness, bad bus refs, fallback to defaults),
- **protocol parsing** (command tokenizer, `key=value`, quoted values, error codes).

Every module gets comprehensive `test_*.py` (positive **and** negative cases). The **glider**
firmware targets **MicroPython only** — its tests run **on the board** (`mpremote`), not on a host
CPython approximation; even host-portable logic (config loader/validator, fusion ordering, the
protocol parser) is verified on the real runtime. **Control** (`src/control/`) is **host CPython**,
so its tests run with `python3`: `cd src/control/test && make test`.

**Running the tests.** `src/glider/test/run_tests.sh` (or `make test` in that directory) first
deploys the glider modules to the board with `tools/deploy.sh` (the one deploy path) so tests
can `import` them, then compiles every `test_*.py` with `mpy-cross -O3`, runs it on the board,
and prints a pass/fail report. Convention: a test is named `test_*.py` and **passes if it
compiles and runs to completion without raising** (mpremote exit 0); it **fails** on a compile
error, an uncaught exception / failed `assert`, a timeout, or `FAIL`/`Traceback` in its output.
So write checks as `assert`. Override the port with `PORT=/dev/ttyACM0` and the per-test limit
with `TIMEOUT=<secs>`. `make bench` runs the benchmark; `make test-recorder` runs the
adb-backed recorder UART integration test (which reads its UART pins from the board's config).

## Coding conventions

Follow these so code is right the first time; `ruff` and the `tools/deploy.sh` gate enforce most of
them. `src/glider/` is **MicroPython** (the board); `src/control/` is **CPython 3.12** (the host);
`cc_protocol.py` is **shared** (it lives in `src/glider/` and is symlinked into `src/control/`),
so it must run on both.

- **Strings**: single quotes `'...'`; double quotes only when the literal contains a single quote
  (e.g. `"board.mcu '%s' invalid"`) — don't backslash-escape when switching the outer style avoids it.
  Docstrings use `"""` (ruff / PEP 257 — the one exception, applied by `ruff format`).
- **No abbreviations**, and an argument's name matches the field it sets: `capacity`/`cell_size`
  not `slots`, `max_payload` not `maxpay`, `storage` not `buf`, `servo_eleron_left` not `..._l`.
- **PEP8**; module-internal names and classes start with `_` (e.g. `_Msg`, `_is_simple`).
- **Scheduled per-cycle method = `_tick()`**: a task's periodic scheduled work (timer- or run-loop-
  driven, 1–100 Hz) lives in a single `_tick()` method — one name across tasks (`flight`, `sequencer`,
  `field`), and `_`-protected so it is never reachable from outside the task. The signature varies by
  need (the 100 Hz `flight._tick()` self-times off `ticks_us`; the slower `sequencer`/`field` take the
  loop's `now`). `tools/gen_graph.py` roots the hot-path trace at `Flight._tick()`.
- **Qualify project-module references**: import our own modules whole and call *through* them —
  `import cc_client` then `cc_client.create_dispatcher()`, not `from cc_client import create_dispatcher`.
  The module scope stays visible at the call site (which catches edit errors) and a module's external
  surface is greppable (`cc_client.`); this matters most when pulling several names from one module.
  Standard-library / builtin imports are fine as-is (`import json`, `from micropython import const`,
  `from machine import RTC`), and `cc_protocol` keeps its `as cc` alias. This holds in a module's
  **own** unit test too — `import mission` and reach its internals qualified (`mission._load`),
  renaming any instance variable that would otherwise shadow the module. Give the rename a
  **problem-specific** name that reads (`launch = mission.Mission(...)`; a Controller Task becomes
  `new_task` / `pending_task` / `closing_task` by lifecycle phase) — never a bare `task_` disambiguator.
- **Imports at the module top (on-device)**: in `src/glider/` collect *all* imports at the top so
  every module is fully linked at load — never defer an import into a function, because a lazy import
  can stall a critical-path call. Board-only modules CPython lacks (`machine`, `esp32`, `network`,
  `bluetooth`) are guarded at the top so the module still imports on the host (which runs the HITL sim
  and the `tools/`), as a *separate* try/except from the `const` shim:
  ```python
  try:
      from machine import Pin, I2C
  except ImportError:  # host (CPython): board-only; the setup/run paths never execute off-board
      Pin = I2C = None
  ```
  Tests (`test_*.py`) and host code (`src/control/`, `tools/`) MAY defer imports — placement laxness
  there is fine.
- **Type annotations** on every non-local: module constants, class variables, function arguments
  and return types (both CPython 3.12 and MicroPython 1.29 accept them).

  **The boards run MicroPython 1.29.0 (mpy v6.3)**, matching `tools/mpy-cross.v1.29.0`, which
  `deploy.sh` prefers over any `mpy-cross` on PATH. Nothing in the firmware records or asserts the
  runtime version, so the only way to know what a board is running is to ask it:
  `mpremote connect $PORT exec "import sys; print(sys.implementation)"`. Confirm `mpy 6.3` before
  deploying to a freshly flashed board -- a format mismatch surfaces as odd import failures rather
  than a clear error. This line said 1.28 for a while and was simply stale, which is enough to send
  someone chasing a fleet-version difference that does not exist.
- **Constants** via `micropython.const`, with a portable shim at the top of shared/board modules:
  ```python
  try:
      from micropython import const
  except ImportError:        # CPython (Control)
      def const(x): return x
  ```
  > ⚠️ **A `const()` whose name starts with `_` is ELIMINATED at compile time and is not a module
  > attribute.** `other_module._FRAME` raises `AttributeError` on the board while working fine on
  > CPython, where the shim makes it an ordinary assignment — so it passes every host check and fails
  > only on hardware. Functions and classes are unaffected (`_frame_ok` imports normally); this is
  > specific to `const`. If another module genuinely needs the value, drop the underscore or restate
  > it locally with a comment saying why.

- **Docstring or comment per entry** — every class, method, and non-trivial constant.
- **Docstring shape (pydoc sections, not a dense prose block)** — open on the next line after `"""`,
  a one/two-line summary, then a blank line and the design/why prose (measurements, rationale — keep
  it, it is the value), then the sections that apply:
  ```python
  def endgame_bank(self) -> float:
      """
      The steepest bank the endgame may hold at the live airspeed, stall-margin bounded.

      A coordinated turn at bank φ pulls load 1/cos φ, raising the stall speed; requiring
      airspeed ≥ stall_margin·V_stall bounds φ. Capped at endgame_max_bank.

      Args:
          (none — reads self._governor.airspeed() + the config)

      Returns:
          Bank angle in degrees; 0.0 when too slow to bank; land_bank_limit when disabled.
      """
  ```
  `Args:` one `name - description` per non-self arg (say `(none)` if there are none); `Returns:`
  what comes back **and when** (the value in each case); `Raises:` only when the function itself
  raises a known exception. A **procedure returns `None`** — annotate `-> None` and write
  `Returns: None` (say what it does as a side effect). Trivial one-liners (properties, tiny helpers)
  may stay a single `"""summary."""` line; add sections when there is an arg/return/raise worth naming.
- **File header is a module docstring**, not a `#` block. The first line is the copyright, then a
  blank line, then the existing description (module role, design notes, measurements — keep the prose):
  ```python
  """
  Coludo project, copyright under MIT license, Alexander Moiseichuk

  <what this module is and the design notes that were here before>
  """
  ```
- **Section dividers are docstrings, not `#` banners.** A `# ----------- lifecycle` rule is
  unreadable; when a block genuinely needs a heading, write a `"""..."""` string statement instead
  (one line of what the section is / why), or just drop the divider if the code reads fine without it:
  ```python
  """Lifecycle: bring the configured devices up, supervise them, tear them down."""
  ```
- **A comment block of 3+ consecutive `#` lines is a `"""..."""` block**, not a stack of `#`. Long
  `#`-per-line prose is hard to read; write it as one triple-quoted string statement placed right
  before the code it explains (a bare string statement is a no-op — behaviour-neutral). 1–2 line
  comments stay `#`. **In a multi-line `"""` block both markers sit on their own line** — open on a
  line by itself, prose, close on a line by itself; never text riding on the `"""` (no `"""prose` or
  `prose"""`). A 1-line note is a single `"""summary."""`. The one hard exception is **inside a dict/list literal (or before the imports —
  ruff E402)**, where a string statement is a syntax error: keep `#` there, or restructure the
  literal into documented section variables so the prose can be a `"""..."""` block.
  ```python
  # BEFORE                                        AFTER
  # bank-to-turn: GLIDING steers by banking       """
  # (roll setpoint = gain * heading_error),       bank-to-turn: GLIDING steers by banking (roll
  # so the turn is tight and orbits the zone.      setpoint = gain * heading_error), so the turn is
  self._bank = ...                                 tight and orbits the zone.
                                                   """
                                                   self._bank = ...
  ```
- **No bare cross-reference labels** in code/comments/docstrings — roadmap item numbers (`5.1`,
  `#2`), findings/section IDs (`findings §18`, `1.2.1`), etc. They rot the moment the referenced
  list is renumbered and force a lookup to understand the code. Write the *reason* instead: not
  "kept float (findings §18)" but "kept float — a fixnum rewrite under-reads speed → a looser fin
  cap (the unsafe direction)". A prose pointer to a stable spec by NAME is fine
  (`doc/specs/coludo.md "Turn-radius limit"`); a number that only means something against a mutable list is not.
- **Slim classes, YAGNI**: no unused parameters or speculative flexibility. If the class already
  holds a value, don't also pass it in.
- **Error policy by criticality**: logs are best-effort — drop silently (or truncate) when the
  buffer is full; **telemetry is important — raise** when a record won't fit or there is no room.
- **Async I/O**: wrap blocking peripherals (UART) in `asyncio.StreamWriter`/`StreamReader` and
  `await writer.drain()`; never do a blocking write inside a task. Long-running loops run forever
  (no `stop` flag) — a wedged board reboots via the watchdog.
- **Inspectable**: any object an operator inspects/tweaks via Control implements the `Inspectable`
  mixin — `inspect() -> dict` (json-able properties), `update(dict) -> list` (names of properties
  actually changed), `stats() -> dict` — plus `type`/`name`. Design now, adopt per-class incrementally.
- **Tests cover positive *and* negative** cases, on the board (`test_*.py`, `make test`).

### Tooling

- **ruff** for lint + format (`ruff check`, `ruff format`; config in `ruff.toml`).
- **`tools/deploy.sh`** maps `src/glider/` → `/pyboard/`: each Python file is ruff-checked and
  `mpy-cross`-compiled then pushed; non-Python files are pushed as-is; `test/` → `/pyboard/test`.
- **`tools/ota_push.sh`** pushes one or two files to a board **over WiFi** through the CC hub, for
  when the airframe is packed and reaching USB is the expensive part:
  `tools/ota_push.sh TMS-7C src/glider/drivers/bno055.py`. It compiles with the same toolchain
  and flags as `deploy.sh` and derives the DEVICE path from the source's place in the tree
  (`src/glider/drivers/bno055.py` → `drivers/bno055.mpy`) — passing a bare basename is the mistake
  it exists to prevent, since the file would land in the root, the real module would be untouched,
  and the push would report success. A reboot is REQUIRED for a new module to load, and is a
  SEPARATE step (`--reboot`, with or without files) because a fix is often several files pushed
  across several invocations -- rebooting per invocation would restart the board into a
  half-updated tree, repeatedly.
  It is not a `deploy.sh` replacement: no wipe, one file at a time, and it cannot rescue a board
  whose new module breaks the boot — the checksum stops a corrupt file being installed, but an
  intact-and-wrong one imports and fails, and that is a USB recovery.
- **`tools/flash_micropython.sh <image.bin> [port]`** flashes a MicroPython firmware image **without wiping
  NVS**. The official `ESP32_GENERIC_P4-*.bin` images are merged with 0xFF over nvs (0x9000..0xEFFF), so
  `esptool write-flash 0x2000 <image>` erases it on every reflash: the boot counter restarts (session ids
  repeat, capture files collide on the logger) and NVS calibrations (the pitot zero) are lost. The tool
  writes bootloader, partition table and app only; `tools/deploy.sh` follows as usual.
- **`tools/provision.sh [--port P] [--launch launch.config] [--ssid NAME]... [--dry-run] <board.config>`**
  writes a **Rust** board's `cfg` NVS partition (0x7e0000, 0x20000): the board config and launch.config as blobs
  `board` and `launch` in namespace `config`, and per `--ssid` the password from `src/glider/<NAME>.creds` in
  namespace `creds`, read as plan B's wifi driver reads it on MicroPython (the first line up to a `\n`, stripped of
  ASCII whitespace only: a lone `\r` or a no-break space stays), keyed `w` + the 8 hex digits of
  `zlib.crc32(NAME)` because NVS keys stop at 15 characters. Run it after `src/avionics/firmware/flash.sh` and
  **before the airframe is sealed**: the first Rust boot carries nothing over from MicroPython's VFS, so a sealed
  Wi-Fi-only board without it has no network to join. It refuses a board config plan B's `config.validate`
  rejects or the board's own validate rejects beyond it (a device's `debounce_ms` not an int from 0 to 1000 ms), a
  board or launch file the board's serde_json cannot read (NaN, a number past the f64 range, a lone surrogate
  escape: the board would boot its default config), a launch file that is not a JSON object, a missing,
  empty or over-64-byte password and two SSIDs whose keys collide, and it reads the board's partition table
  first: a board with no NVS `cfg` there (still on MicroPython, whose filesystem fills the flash past its app) is
  never written. The write REPLACES everything on `cfg` (a config or launch.config saved over CC since, a password
  left out) and touches nothing else; if esptool fails during it, run the script again before sealing. Its notes
  name a network the board tries (plan B's rule: a non-empty `wifi.networks` wins over `wifi.ssid`, disabled
  entries are dropped) with no password in the image, and a stored password it never uses. The image carries the
  passwords, so it exists only in a temporary directory removed on every exit; `--dry-run` builds and verifies it
  and lists its keys, never the values. `CREDS_DIR` points it at another creds directory (the test's made-up
  ones). Exit 1 is a refusal or a failure (esptool's included), 2 a usage error.
- **`tools/sd_prepare.sh [--dry-run] [--use PERCENT] [--partitions 1|2] <device>`** prepares a
  microSD card for a
  **Rust** board, **destroying everything on it**: a discard of the whole card, an MBR with TWO primary FAT32
  partitions (type 0x0c, each with a fresh random volume serial) over `--use` 25..100 % of the card (default 75)
  from 4 MiB, split in halves -- partition 1, label METRICS, the recordings, and partition 2, label VIDEOS, the
  videos (the operator, 2026-10-10: the logs half, the video half) -- and the rest left unpartitioned as spare area
  for the card's controller. The firmware mounts partition 1 at `/sdcard` and partition 2 at `/sdcard/videos`, and never formats;
  a card with one FAT partition (an M4-era card) still runs, with `videos/` a plain directory on it. `--partitions 1`
  makes such a card on purpose (one METRICS volume over the same area, the same discard, alignment and clusters), to
  compare the layouts on cards prepared alike. On panda the card goes into its built-in reader (Realtek RTS522A,
  `/dev/mmcblk0`); run it with sudo. A card too small for two halves of 512 MiB at the share asked is refused, as is
  a share with a leading zero (bash arithmetic would read it as octal). Partition 1's serial, printed first, is how the
  board names the card (`sd :: mounted card XXXX-XXXX`): the ring_saver resumes at its saved position only on the
  same card, so a card prepared again gets everything still in flash.
  There is no default device; it refuses a partition, a loop/dm/md device, a disk that is not removable, an MMC/SD
  disk that is not SD media (eMMC is refused), one over 256 GiB, anything mounted, in swap or held by a mapper; it
  goes on only when the card's size in MiB (the plan's `card:` line) is typed back, and checks again after that
  answer that the device is still the card it planned for. A plain file is taken as a card image (how its test runs,
  with no root and no device).
- **`tools/panic_decode.py <board|URL|file> [--elf ELF]`** decodes a Rust board's panic log (`GET /panic`, the
  `panic` partition: doc/specs/avionics-port.md §4.8). It prints each record's header, then MEPC, RA and the stack's
  code words as source lines, through IDF's `riscv32-esp-elf-addr2line`, against the release ELF by default; give
  `--elf` for another build (the header's `firmware=` says which). On the board itself: `panic log` lists the records.
- **`tools/board_pull.sh <host>[:port] [session] [outdir]`** pulls a session off a Rust board's card over Wi-Fi
  (the file server on port 8000, no proxy): `/sd/<session>/recordings/` into `<outdir>/recordings/` and
  `/sd/videos/<session>/` into `<outdir>/videos/` (default `/tmp/flights/<session>`; the default session is the
  newest boot id, never a label), still reading a card the M4 firmware wrote (`/sd/recordings/<session>/`,
  `/sd/video/<session>/`) when the session is not in the new place (a session in both places, the boot that ran when
  an M4 card's board was reflashed, is refused: pull it by hand); `videos`, `recordings` and `video` (the card
  root's other names) are refused as a session, and an earlier boot labelled so is pulled as `_<label>`. It checks
  every file against the size the board's `X-Coludo-Bytes` header says it held when the board opened it (the chunked
  reply would hide a cut-short body; curl 7.84 or later), lists the session again at the end and fails on any file
  that appeared or shrank, retries a file the saver holds (503), and flags a 0-byte stream (exit 3). An incomplete
  pull never replaces an earlier one. Then `assemble_capture.py <session> <outdir>/recordings <capture>` as usual.
- The Wi-Fi password is **not** committed: a `src/glider/<ssid>.creds` file (e.g. `panda.creds`,
  one line — the plain password) is gitignored (`*.creds`) and pushed by `tools/deploy.sh`; `wifi.py`
  reads it for the password.
- **API docs**: `python3 tools/gen_docs.py` regenerates [`doc/glider_api.md`](glider_api.md) (plan B and the
  control hub) from module headers + docstrings by *parsing* the sources (stdlib `ast`, never imports them — so it
  works for the firmware too); `python3 tools/gen_avionics_docs.py` regenerates
  [`doc/avionics_api.md`](avionics_api.md) from the Rust crates' `//!` and `///` docs, parsing them too (no cargo).
  Regenerate them when public signatures or docs change; `make docs-check` fails on a stale one.

## Control Center

All Control code lives in `src/control/` and is plain **CPython 3.12** for the host: stdlib
`asyncio`, no third-party dependencies (per `cc-protocol.md`). The protocol parser is shared:
`src/glider/cc_protocol.py` is symlinked as `src/control/cc_protocol.py`, so edit it once (in
`src/glider/`) and keep it CPython+MicroPython portable.

## Typical dev loop

1. Edit the module in `src/glider/`.
2. `tools/deploy.sh` — ruff-checks + `mpy-cross`-compiles each Python file to **`.mpy`**, wipes the
   board, and pushes to `/pyboard/` (only `main.py` stays source: the runtime needs that filename)
   (non-Python as-is); fails before touching the board if lint or compile fails.
3. Run the tests on-device: `cd src/glider/test && make test` (or `./run_tests.sh`).
4. Observe live behaviour through CC (telnet on 1235, browser on 8080) over the `panda` network.

## Scripting a board over CC (`tools/cc.py`)

For anything past a one-off poke, drive the board over CC instead of the interactive console — it
is the *designed* control channel (the dispatcher already answers `verify`/`probe`/`inspect`/
`update`/`arm`/`tlm`/`get-config`/`set-config`/...), and it sidesteps the flaky USB-CDC/rshell path
for complex bring-up. Start the hub once (`tools/control_center.sh`, which keeps the hub's whole console
in `~/coludo_cc_logs/`, one log per run; or `cd src/control && python3 main.py`); the board joins
`panda` and dials in. Then each command is one scriptable line with a verdict exit code:

```
tools/cc.py taster verify                 # pre-flight — exit 0 == clean, 1 == problems, 3 == not flight-ready
tools/cc.py taster probe imu_lsm6dso32    # one device self-test — exit 1 when it reports a problem
tools/cc.py taster inspect mission        # an inspectable's snapshot (pretty-printed JSON)
tools/cc.py taster tlm 2000               # telemetry rows buffered since the last tlm
tools/cc.py taster set-config launch @launch.config   # @path -> file contents (config push)
tools/cc.py taster update mission '{"launch_id":"flight.8"}'
```

It talks to the hub's `POST /api/cmd` (web port 8080; `--host`/`--port` to point elsewhere). Exit
code is the board's verdict (`0` only on `ok`/`pong`/`iam`, and for `verify`/`probe` only when the
result inside the `ok` is clean), so on-device tests chain in bash:
`until tools/cc.py taster ping; do sleep 2; done && tools/cc.py taster verify`. Note: it bypasses
any `http_proxy` (the hub is LAN/localhost — a system proxy would otherwise hijack the request).

## Working effectively with the AI agent

Much of this codebase is built in pair with Claude Code. To get reliable results (not just fast
typing), a few things matter more than clever prompts:

- **Front-load the spec and the acceptance test.** State up front what "done" means ("all objects
  inspectable, verified over a real wifi exchange"). It turns "build it all" into a target the
  agent can sequence toward.
- **Batch related thoughts** into one message instead of a stream of interrupts; each mid-flight
  scope flip costs a re-plan (and tokens).
- **Say the budget/completeness tradeoff** explicitly when they conflict.
- **Keep the loop tight:** conventions in `CLAUDE.md`/this file, a structured findings list,
  on-device tests after each change, small commits.

Reading:

- [Anthropic — Claude Code best practices](https://www.anthropic.com/engineering/claude-code-best-practices)
  — `CLAUDE.md`, permissions, plan mode, custom commands.
- [Anthropic — prompt engineering docs](https://docs.anthropic.com/en/docs/build-with-claude/prompt-engineering)
  — be explicit, give context/examples, let the model reason before acting.
- [Anthropic — Building effective agents](https://www.anthropic.com/engineering/building-effective-agents)
  — orchestration patterns (subagents, fan-out, verify-then-commit) for the bigger pieces.
- [Simon Willison — LLMs](https://simonwillison.net/tags/llms/) — practical, skeptical field notes
  on coding with these tools.
