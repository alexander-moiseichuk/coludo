# Control Center ↔ Board Protocol

This document specifies the wire protocol between the **Control Center (CC)** and the
**Main Controller** boards, and how the browser UI is bridged onto it. It is authoritative
for connection direction, framing, and the command set. It complements
[`board-config.md`](board-config.md) (which owns the config schema and activation lifecycle)
and is mostly about **prestart mode**. From ignition onward the board flies autonomously, but the
link is **not** dropped: whatever connection was made on the pad stays up while radio range lasts.
Reads keep working in flight. The **active** commands (probe, calibrate `<device>`, detect, bustune,
set-config, reset-config, reboot, and the push-begin/push/push-commit uploads) answer `err unsafe`
outside SETTING/DONE. `arm` and `verify` skip their fin-sweeping probes there: `verify` reports
`problems.probe: not run`, and `arm` refuses on the stage.

**The Rust board** (`src/avionics`, [`avionics-port.md`](avionics-port.md) §6) differs in three ways the hub sees:
- **The link after the launch:** once its stage machine has detected the launch, the board never rejoins, hunts or
  dials again. A connection made on the pad still runs until range ends it; at DONE the recovery beacon's AP is the
  only network. An operator `stage` hold is no launch: the board keeps reconnecting normally, and a hold or `stage
  setting` (from the console, once the link is gone) ends the rule.
- **Changes run only in SETTING:** the active commands answer `err unsafe` at DONE too, except the barometers'
  re-zero (`calibrate <barometer>`, `update <barometer> {"rezero"|"ground"}`), which also runs at DONE: the recovery
  from a false launch is `stage done`, the re-zero, then `stage setting`. On a Rust board the parts run once a second at
  DONE, so `update {"rezero"}` there reads the altitude over the last 6 s (in SETTING, three of the part's own
  periods).
- **Probes only in SETTING:** `arm` and `verify` sweep their probes only in SETTING, so at DONE too `verify` reports
  `problems.probe: not run`.

## Topology & roles

- **Boards are TCP clients.** On boot a board dials out to CC (host/port from the `wifi`
  section of its `board.config`). A board hosts no server and knows only CC's address.
- **CC is the single server / hub.** One CC instance accepts every board connection, keeps a
  registry of who is online, and brokers traffic between boards and operators.
- **Browser** talks HTTP + SSE to CC; **telnet/dev** talks the raw line protocol to CC. CC
  adapts both onto the same internal command set.

```
   browser ──HTTP + SSE──┐
                         ├──►  CC (single hub) ──TCP──►  board taster
   telnet  ──raw TCP─────┘                       └─TCP──►  board glider7a
```

## CC drives everything (poll model)

**CC initiates every exchange; boards only ever answer.** There are no unsolicited messages
from a board — no async push, no subscriptions, no out-of-band events. The consequences:

- **Timing is controlled by CC.** It decides when to poll health, telemetry, or logs, and it
  never overlaps requests (see [Heartbeat](#heartbeat--liveness)).
- **One outstanding request per board (lockstep).** CC sends a command and waits for the
  single response before sending the next to that board. No request IDs are needed to match
  responses. (Different boards are polled concurrently; only per-board is serial.) Every exchange is
  bounded by a timeout (**10 s**, `board.EXCHANGE_TIMEOUT_S`): a wedged board raises rather than
  hanging the hub, so one stuck board never blocks the others. `Board.command()` (the web
  `/api/cmd` path and the hub's own calls) allows **30 s** for `arm`/`verify`/`probe`/`calibrate`,
  whose probes sweep the fins; a line typed on the operator console is forwarded with the plain
  10 s. **A timeout gives the link up**: the hub closes the socket (a late reply would desync the
  lockstep), marks the board offline, and the board re-dials.
- **Data is pulled, not pushed.** Every record goes to the Recorder's UART ring. While a `log`/`tlm`
  window is open it is also **teed** into a separate bounded CC ring, which CC drains on demand. With
  no window open the board collects nothing for CC, and the UART path never changes.
- **"Events" are just log lines.** Since nothing is pushed, notable occurrences (validation
  failures, fallbacks) surface either as the `err` response to the command that caused them,
  or in the log buffer that CC polls.

## Transport & ports

Plain TCP, no encryption (trusted LAN; encryption is explicitly out of scope for now).

| Port | Peer | Protocol |
|------|------|----------|
| 1234 | boards | line protocol — boards dial in as clients |
| 1235 | operator / dev | line protocol + operator sugar (`list`, `select`) — telnet-friendly |
| 8080 | browser UI | HTTP for the page and commands, **SSE** for live streams |

## Framing

**Newline-delimited messages, one per line, all lowercase tokens.** The operator / Control form is
**target first**:

```
<board> <command> [params...]
```

- The **first token is the target**: a board id (from `board.id`, e.g. `taster`, always a bare
  whitespace-free token) or `all` to broadcast.
- **Control routes by that token and strips it**, forwarding `<command> [params...]` to the matched
  board socket(s). **A board receives `<command> [params...]` with no id** and never deals with
  routing — board-id handling lives entirely in Control. (`all` is a Control-side fan-out to
  every connected board; boards never see it.)
- The **rest** is parameters, whitespace-separated, with **no quoting or escaping** — both sides
  know each command's schema. A value is a **bare token** (no spaces) or **`base64:<data>`** (spaces,
  quotes, JSON, binary). **named** params are `key=value`; everything else is positional. Parsing
  is a trivial `line.split()`. JSON has no special case — it rides as a `base64:` value (e.g.
  `taster set-config board base64:<encoded-json>`).

**Responses** use the same framing minus the routing token: a board replies `<status> [params...]`
(`status` = `ok` / `err` / `pong` / `iam`), any structured payload being one `base64:`-encoded JSON
token. Control tags the reply back to the operator as `from <board> <status> [params...]`. The only
id a board ever emits is in **`iam`** (so Control can learn it on a new socket — see below).

## Connection & identification

On a fresh socket Control has not yet learned the board id, so it sends `whoami` **directly** (no
routing token); the board replies with the one message that carries its own id:

```
Control → board:   whoami
board → Control:   iam taster base64:<{"mcu":"esp32p4","firmware_version":"a1b2c3d4e5f6","config_id":"<hash>","config_source":"active","stage":"setting","uptime":812}>
```

Control registers socket ⇄ `taster`, begins its ~2 s poll loop, and thereafter routes operator
traffic to it by id. `config_id` is a hash/version of the running `board.config`, so Control can tell
whether its cached view of the board's config is current. `config_source` says how this boot chose
its config: `active` (the saved `board.config`), `active(config …, firmware … -- re-save to adopt)` (a
schema-version mismatch), `default` (no file), or `default(fallback: <reason>)`. The last one means
the saved file was unreadable or invalid, so **the airframe is running the bench default** (id
`taster`, watchdog off), and `health.degraded` carries it as `CONFIG FALLBACK -- …`. If a board
reconnects with an id already registered, CC drops the older socket and keeps the newest (a board only re-dials after a reboot or link loss).

At **ignition** the board does **not** drop the link. It stops *initiating* new connections
while airborne, but a connection made on the pad stays up until radio range ends it, and then CC
marks the board **offline**. While it lasts, the hub keeps heartbeating and fans `all` out to the
board like any other. That is why the board refuses active commands in flight (`err unsafe`),
while `stage`, `disarm` and every read stay open, since those are the operator's recovery.

The Rust board keeps the link too, but keys the rule on its stage machine's detected launch, not on the stage: from
the launch it never initiates a connection again, at DONE included (the beacon AP is its network there), so a board
whose pad session dropped stays offline for the hub. An operator hold is no launch and keeps the normal re-dial,
and a hold or `stage setting` from the console clears the rule. Plan B stops initiating on any airborne stage, holds
included, and hunts again at DONE.

## Heartbeat / liveness

CC polls each online board roughly every **2 seconds**. The heartbeat is a normal `health`
command, so it also refreshes the vitals the dashboard shows. Because CC owns all timing:

- If a **`health`** reply arrived within the heartbeat window, CC **skips** the beat. Other traffic
  does not count: a running log stream would otherwise freeze the dashboard's stage/armed/degraded.
- CC never sends a heartbeat while another request to that board is outstanding (lockstep); it
  waits.
- CC marks the board **offline** after **3 consecutive** missed beats (an empty read from a closed
  socket or a garbled reply, ~6 s), on a connection error, or as soon as an exchange **times out**.
  A board that falls silent (out of radio range) therefore goes offline about 12 s after its last
  reply: the 2 s beat plus the 10 s exchange timeout. The board is never auto-reconfigured —
  go/no-go stays with the operator (the strict model from `board-config.md`).

## Command catalog (Control → board)

These are the **board-facing** commands — Control has already stripped the routing id, so neither
the command nor its response carries one. Structured payloads are `base64:`-encoded JSON (shown
here decoded). `whoami` is the connection-level exception that returns the id.

| Command | Params | Response | Meaning |
|---------|--------|----------|---------|
| `whoami` | — | `iam <id> {json}` | identify a new socket (the one reply carrying the id). The JSON includes `stage`, `firmware_version`, `config_id`, and the board clock `epoch`, `boot_id` and `session` that CC's clock sync reads ([`recorder-wire.md`](recorder-wire.md)) |
| `ping` | — | `pong` | liveness |
| `health` | — | `ok {temp,mem_free,uptime,stage,layout,degraded[],…}` | vitals. Always: `temp`, `mem_free`, `uptime`, `stage`, `layout` (the revision this boot applied: `v1.1` detected, `v0.1 (declared)`, or `undecided`) and `degraded[]`. When the part exists: `position` (fresh GNSS fix), `clock`/`epoch` (board RTC), `launchpad`/`launchpad_set`/`site`, `agl` (fresh laser only), `calibration` ({device: instruction} still outstanding), `imu_calibration` (BNO055 sys/gyr/acc/mag), `armed`, `flight` (live panel), `tasks[]` (`{name, ok}`). `degraded[]` is empty when nominal, else any of: `attitude-backup` (the fused attitude comes from a source an enabled provider outranks -- the SEN0253's BNO055 standing in for the filter), `attitude-blind` (the attitude filter has had no fresh gyro for 100 ms, on every board: with a fresh backup below it the filter withholds and `attitude-backup` shows too; without one it keeps publishing a held roll/pitch that every staleness check passes, and this flag is the only report), `STAGE HELD`, `CONFIG FALLBACK -- <reason>`, `memory-rescued`, `needs-calibration`, `cc-less-fallback`, `WARM-STARTED (rebooted in flight)` |
| `stage` | `[name\|auto]` | `ok {stage,manual}` | get the stage; `<name>` holds it (pauses the sequencer — ground test); `auto` resumes |
| `arm` | — | `ok {armed:true}` / `err unsafe {problems}` | enable actuation — only when verify is clean (every device up + probe healthy, incl. mission launch-position; `problems` = `{name: '<driver> -- <why>'}`, see *Device verdicts* below — an unfitted alternative is not a problem) and the stage is SETTING under automatic sequencing (`problems.stage` otherwise, so `arm` never succeeds airborne or in DONE); arming pins the live GNSS fix as the launch point (freeze — tier-2 heading survives a mid-flight fix loss). The probes run on the ground only, and they **sweep each fin over its full `min_deg`..`max_deg` travel** (0–180° by default; no airframe profile narrows it), not the ±45° control limit. **Rust board:** the probes run in SETTING only. An entry the firmware cannot run yet is a failure (`<driver> -- not connected: no driver/activity -- not ported yet`). The **ring gate** refuses too, under `recorder` in plan B's recorder-probe words (`recorder rings: <why>`), when the flash ring's bring-up scan has not run, its eraser is not running, or fewer blocks are erased ahead of the writer than its reserve (~1 % of the ring); a full ring, a saver behind and no card are not refusals. The stage is **checked again when the control thread applies the arm**: a launch detected during the probe sweep refuses it under `stage` (plan B arms whatever the stage became). A request that waited more than **25 s** on the board before it could run is refused, `err unsafe {"arm": "the request waited <n> s: send it again"}`, so an arm never lands after the hub's 30 s timeout gave up on it. The launch-point freeze comes with the GNSS (M11) |
| `disarm` | — | `ok {armed:false}` | disable actuation (the control loop holds the fins neutral) |
| `log` | `[ms]` | `ok {lines:[...], dropped}` | poll-model: lines teed since the last `log`; re-arm teeing for `ms` more (default 1000, `0` stops). `dropped` = records the tee ring discarded |
| `tlm` | `[ms]` | `ok {samples:[...], dropped}` | poll-model: telemetry rows teed since the last `tlm`; re-arm teeing for `ms` more (default 1000, `0` stops) |
| `bustune` | `<kind> <id> <freq>` | `ok {kind, id, freq, devices: {name: 'ok'\|'<driver> -- <why>'}, all_ok}` | retune an i2c/spi bus to `<freq>` Hz in place (no reboot) and report which devices stay healthy — the bench frequency sweep. Never persisted: the CC `bustune` sweep prints the `set-config board` + reboot for the operator to run |
| `report` | — | `ok {stage, tasks:{...}}` | the Controller's aggregated task status (`controller.stats()`) |
| `objects` | — | `ok [name, ...]` | names of all `Inspectable` objects (for the `inspect`/`update`/`stats` targets) |
| `inspect` | `<object>` | `ok {props}` | `Inspectable.inspect()` of a named object |
| `update` | `<object> <json>` | `ok {changed:[...]}` / `err refused <why>` | `Inspectable.update()` — names of properties actually changed; `refused` when the driver rejects the change (e.g. an SDP810 tare before its first frame) |
| `stats` | `<object>` | `ok {stats}` | `Inspectable.stats()` of a named object |
| `probe` | `[deep] [name\|all]` | `ok {name: null\|'<driver> -- <why>'} [{name: '<driver> not fitted -- …'}]` | on-demand device self-tests; `all` also lists devices that never set up (`<driver> -- not connected: <reason>`) and a crashed run loop, and carries the unfitted alternatives, when there are any, in a SECOND map (*Device verdicts* below); `probe <alternative>` answers `{name: null}` then `{name: '<driver> not fitted -- …'}`, the same two maps. Active: each servo sweeps min → max → neutral over its full `min_deg`..`max_deg` travel (0/180° by default), one fin at a time, checking the INA226 rail draw when one is fitted. **Rust board:** `probe deep` answers the same maps, each passing part's datasheet self-test run after its probe (the drivers proper validates with: BMI323 feature engine, BMM350 TMR, BMP581 NVM integrity, BMP280 calibration, BNO055 power-on + built-in test, ICP-10111 OTP CRCs, LSM6DSO32 ST + gravity, SDP810 product id + scale) and its lines (the INA226's ALERT forced and released, its own edges taken back off the trip count; a laser's XSHUT and GPIO1); a failure reads `<driver> -- self-test <step>: <why>`. On a soldered board the lines are the point. The parts' channels lapse for seconds and the LSM6DSO32's test holds the control thread ~0.6 s, so `deep` runs only in SETTING while disarmed (`err unsafe` otherwise), and the control figures pause meanwhile: the held-back ticks count as `control`'s `paused`, not overruns, and the lateness, the work and the watches' lapses stay out of the flight figures (MEASURED on 7F before: +64 overruns, a 651 ms tick) |
| `calibrate` | `[name]` | `ok {name: instruction}` / `ok {name: null\|error}` | no arg: the devices with OUTSTANDING calibration, each an instruction string for the OPERATOR (the BNO055 wants the airframe moved -- NDOF never converges standing still; the pitot wants still air); `{}` = nothing outstanding, and devices with no requirement never appear. With a name (ground-only): run that device's calibration where the board can do it alone -- pitot still-air tare, baro ground zero, saving the BNO055's converged profile to NVS -- `null` = done, else what is still owed. Sibling of `probe`, which asks whether the hardware WORKS -- an uncalibrated IMU passes that and is still unfit to fly |
| `verify` | — | `ok {pass, devices, problems, alternatives, ready, readiness}` | verify board setup: every configured device (`<driver> -- up` / `<driver> -- down: <reason>` / not fitted) + probe, with an overall hardware PASS, plus the flight-readiness CONFIG gate as a separate `ready` verdict (`readiness` names each field-dangerous setting: watchdog off, flight loop off / zero gains, fin derating applied, no zone source) — the launch-pad re-check. `problems.stage` when the stage is held or not SETTING; airborne the probes are skipped and reported as `problems.probe: not run`. **Rust board:** the probe sweep runs in SETTING only (at DONE too `problems.probe: not run`); the ring gate refuses as in `arm` (`problems.recorder`); `readiness` is plan B's, with a missing `enabled` read as enabled |
| `detect` | — | `ok {detected, applied, detail}` | re-scan both I²C buses and report the revision they look like (`detected`: `v0.1` or `v1.1`, or null when undecided: `v1.0` is never detected, a v1.0 board scans as v1.1) beside what this boot applied (`applied` = `health.layout`). Applies nothing: a verdict only takes effect at the next boot, and only where `board.layout` is `auto` ([`board-config.md`](board-config.md)). Ground-only. **Rust board:** a BNO055 on a scanned port is re-armed after the scan: the scan's address-only probe knocks it into CONFIG mode, its fusion off (measured on the taster) |
| `get-config` | `[name]` | `ok {config}` | fetch a named config: `board` / `running` (the running config, the default), `saved` (what the NEXT boot loads: `board.config` through the boot's own `load()`, or the default it would fall back to -- start any read-modify-write here, since the running config predates an unrebooted save), `default` (built-in board default), `launch` (the mission) |
| `set-config` | `<name> <json>` | `ok {config_id}` / `err invalid <msg>` | save a named config: `board` validates + replaces the full snapshot (running config unchanged until reboot); `launch` merge-applies the fields into the mission + persists `launch.config` |
| `reset-config` | — | `ok` | delete `board.config`; next boot uses `config_default.py` |
| `reboot` | — | `ok` then disconnect | ack, then `machine.reset()` 200 ms later → boots from saved config. Not a guaranteed cold boot: a board that entered a stage while ARMED (a flight, or an armed ground run to DONE) comes back in that stage, re-armed, for up to 10 min -- see `coludo.md` → *In-flight reboot & warm start*. Power-cycle for a cold start |
| `push-begin` | `<path> <size> <sha256>` | `ok {staging, size}` / `err unsafe <why>` / `err badargs <why>` | open an upload. `path` is RELATIVE and may name a subdirectory (`drivers/bno055.mpy`) -- most of the firmware lives in `drivers/`, `tasks/`, `test/`. Refused if absolute, if any component is `..` or dot-led, or if the suffix is not `.mpy`/`.py`/`.config`/`.creds`: `open()` follows whatever it is given. Missing parent directories are CREATED, so a push can be the first thing to put a module in a package the running firmware predates. Ground-only -- refused while armed or in any stage but `setting`/`done` |
| `push` | `<seq> <base64>` | `ok {received, size}` / `err badargs <why>` | append chunk `seq` (from 0), strictly in order, 256 raw bytes per chunk. Bare UNPADDED base64, not the usual `base64:` token -- a `.mpy` is binary and `decode()` finishes with a utf-8 `.decode()` that fails on it. `+` and `/` are already safe characters; only `=` is not, so the sender strips it and the board restores it (length determines it exactly) |
| `push-commit` | `[path] [sha256]` | `ok {installed, bytes, sha, backup, reboot_required}` / `err badargs <why>` | verify the staged file's SHA-256 and install it atomically, keeping the previous version as `<path>.bak`. `path`/`sha256` are optional (so it stays typeable) but when given must match the open upload, so a commit aimed at the wrong transfer fails instead of installing whatever is staged. A short or mismatched transfer installs NOTHING and DISCARDS the staging file. **Reboot to load it** -- MicroPython holds the old module |
| `push-abort` | `[path]` | `ok {aborted}` / `ok {swept}` / `err badargs <why>` | no arg: drop the upload held in memory and delete its staging file. With a path: remove that `.ota` DIRECTLY, open upload or not -- the only way to clear staging orphaned by a reboot mid-push, since after a restart there is no in-memory upload to drop and the board has no shell |
| `push-status` | — | `ok {uploading, received, size, chunks, orphans}` | what is staged, so a reconnecting operator can orient, plus `orphans`: staging files left by transfers that did not survive. A leftover that cannot be listed is one that will never be removed, so this is the discoverable half of `push-abort <path>` |

Module updates (`push-*`) exist because deploying by USB means opening the airframe, which on a launch
day means unpacking a glider that is ready to fly. The three steps are deliberate: nothing touches the
live module until the last byte has arrived AND its digest matches, so a link that drops mid-transfer
leaves an inert `.ota` staging file rather than a half-written module the next boot would import. (`.ota`,
not `.tmp`: `commons.atomic_write_json` already writes `<path>.tmp` for config and mission saves, and a push
of `board.config` would collide with the board's own save.) What
this does NOT do is recover a board whose new module breaks the boot -- staging and the checksum stop a
CORRUPT file from being installed, but an intact-and-wrong one will import and fail, and that is a USB
recovery. Push what has been through `make test` on the bench board.

`inspect`/`update`/`stats` address an object by name (`inspect wifi`, `update servo_yaw <json>`);
the board resolves it from the registry of `Inspectable`s. `update` applies only supported,
changed properties and returns their names — saving/rebooting stays an explicit operator step.

### Device verdicts

Every device verdict names the device's DRIVER (its config entry's `driver`, else `activity`), because
a name alone cannot say which of two parts declared for one socket failed: `probe`, `verify` and `arm`
read `'<driver> -- <why>'` (e.g. `vl53l4cx -- not connected: setup failed (absent / miswired?) -- id
reads 0xEA, expected 0xEB -- wrong device on this bus/select (crosswired)`). A non-device inspectable
(`mission`) keeps its bare reason.

An **unfitted alternative** is an entry that failed setup while ANOTHER up device stands in for it --
the VL53L4CX and VL53L1X both declared on i2c:0 `0x29`, where the soldered part wins. All three
conditions must hold, or the entry stays a failure and still refuses `arm`:

- **the same I²C socket** -- `bus` is `i2c` and `(id, addr)` match (the id compares as text, `0` = `'0'`).
  Only an I²C address is a socket: a UART or PWM device has none, and an SPI entry's `addr` is its
  fallback for an I²C wiring -- on SPI the chip-select is the socket, so two SPI parts sharing a
  fallback address are two parts;
- **the same data** -- the same non-empty set of `provides` keys (both `{agl}`). A device declared at an
  answering address by mistake (a baro at `0x29` beside a working VL53L1X) feeds something else, so it
  is a failure, not "not fitted"; an entry that provides nothing has nothing to stand in for;
- **no shared reset** -- the failed entry routes no `xshut_pin` (a board `pins` name that resolves to a
  GPIO; `null` or `-1` is not routed), whatever the winner's own entry says: both entries describe one
  socket, so the failed entry's pulse lands on the part the winner is. Both laser drivers pulse XSHUT
  low in setup, BEFORE the model-id check, and that reboots whichever part is soldered: it still
  answers its model id (its probe passes) and never ranges again.
  `xshut_pin` is the only pin that counts -- `int_pin` is an input wired only after the id matched,
  which the unfitted entry never reaches. On v0.1 (or an undecided layout) both laser entries route
  XSHUT to GPIO5, so **declaring both refuses arming, by design**, in either setup order, and the
  reason says what to do: `vl53l1x -- not connected: <diagnosis>; shares XSHUT GPIO5 with laser_agl
  (vl53l4cx): its setup resets the fitted laser -- enable exactly one of laser_agl, laser_agl_l1x on
  this board`. On v1.0/v1.1 `layout` drops the laser pins, so both entries may stay enabled.

An alternative is not a fault: it is kept out of `problems`, out of the first `probe all` map (so its
contract stays `null` = healthy and a client that reads only that map -- an older dashboard,
`tools/cc.py`'s exit code -- no longer fails a healthy board), and is reported as `'<driver> not fitted
-- <winner driver> (<winner>) answers i2c:<id> <addr>'` -- in `probe all`'s second map (sent only when
there are alternatives), in `verify`'s `devices` and `alternatives`, and in the second map of `probe
<alternative>`, whose first map reads `{name: null}`. When the winner's run loop later crashes, the
winner is down everywhere (`probe`, `verify`'s `devices`, `arm`) and the line reads `... answered
i2c:<id> <addr> at setup, now down`. When NOTHING answers on the socket every entry stays a failure, so a
missing part still refuses `arm`. `bustune` leaves an alternative out of its per-device health (it is not
on the bus) and keeps `'ok'` for a healthy device, naming the driver on every other verdict.
The board sends maps; the dashboard lays them out one device per line under the action buttons (a
header naming the board and the verdict -- `N devices FAIL`, `all N devices pass`, or `N device(s) not
fitted` for a probe that covered alternatives alone -- then `<name>: <driver> -- <why>` per failing
device, then each alternative as not fitted) -- never `;`-joined.

### The mission object (launch identity + clock)

The per-launch identity — **launch id**, launch-**site** name, launch **position**
(`latitude`/`longitude`/`altitude`), and the board **clock** — is the `mission` Inspectable, so it
rides the generic `inspect`/`update` surface rather than bespoke commands:

```
> inspect mission
from taster ok {"launch_id":"hprc-t1","site":"pad-a","latitude":45.5,"longitude":-73.5,
                 "altitude":120,"clock":"2026-06-17T14:32:05","epoch":1781000000}
> update mission base64:{"epoch":1781000000}    (time sync — Unix seconds, sets the board RTC)
from taster ok {"changed":["epoch"]}
> update mission base64:{"launch_id":"hprc-t2","latitude":45.51}
from taster ok {"changed":["launch_id","latitude"]}
```

`epoch` is a momentary action (it sets the RTC, never stored); `inspect` reports the live clock as
both an ISO string and a Unix `epoch` for CC to compare against its own. **CC sets the clock itself on
connect** when `whoami` reports an `epoch` between 2000-01-01 and 2001-01-01 and the stage is SETTING. With the
epoch it may send `utc_offset` (minutes), `cc_position` (`[lat, lon]` or null; never `latitude`/`longitude`,
which are the launch pad) and `source` (`cc-auto`, `dashboard`). Every successful set appends a row to the
shared `session.csv` on the Recorder, which lists every boot whether or not its clock is set
([`recorder-wire.md`](recorder-wire.md)). A broadcast `all update mission base64:{"epoch":...}`
time-syncs the whole fleet. Unlike the board config
(whose draft lives on CC), the mission is small and edited live on the board; **`set-config launch`**
merge-applies a draft and persists it to `launch.config` — the per-launch counterpart to `board.config`
— so the launch identity survives a pre-flight reboot. `err unsupported` means the board has no
mission object.

### Log / telemetry retrieval

`log 5000` is **not** a look-back ("the last 5000 ms"). It returns the lines the board teed **since
the previous `log`** and keeps teeing for another 5000 ms. With no window open the board collects
nothing, and a window that lapses before the next `log` is **discarded**, not held. So the first
`log` after a gap returns nothing, and a poller must renew the window before it expires. Each drain
empties the tee ring, so consecutive batches never overlap and need no de-duplication. The hub's
stream asks for a window of 2× its poll interval for exactly this reason.

If the ring overflows during a window, the reply carries how many records were **`dropped`**:
`ok {lines:[...], dropped:n}` (and `ok {samples:[...], dropped:n}` for `tlm`). The count matters
because the tee is best-effort by policy: a full ring discards rather than raising, so a live stream
with a hole looks exactly like a quiet sensor unless the number is reported. There is no
`"truncated"` field -- the board has never sent one. `tlm` behaves the same way for telemetry rows.

### Config commands map to the activation model

`set-config` and `reboot` are deliberately **separate** commands, matching the
save/reboot-separated model in [`board-config.md`](board-config.md). The editable *draft*
config lives on **CC** (it holds the UI/operator state, seeded by `get-config`); only the full
snapshot is pushed via `set-config board`. The board firmware therefore needs no per-field config
mutation handlers — just "validate-and-persist a whole config," "delete config," and "reboot."
A failed validation comes straight back as `err invalid <msg>` and the board keeps running its
previous config.

### The Glider Command Language (the Rust board)

The Rust firmware (`src/avionics`) keeps every command above and adds the operator's own: the **Glider Command
Language** (GCL, `src/avionics/crates/gcl`, shared with proper). It is not a second protocol. A GCL line is a CC line,
`command [sub] [word ...] name=value ...`: positional words, `name=value` named parameters, `base64:` for a value
with a space, parsed by the same parser.

- **One point of injection.** The board's CC executor is the only dispatcher. The USB console and the hub hand
  it their lines alike; it answers a CC command from its table, and passes any other name to the GCL registry.
  So `video start fps=25` works from the hub (`cc.py <board> video start fps=25`), and `stage`, `health` and the
  rest work from the console.
- **Components own their commands.** Each component registers its commands when it activates:
  - the SD card when it mounts: `sdtest`, `video start|stop|stats`, and the card's files (the flight recorder's
    console has the same three):
    - `ls path=<dir>`: `ok {"path": ..., "entries": [[name, bytes], [name/, null], ...]}`, the root's `videos/`
      listed on a two-partition card although partition 1 does not hold it;
    - `df`: `ok df layout=<one_partition|two_partitions|...> recordings=<free>/<total> [videos=<free>/<total>]`
      in MB, measured now;
    - `rm path=<path> confirm` (SETTING only): a file, or a directory with all it holds. It refuses the root,
      `..`, this boot's session directories and any directory holding one (`videos` too): the ring_saver and the
      camera write there now. How the HITL runs clear a card before a test (the operator, 2026-10-11), and the
      dashboard's 'clean SD card' (2026-11-27): in SETTING, every session but the running one, at the root and
      under `videos/`, after `df`'s use and the list are shown and the operator says yes (`tools/board_clean.py`'s
      full clean; `sessions.csv`, `entry.gcl` and `videos/` stay);
  - the diagnostics: `load`, `pace`;
  - the credential store: `wifi`;
  - the C6 link: `c6reset`;
  - the system: `panic`.

  A driver will register its own when its part answers. `help` lists exactly what this board runs, with each
  command's component, parameters (kind, range, default) and words. Adding or removing a component needs no edit
  elsewhere.
- **Validation from the declaration.** A command takes only the parameters and words it declares. A wrong name, a
  value out of range, a missing required parameter, or a missing subcommand answers
  `err badargs <what it does take>`.
- **The same gates as the CC commands.**
  - Every GCL command that changes the board, loads a core or takes the board away runs only in SETTING:
    `err unsafe refused -- stage is X (changes only in setting)`.
  - A command whose arguments must never cross the network is console only (`wifi`: the hub logs every line).
    The board then answers the hub `err unsafe <command> is console only`. The hub has still logged the line,
    so never type a password at the hub.
  - A command that takes the board away needs the word `confirm` (`panic confirm`, `c6reset confirm`), and so
    does one whose work cannot be undone (`rm path=... confirm`); the refusal says which.
  - A bus diagnostic (`i2c read`, `i2c touch`, `i2c general-call`, `imu mute`) also refuses while armed, `err unsafe
    refused -- armed (bus diagnostics only while disarmed)`: it holds a bus owner off its parts, so never in the
    last seconds on the pad (M9). `bustune` (a CC command) runs armed only back to the bus's configured clock, so an
    interrupted sweep can be undone.
- **Replies carry their figures as `name=value` params** (`ok control schedule_hz=100 ...`); the hub passes them to
  its operators as they came, each value in the protocol's own encoding (plain when simple, `base64:` otherwise).
- **Long diagnostics** (`load`, `pace`, `sdtest`) answer after their `seconds=` window. The hub gives them its
  30 s exchange timeout, so keep the window under ~25 s through the hub.
- **Video has one owner** (M7): `video start` and `video stop` go to the video thread, the only caller of the
  camera's start and stop, and wait for its answer. It also starts the flight recording at `arm` (replacing an
  operator's recording, logged), stops it at a `disarm` in SETTING, and stops any recording at DONE. `video start`
  stays SETTING-only; `video stop` also runs at DONE and is refused in the air; each answers within 10 s (a busy or
  silent video thread is answered as such).

`tools/avionics_console.py` is the operator's end on USB:
- an interactive console with history and tab completion from `help`;
- one command, or several with `-c`, in one attach;
- replies rendered readably.

## Responses & error codes

A board reply carries no id (Control re-tags per socket); only `iam` carries one.

| Status | Form | Meaning |
|--------|------|---------|
| `ok` | `ok [base64:json]` | success, optional result payload |
| `pong` | `pong` | reply to `ping` |
| `iam` | `iam <id> base64:json` | reply to `whoami` (carries the id) |
| `err` | `err <code> <msg>` | failure |

Board error `code`s (short, lowercase): `badcmd` (unknown command), `badargs` (malformed params,
or a refused upload chunk/commit), `invalid` (config failed validation), `unsafe` (an active command
outside SETTING/DONE, an upload while armed, or an `arm` refused on its problems), `refused` (a
driver rejected an `update`), `unsupported` (capability absent on this board), `internal`
(unexpected fault). There is **no `busy`**: the lockstep means a board never has two requests to
refuse between.

Control's own replies are `from cc err <code> …`: `noboard <id>` (unknown or offline target),
`offline <id>` (the board dropped mid-command), `badargs`, `badcmd`, `unsupported`, `internal`, and
`nofix` (`assist` without a 3D host fix); a multi-step command reports the step that failed as the
code (`push-begin`, `push`, `push-commit`, `set-config`, `bustune`). A board whose exchange raised
during a relayed command is reported as `from <id> err <exception>`, e.g. `timeouterror`.

## Operator commands (operator ↔ Control only)

A first token that is a known board id (or `all`) routes to a board; otherwise it is a
**Control command**, handled by Control and never sent to a board:

| Command | Meaning |
|---------|---------|
| `help` | `from cc ok {commands:[...]}` — all commands; `help <command>` for one |
| `list` | `from cc ok [{id, online, stage, layout, config_id, …}]` — connected boards, each with its cached health and `health_age`/`stale` (how old that health is) |
| `select <board>` | set this session's **sticky** target; afterwards a bare `<command>` is routed to it |
| `who` | `from cc ok {selected}` — current selection |
| `cache` | `from cc ok {...}` — a board's cached properties (config/inspect/stats/health) without touching it; defaults to the selected board |
| `assist` | push the host GPS position into a board's mission (launch-site sync) |
| `gps` | the host GPS fix; `gps <board>` also shows that board's on-board GNSS for comparison |
| `bustune <board> <i2c\|spi> <id> [margin-steps]` | sweep a sensor bus UP a frequency ladder to its max stable rate; prints the `set-config` to apply, persists nothing |
| `push <board> <file> [name]` | carry a local module/config to a board over the link (`push-begin` / `push` / `push-commit`, SHA-256 checked) and install it; reboot the board to load it |

**Sticky select / broadcast:** after `select taster`, typing `health` is routed as `taster
health`; an explicit `<board>`/`all` first token overrides it for that line. Control tags every
relayed reply with its source (`from taster ok …`), so the operator always sees who answered.
`all` fans out to every connected board and yields one tagged reply per board.

**Log streaming** is board-first like any other command, but **intercepted by Control** rather than
forwarded as a one-shot: `<board> log [ms]` (default 1000) starts a per-board poll task that sends
the board-facing `log <2×ms>` every `ms` (the doubled window never lapses between polls) and
surfaces each line to the console as `<id>: <line>` and the `/logs` SSE feed; `<board> log off` (or `0`) stops it and sends a final `log 0` so the board
stops collecting. `all log <ms>` streams every online board. (The raw one-shot board-facing `log`
remains available programmatically via `POST /api/cmd`.)

Example telnet session (response JSON shown **decoded for readability**; on the wire each is one
`base64:` token):

```
> list
from cc ok [{"id":"taster","online":true,"stage":"setting","config_id":"a1b2"},
            {"id":"glider7a","online":true,"stage":"setting","config_id":"c3d4"}]
> select taster
from cc ok {"selected":"taster"}
> health                         (routed as: taster health)
from taster ok {"temp":54,"mem_free":812000,"uptime":90422,"stage":"setting",
                 "position":[25.5144,-80.3918],"clock":"2026-08-28T21:00:00","armed":false,
                 "agl":3.2,"flight":{"airspeed":14.2,"fin_cap":30,"active":true}}
> inspect wifi
from taster ok {"ssid":"panda","rssi":-52,"tx_power_dbm":11}
> all ping
from taster pong
from glider7a pong
> taster reboot
from taster ok
```

## Browser bridge (HTTP + SSE)

CC exposes the same capabilities to the browser without the browser ever speaking raw TCP:

- **`GET /`** — the UI page (static assets).
- **`GET /api/boards`** — JSON list (same data as `list`).
- **`POST /api/cmd`** — body `{board, command, params[, named]}`; CC runs the command against the board
  (respecting per-board lockstep) and returns the response as JSON. Used for one-off actions
  (`set-config`, `reboot`, `get-config`, …). `named` carries a GCL command's `key=value` params (`ls path=/`,
  `rm confirm path=...`), which the line puts after the positional ones.
- **`GET /events`** — a **Server-Sent Events** stream, one `data: {"cc": {time, gps}, "boards":
  [rows]}` frame every heartbeat: the hub's own clock and host-GPS status, and the same rows as
  `list` (the live table). SSE is chosen over WebSocket because the live need is server→browser
  streaming, it is plain HTTP (no extra dependency), and browser→board actions are ordinary POSTs.
- **`GET /hud`** — the walk-test HUD: attitude horizon, per-fin commanded angles, airspeed, fin cap,
  heading-to-zone, wind and AGL on one glanceable page. Fully offline (no CDN), because the field has
  no internet.
- **`GET /api/board/<id>`**, **`POST /api/log`**, **`POST /api/op`**, **`POST /api/assist`**,
  **`GET /api/absent`** — the per-board detail, log slice, operator-command bridge, GPS assist push,
  and the roster's not-currently-connected list.
- **`POST /api/log`** — body `{board, kind, interval_ms}` (`kind` `log`, the default, or `tlm`;
  `interval_ms` ≤ 0 stops); starts/stops the hub's per-board stream from the dashboard, the same
  toggle as the operator's `<board> log <ms>`.
- **`GET /logs`** — a **Server-Sent Events** stream of `{board, line}` log lines, pushed as the
  hub emits them while a stream is active (enabled via `POST /api/log` or `<board> log <ms>`).

The browser is thus a thin view over CC's polling: CC is the only component that polls boards,
and it relays results both to telnet operators and to SSE subscribers.

## Python implementation notes (non-binding)

Targeted at stdlib-only `asyncio`:

- `asyncio.start_server` for the two TCP listeners (1234 boards, 1235 operators).
- One coroutine per board connection drives the poll loop and serializes commands (lockstep).
- A small in-memory registry maps board id ⇄ connection, last-seen time, and cached
  `config_id`/health.
- HTTP + SSE on 8080 via `asyncio`/stdlib `http.server`; SSE is just a long-lived
  `text/event-stream` response fed from the registry's update fan-out.
