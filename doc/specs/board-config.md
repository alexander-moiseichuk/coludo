# Board Configuration

This document is the **authoritative reference** for how a Coludo Main Controller is
configured, persisted, changed, and re-activated. Where `coludo.md` describes hardware,
Wi-Fi, or storage behaviour that conflicts with this document, **this document wins**.

## Why a config file exists

The controller hardware is deliberately variable:

- Different MCUs: WaveShare ESP32-P4-WIFI, FireBeetle 2 ESP32-P4 (Wi-Fi not yet working),
  or an ESP32-C6 low-end variant.
- Redundant sensors may be present for fusion (e.g. BNO055 **and** ADXL375, plus GNSS).
- Pin assignments differ per board revision.

So the firmware must not hardcode the hardware set. A single configuration file describes
*what this board is*, and the controller reads it at boot to decide which tasks and
component drivers to instantiate.

## Design principles

1. **Immutable for the duration of a run.** There is no live-edited running state that can
   drift from disk. To change anything, the operator saves a new config and re-activates the
   board. The board always boots from the saved config, so *running options always equal
   saved options*. "Restart from the same conditions" is therefore a property of the design,
   not a feature bolted on.
2. **Operator authority (strict model).** The board runs exactly what the operator
   configured. It never second-guesses the operator by silently enabling or disabling
   components. If reality does not match the config (a sensor is unplugged), that is surfaced
   as a health signal — see [Validation vs Health](#validation-vs-health) — and a human makes
   the go/no-go decision.
3. **Never brick, never boot-loop.** A corrupt or invalid saved config falls back to the
   firmware defaults in a flagged, degraded state and reports it to the Control Center (CC):
   `whoami` carries `config_source` `default(fallback: <reason>)` and `health.degraded` carries
   `CONFIG FALLBACK -- <reason>`. The board is always reachable.

## The three layers

```
config_default.py   baked into firmware — human-edited, the safe fallback / floor
        │  loaded first
        ▼
board.config          saved active config — JSON, a FULL snapshot of what the board runs
        │  replaces defaults, then VALIDATED
        ▼
in-memory objects   tasks + component drivers built from the validated active config
```

- **`config_default.py`** — a Python module shipped with the firmware. Human-authored, so it
  may use comments, hex addresses (`0x28`), and per-MCU variants. It is the fallback used
  when no valid `board.config` exists.
- **`board.config`** — the active config the board actually runs. It is a **full snapshot**, not
  a delta against the defaults. A snapshot reproduces the exact same conditions even if the
  firmware defaults later change; a delta would silently drift.
- **in-memory objects** — never persisted, never the source of truth. They are rebuilt from
  the active config on every activation.

**Power-on and re-activation use the same code path:** load defaults → if a valid `board.config`
exists, use it instead → validate → build tasks. One activation path to write, one to test,
identical behaviour every time.

## Schema

`board.config` (and the dict produced by `config_default.py`) has these top-level sections.

> **This example is an ABRIDGED SHAPE ILLUSTRATION, not a working config.** It shows a handful of
> sensors so the section structure is readable; the live board carries ten, on three bus families,
> with pin names this excerpt omits. **`src/glider/config_default.py` is the only source of truth** —
> copying this block will not boot a glider. To see the real thing:
>
> ```bash
> python3 -c "import sys, json; sys.path.insert(0,'src/glider'); \
>             import config_default; print(json.dumps(config_default.default(), indent=2))"
> ```

```json
{
  "version": "20260725",

  "board": { "id": "glider-01", "mcu": "esp32p4", "layout": "auto", "setup_retries": 3 },

  "wifi": {
    "mode": "sta",
    "ssid": "coludo-cc",
    "password": "...",
    "cc_host": "192.168.10.1",
    "cc_port": 1234,
    "tx_power_dbm": 11
  },

  "buses": {
    "uart": { "1": { "tx": 20, "baud": 921600 },
              "2": { "tx": 22, "rx": 23, "baud": 9600 } },
    "i2c":  { "0": { "sda": 7, "scl": 8, "freq": 400000 },
              "1": { "sda": 31, "scl": 30, "freq": 400000 } },
    "spi":  { "1": { "sck": 48, "mosi": 47, "miso": 46, "baud": 5000000, "mode": 3 } }
  },

  "pins": {
    "led_status": 2,
    "separation_switch": 33,
    "servo_yaw": 26,
    "servo_eleron_left": 27,
    "servo_eleron_right": 32
  },

  "fins": {
    "concurrency": 1,
    "limit_multiplier": 1.0,
    "mixer": {
      "neutral_deg": 90,
      "limit_deg": 45,
      "surfaces": {
        "servo_yaw":          { "yaw": 1 },
        "servo_eleron_left":  { "pitch": 1, "roll": 1 },
        "servo_eleron_right": { "pitch": 1, "roll": -1 }
      }
    }
  },

  "sensors": [
    { "name": "accel_adxl375", "driver": "adxl375", "bus": "spi", "id": 1,
      "cs_pin": "adxl375_cs", "enabled": true,
      "provides": { "accel": { "priority": 0, "timeout_ms": 5 } } },

    { "name": "baro_icp10111", "driver": "icp10111", "bus": "i2c", "id": 0, "addr": 99,
      "enabled": true,
      "provides": { "altitude": { "priority": 0, "timeout_ms": 100 } } },

    { "name": "baro_bmp280", "driver": "bmp280", "bus": "i2c", "id": 0, "addr": 118,
      "enabled": true,
      "provides": { "altitude": { "priority": 1, "timeout_ms": 200 } } },

    { "name": "laser_agl", "driver": "vl53l4cx", "bus": "i2c", "id": 0, "addr": 41,
      "enabled": true,
      "provides": { "agl":      { "priority": 0, "timeout_ms": 20 },
                    "altitude": { "priority": 2, "timeout_ms": 20 } } },

    { "name": "gnss", "driver": "atgm336h", "bus": "uart", "id": 2, "addr": null, "hz": 10,
      "enabled": true,
      "provides": { "position": { "priority": 0, "timeout_ms": 150 },
                    "altitude": { "priority": 3, "timeout_ms": 1000 } } }
  ],

  "components": [
    { "name": "recorder", "activity": "recorder", "bus": "uart", "id": 1, "enabled": true },
    { "name": "led", "driver": "led", "pin": "led_status", "enabled": true }
  ]
}
```

### Section reference

- **`version`** — the **config schema version** (`YYYYMMDD`) the file was produced from, stamped by
  `config_default.CONFIG_VERSION`. It travels into `board.config` on save and **stays there forever**.
  The saved config always wins as-is (what you saved is what flies — a flight stays reproducible, and a
  board never silently runs something you did not persist), but `config.load()` compares the two and
  reports a mismatch through its `source` string, which surfaces in the boot log, the capture's
  provenance line and CC. A config produced before a newer firmware's tree simply *lacks* its new
  devices; without this stamp that shows up only as a sensor that mysteriously never ran.
  **Bump `CONFIG_VERSION` on any change to the config tree or its defaults** — a new sensor/component, a
  renamed or moved key, a changed default. Not for comment/docstring edits. Re-save the board config
  (CC) to adopt the new tree.
- **`board`** — identity and MCU type. `mcu` is one of `esp32p4`, `esp32c6`, `firebeetle2p4`
  and lets the firmware select MCU-specific behaviour. `setup_retries` is the boot setup-attempt
  count per device (flaky breadboard contacts; `1` = no retry). (`rev` is still in every config but
  nothing reads it; the board revision is `layout`.)
- **`board.layout`** — which main-board revision to lay the config out for, applied at boot by
  `layout.resolve()` before any driver is set up. Two things are decided, and they are separate:
  - **the bus MAP** — `v0.1` or `v1.x`: which I²C bus four devices sit on (ICP-10111 `0x63`, SDP810
    `0x25`, laser `0x29`, INA226 `0x40`), the `i2c:1` clock (400 / 100 kHz), whether the ADXL375 (SPI)
    is fitted, and which optional control pins are routed (the laser INT/XSHUT on v0.1 only; GPIO4
    `accel_int1` belongs to the ADXL375 on v0.1 and to the BMI323 on v1.x). **Placement alone decides
    the map**: the attitude module sits on `i2c:0` on every board, so it never votes for one.
  - **the attitude MODULE** — the **SEN0697** (BMI323 `0x69` + BMP581 `0x47` + BMM350 `0x15`) is the
    PRIMARY on every board and is expected (enabled) on every revision except the declared legacy
    `v1.0`. The **SEN0253** (BNO055 `0x28` + BMP280 `0x76`) is `v1.0`'s module and otherwise belongs to
    no revision: it is an optional **backup**, enabled only when a boot scan finds it. A taster or an
    experimental board may carry both; flight boards normally carry the SEN0697 alone.
  - **the RANKING** — wherever the SEN0253 is enabled, `layout.apply()` demotes each of its quantities
    to strictly below every enabled SEN0697 / attitude-filter provider of it (`attitude` p2 behind the
    filter's p1, BMP280 p2 behind the BMP581's p1, BNO055 `accel` below the BMI323 and the ADXL375), and
    the ADXL375 to one below the BMI323 on `accel` wherever both are enabled (v0.1). **In code, whatever
    the config says**: every config saved before 2026-10-05 carries the BNO055 at `attitude` p0 and the
    BMP280 tied with the BMP581. It only ever demotes; each move is in the boot log
    (`imu_bno055 attitude p0->p2`).

  The three revision names:

  | revision | bus map | attitude module | board |
  |---|---|---|---|
  | `v0.1` | v0.1 (+ ADXL375) | SEN0697 | TMS-7C, the one v0.1 board left |
  | `v1.1` | v1.x | SEN0697 | the taster, TMS-7F |
  | `v1.0` | v1.x | SEN0253 alone, no SEN0697 — **legacy, declared only** | TMS-7E as built, configs saved for it |

  - `v0.1` / `v1.0` / `v1.1` — **declared: always wins**, no scan. `layout.apply()` rewrites the
    config for that revision. With no scan there is nothing to say whether a SEN0253 is fitted, so on
    `v0.1` / `v1.1` its parts keep the config's own `enabled` — off in the default, on only where the
    config says so. A declared `v1.0` enables them: that build IS the SEN0253.
  - `auto` (the `config_default.py` value; any value other than the three revisions does the same) —
    scan both buses. The map is the placement majority, and **a scan never names `v1.0`**: the v1.x map
    is always `v1.1`, whichever module answered, because the SEN0697 is the one expected and a missing
    primary must fail its setup and refuse `arm`, not be switched off. The SEN0253 parts the scan found
    on `i2c:0` are enabled and the rest disabled. **An empty, anchorless or tied scan is undecided**: the
    bus map and the fitted parts stay as written and the boot log says so — the config as written runs,
    and the default as written expects the SEN0697 on the v0.1 map. Only the ranking still applies.
  - **Absent = a declared `v0.1`**, not `auto`: a saved config replaces the default wholesale, and
    every profile written before the key existed is a v0.1 airframe (the 7C configs carry no `layout`
    on purpose). **So a keyless config copied onto a v1.x board comes up laid out as v0.1**
    — ICP-10111, pitot and laser on the wrong bus, v0.1's parts enabled — and `health.layout` reads
    `v0.1 (declared)`. Give a v1.x profile `"layout": "auto"` or its revision.
  - A config saved before 2026-10-05 (schema `20260828`) still carries the old module meaning: BNO055
    at `attitude` p0 and enabled, SEN0697 disabled or missing. Revision `v0.1` now enables the SEN0697
    (where the entries exist) but leaves a declared SEN0253 enabled, so such a profile on a SEN0697
    board fails the BNO055's setup and refuses `arm` — regenerate it (`tools/make_telemetry_config.py`).
    Its priorities need no regeneration: the ranking above corrects them at boot.

  `health.layout` shows what this boot applied (`v1.1`, `v0.1 (declared)`, `undecided`); the CC
  `detect` command re-scans on demand and reports the verdict beside it, with the evidence
  (`placement v0.1:N v1.x:M`, `SEN0697 n/3`, `SEN0253 n/2`), applying nothing until the next boot. See
  [`../hardware.md`](../hardware.md) → *Running one firmware on both boards*.

  `layout.apply()` sets `enabled` on every **revision-dependent** part (the ADXL375 and the SEN0697's
  BMI323 + BMM350 + BMP581) from what the revision fits, and — after a scan, or on a declared `v1.0` —
  on the SEN0253's BNO055 + BMP280, so an `enabled: false` on one of those is overridden at boot. To take a
  dead or removed one out, give it **`"fitted": false`** as well: apply() then keeps it disabled. Any
  other device is left alone and `enabled: false` is enough.
- **`fins`** — one home for fin/servo control: `concurrency` (max servos slewing at once through
  `servo.move()`; `== fin count` = no limit). **It gates `move()` only**, and nothing at boot or in
  flight calls it: boot centring, the mixer, probe sweeps and `update` write the PWM directly, so it
  does NOT protect a weak supply -- disable the servos for that. Defaults to `1`; the profiles set
  their own (TMS-7C `1`, TMS-7D/7E `3`, TMS-7F `1`), `limit_multiplier` (the dynamic-pressure
  governor's safety dial, `1.0` nominal), and the `mixer` (the elevon + rudder mixing matrix —
  `surfaces` gains, `neutral_deg`, `limit_deg`). Each fin's mechanical zero is the servo component's
  own per-fin `trim` (degrees), NOT here.
- **`wifi`** — the board is a **station (STA)** that joins the network hosted by **CC**.
  (The earlier "glider hosts an AP" idea in `coludo.md` is superseded.) `cc_host`/`cc_port`
  point at the CC service; `tx_power_dbm` is the operator-tunable signal level.
- **`buses`** — grouped by type (`uart` / `i2c` / `spi`) then id, with pins and parameters. A
  sensor/component addresses one with two fields — **`bus`** (the kind, e.g. `"i2c"`) and **`id`**
  (its int id, e.g. `0`) — so nothing parses a `"type:id"` string; the helper
  `config.bus(cfg, kind, id)` resolves the spec, and a driver gets the numeric id straight from the
  component's `id` for `I2C(id)`/`UART(id)`. (Bus-section keys are JSON strings; the `id` field is
  the int, normalized on lookup.)
- **`sensors`** — data providers. Each declares what quantities it `provides` (with priority +
  timeout); several may provide the same quantity with different drivers/priorities, and the
  fusion layer groups by quantity and orders by priority. **`components`** are the consumers /
  actuators / system tasks. Each sensor/component names its implementation with **`driver`** (a HAL
  driver from `drivers/`) or **`activity`** (a higher-level subsystem from `tasks/`); both resolve
  through the one registry, and `config.device(cfg, driver=…)` finds a device by either.
- **`pins`** — discrete signals (LED, separation switch, servo PWM lines). The concrete GPIO
  numbers for the WaveShare ESP32-P4-WIFI6 — and which GPIOs are reserved (Wi-Fi C6, console,
  SD, codec) — are in [`../doc/waveshare_esp32p4_pins.md`](../doc/waveshare_esp32p4_pins.md).
  The values in the example above are that board's recommended map.
- **`components`** — the declarative hardware list. Each entry has a `name`, a `driver`, a
  `bus` reference, an optional `addr`, an `enabled` flag, and a `provides` map. JSON has no
  hex literals, so addresses are decimal (`0x28` → `40`); `config_default.py` may use hex.
  - **The camera (Rust firmware, `src/avionics`):** a component whose `driver` is `"ov5647"` declares
    the flight camera on the CSI connector, e.g. `{"name": "camera", "driver": "ov5647", "enabled": true,
    "clock_hz": 27000000}`. **`clock_hz`** is the module's oscillator: modules differ (the taster's
    24 MHz, 7F's Arducam 27 MHz), and a wrong one stretches every frame rate by the ratio. A whole
    number of Hz written as a float (`27e6`) counts. A missing or unusable one (not a whole 6–27 MHz) is
    taken as the stock 25 MHz, with a boot warning that shows the value. No camera entry, or a disabled
    one, means no video, and the encoder's internal RAM stays unreserved; with a card mounted, the boot
    warns about it. The SCCB is the board's i2c:0 by wiring, so the entry names no bus.
  - Plan B had no camera of its own (the Luckfox recorded video), so older files, which have none, stay
    valid. The reverse does not hold: **plan B refuses to arm with the entry**, because its registry has
    no `ov5647` implementation and counts the camera as a failed device. Keep the entry out of configs
    for MicroPython boards.
- **`recorder`** — PSRAM ring sizes (`tlm_capacity`, `log_capacity`, `cell_size`; a Rust board validates them and
  sizes nothing from them: its rings are fixed and its flash ring takes the partition, avionics-port.md §3.2), the stats
  cadence (`stats_ms`), the global telemetry rate **`telemetry_ms`**, and the optional **`session`**.
  > **`telemetry_ms` is the GLOBAL decimation every stream inherits**; a stream declaring its own
  > non-zero rate keeps that instead, and **`0` means no decimation at all**, not "the default".
  > It must sit in THIS section: `Recorder.setup()` reads `config['recorder']['telemetry_ms']` and
  > nothing merges a component's keys into a section, so the same key on the recorder *component*
  > entry is read by nobody and the 20 ms class default silently wins. That is exactly what happened
  > between 2026-08-02 and 2026-08-28, and the key being undocumented here is how it went unnoticed.

  **`session`** is the prefix every capture file on the Luckfox is named by, `<session>_<stream>.csv`.
  Normally absent: the board then uses its **boot id**, a per-boot NVS counter printed `%06u`
  (`000123`; [`recorder-wire.md`](recorder-wire.md)), and only bring-ups that bypass `main.py` fall back
  to `YYYYMMDD_HHMMSS_<6-digit random>`. Set it from the test system to assign the **whole** prefix
  verbatim, e.g. `20260807_143012_catapult-run3`.
  > **Keep the `YYYYMMDD_HHMMSS_<tag>` shape.** The board has no battery-backed RTC, so left to
  > itself its date is 2000-01-01 and only the random part separates one boot from the next — CC
  > has the trustworthy clock, and a run label there makes a capture self-identifying on disk.
  > Host tools strip the date/time by pattern and then **derive** the trailing tag from the capture
  > (`flight_telemetry._session_tail`), so tag-less, random-tagged and labelled captures all parse
  > to the same stream names.
  >
  > ⚠️ **Set it per run, or leave it out.** Config is immutable-per-run and *saved*, so a `session`
  > left behind is reused verbatim by every later boot — a guaranteed collision, strictly worse than
  > the random suffix it replaces. Colliding boots **append into each other's files**: two flights
  > land in one CSV with uptime restarting midway, which no downstream parsing can separate.

### Fusion is derived, not duplicated

Each sensor declares what measured quantities it `provides`, each with a `priority`
(lower = preferred) and a `timeout_ms`. The fusion layer groups all enabled sensors by
quantity and orders them by priority, e.g. from the example above:

- `altitude` → `[icp10111 (p0), bmp280 (p1), laser_agl (p2), gnss (p3)]`
- `accel`    → `[adxl375 (p0), bno055 (p1)]`
- `position` → `[gnss (p0)]`
- `agl`      → `[laser_agl (p0)]`

So one logical quantity can have several hardware providers (different drivers, redundancy); the
fusion layer (round-robin / first-answering / freshest-data, per quantity) picks among them by
priority and timeout. Adding or disabling a sensor updates fusion automatically. There is no separate fusion table
to keep in sync.

### What is NOT in board config

**Mission config** (launch id, launch-site position, and later altitude thresholds / target
point) is *per launch*, not *per board*, and lives in a dedicated **`launch.config`** loaded by
the `mission` object (`mission.py`). Board config describes the vehicle's hardware; mission config
describes a specific flight. Unlike `board.config` (whose draft lives on CC and is pushed whole via
`set-config board`), the mission is small and edited live on the board through the Inspector
(`update mission {...}`, including `epoch` for time sync) and persisted with `set-config launch` — see
[`cc-protocol.md`](cc-protocol.md). The board clock is part of the mission surface but is the
RTC's, never persisted.

## Lifecycle and activation

All configuration changes happen in **prestart mode only**. There are **no config changes
during flight**: from ignition onward the board is autonomous and the config is frozen. The link
itself can outlive ignition (see cc-protocol.md), so this is enforced on the board. `set-config`,
`reset-config`, `reboot` and the uploads answer `err unsafe` outside SETTING/DONE.

**Save and reboot are two separate operator actions:**

```
1. Operator edits settings in the CC browser UI (enable/disable components, tx power, ...)
2. Operator requests SAVE
       → board validates the resulting config
            ├─ invalid → reject, keep running current config, report error to CC
            └─ valid   → atomically write board.config (temp file + rename)
       → board KEEPS RUNNING the previous config (now "pending reactivation":
         saved config differs from running config; CC shows this state)
3. Operator requests REBOOT (when ready)
       → hard reset (machine.reset())
       → board boots from the saved board.config via the normal activation path
       → reconnects to CC; saved == running again
```

Decoupling save from reboot lets the operator batch several edits, save once, and pick the
moment for the disruptive reboot. Re-activation is a **hard reset** specifically because it is
the *same* path as power-on — there is exactly one activation path to trust, with no risk of
half-deinitialized drivers or lingering peripheral state. The cost is a few seconds of Wi-Fi
reconnect, which is negligible inside the ~15-minute pad window.

## Validation vs Health

These are two different checks and must not be confused.

- **Validation** is about the **integrity of the config file itself**, checked *before* a save
  is persisted and *again* at boot:
  - every `pins`/`buses` pin number is unique (no pin used twice),
  - every component's `bus` reference names a bus that exists,
  - required fields are present and well-typed,
  - an enabled watchdog's `wdt_timeout_ms` is at least **4000** — below that the board boot-loops
    (measured; the default is 5000).
  An invalid config is **never written** (save is rejected) and **never booted** (boot falls
  back to `config_default.py`, flagged degraded, reported to CC). This makes it impossible for
  CC to brick a board with a bad config.

- **Health** is about whether the **physical hardware matches the config** at runtime:
  an enabled component that does not respond on its bus, high temperature, low memory, stalled
  data flow. Health is **reported to CC**; the board does **not** auto-disable anything the
  operator enabled. If a sensor the operator declared is disconnected, that is a **go/no-go
  decision for the operator** — typically "cancel launch on pad XYZ" — not an automatic
  reconfiguration. This is the strict / operator-authority principle in action.
  The one exception is an **unfitted alternative**: entries declared for the same I²C socket
  (`i2c`, same `id` and `addr`) that provide the same data (the VL53L4CX and VL53L1X both on i2c:0
  `0x29`, both `agl`) where another one answers — the soldered part wins and the loser is reported *not
  fitted*, naming the winner, not as a fault, so `verify`/`arm` pass. An SPI entry (its chip-select is
  the socket), one that provides other data (a baro declared at `0x29`) or one whose setup pulses a
  routed `xshut_pin` (both lasers on v0.1, GPIO5: it resets the fitted part -- enable exactly one) is
  never an alternative, and when nothing answers on that socket every entry is a failure and `arm` is
  refused ([`cc-protocol.md`](cc-protocol.md) → *Device verdicts*).

## Storage note

The Main Controller has **no SD card**. Logs and telemetry are streamed over the
`uart_recorder` link to the Recorder module (Luckfox Pico), which owns the only SD storage and
also records video. See [the recorder module](../src/camera/README.md). Any path beginning
`/sd/...` in older parts of `coludo.md` refers to behaviour that has moved to the Recorder.
