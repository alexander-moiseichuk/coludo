# The nose logger in Rust

The TMS-7 nose logger (`src/logger`, MicroPython on an ESP32-C6 SuperMini + SEN0697) is rewritten in Rust. The
operator asked for this on 2026-10-18:

1. Rust.
2. All of the free flash used for recording.
3. Binary records on the device, exported as text. The existing processing tools (`decode.py`, `flight.py`,
   `flight_plots.py`) keep working.
4. Sampling at the highest rate the hardware sustains. Similar records are skipped, and the logger detects what is
   going on.
5. When the activity has stopped, a Wi-Fi beacon comes up, as on the glider: `glider_logger`, channel 9, the highest
   TX power, 1 min on / 1 min off, open. Its page shows the approximate position since the launch, in metres.

The hardware is unchanged: SEN0697 on I2C (SDA GPIO19, SCL GPIO20, INT1 on GPIO18, unused), the plain LED on GPIO15,
the WS2812 on GPIO8, BOOT on GPIO9. `src/logger/README.md` has the wiring and the reasons behind it.

Firmware: `src/avionics/logger` (package `nose_logger`, the flight recorder's target `riscv32imac-esp-espidf`,
ESP-IDF 5.5.5). The logic that needs no hardware lives in `src/avionics/crates/logger` and is tested on the host:
the record codec, the store, the activity and launch rules, the position estimate, the text export and the page.
The host's end is `src/logger/pull.py`. The MicroPython `main.py` stays in the tree until the Rust logger has flown.

## Rates: the highest the hardware sustains

| | choice | why |
|---|---|---|
| BMI323 | **800 Hz**, high-performance mode, +-16 g, +-2000 dps (ACC_CONF 0x703B, GYR_CONF 0x704B) | see below |
| BMP581 | **100 Hz**, pressure OSR x4, into its FIFO (ODR_CONFIG 0xA9); temperature read live once a second | the barometer is slow: 100 Hz is twice the old rate, and x4 keeps its noise |
| I2C | 400 kHz | the C6's fast mode; the SEN0697's pull-ups are not rated for more |

800 Hz is where three limits meet, and above it each one is worse:

- **The bus.** The I2C FIFO burst moves 12 bytes a frame. At 800 Hz that is about 30 % of a 400 kHz bus, barometer
  included. 1600 Hz would be about 55 %, and 3200 Hz does not fit.
- **The stalls.** The C6 has one core. A flash program or erase stops it: 4 KiB erases take 13-45 ms typically, and
  hundreds of ms at the rated worst. The BMI323 FIFO (2 KiB; 146 frames of accel, gyro and the sensor time) covers
  **182 ms at 800 Hz**, and only 91 ms at 1600 Hz. The sensor time in each frame advances the frame index, so a
  frame the FIFO lost still costs its period, and the timeline stays the sensor's.
- **The old format.** A CLG3 record carries a millisecond timestamp. At 800 Hz (1.25 ms) every record still gets a
  timestamp of its own, so the old tools read the data as they are. At 1600 Hz two records would share one.

Space is not the limit. An active frame costs about 10 bytes ([Records](#records)), so the ~2.4 MB partition holds
about 4 minutes of motion at 800 Hz. TMS-7's flight was 80 s from ignition to rest on 2026-10-03.

## Skipping similar records, detecting activity

Every frame from the FIFO is examined, and only frames that say something new are stored:

- **Moving.** Every frame is stored, losslessly (delta-coded). The test is the old logger's, scaled to 800 Hz: the
  accel against the frame 20 ms before (16 frames) moved by more than 0.05 g, any gyro axis is over 5 dps, or the
  pressure is ~2 m off its mark from a second ago.
- **Still.** After 5 s with none of that, one frame a second is stored (the heartbeat). The first frame that moves
  restores the full rate. The **128 frames before it (160 ms)** come out of a RAM ring first, so the onset of a
  motion (the boost's first milliseconds) is never cut.

This is the old logger's rule (1 Hz while still), moved to 800 Hz, with lossless compression added. A pad wait costs
almost nothing, and a flight is recorded whole.

**The launch**: |a| over 3 g held for 0.3 s, confirmed by a **5 m climb within 1 s** of where that 3 g began (the
operator, 2026-10-18; the old logger asked 20 m within 5 s). A hand holds 3 g too, for seconds when it whirls the
logger (3.6 s, 1.8 s and 1.2 s runs in the bench sessions), so the burn's length cannot tell a motor from a hand and
the climb is what makes it a launch: none of the five bench shake sessions passes the rule, TMS-7's 2026-10-03 flight
passes it at ignition. A launch that never climbs 5 m (flown flat) is not detected; it is still recorded, in the
ring, unprotected and without the beacon. **The
landing** has its own test, looser than stillness, as flight.py judges "at rest": |a| within 0.1 g of 1 g, every gyro
axis under 50 dps, the barometer steady within ~2 m, in a rest that began after the launch. TMS-7 rocked on the ground
after touchdown (5-30 dps, the chute tugging it in the wind) and never read still for 10 s; this test finds its rest
from 77.8 s (flight.py: 77.9 s). A chute descent is never at rest: the nose swings, and the descent breaks the band.
**5 s into the rest the beacon comes up** and the strapdown stops; **the flight is complete 10 s into it**, or **3 min**
after the launch, whichever comes first (the operator, 2026-10-18; the old logger's 60 s still and 10 min).

## The store: all the free flash

The partition table (`src/avionics/logger/partitions.csv`) has the app's slot sized to its image, plus margin, and a
`log` data partition from there to the end of the 4 MB flash. The partition is a log of 4 KiB sectors (one NOR erase
unit each), written in order of a sequence number that grows across boots.

- **The sector header** (56 bytes, `crates/logger/src/sector.rs`): magic `CLG5`, layout version, a protected byte
  (outside the CRC, so it can be programmed 0xFF -> 0x00 after the sector is written), the sequence number, the boot,
  the frame period in us, the MCU clock at the boot's frame 0 and at the sector's opening (ms), a **keyframe** (its
  frame index, the six IMU words, the pressure, the temperature), CRC-32. Each sector decodes on its own.
- **Chunks** after the header: a length byte (1-250), the records, then a CRC-32. One chunk is one flash write,
  flushed when it fills or 0.5 s after its first record. A power cut tears at most the last chunk, and a reader
  stops at the first chunk that does not check out.
- **The scan** at boot reads every sector header. A sector is reused only after a read-back proves it all 0xFF; a
  torn header or a torn erase is foreign, and erased first.
- **The ring before a launch.** The eraser keeps a reserve erased ahead of the writer: **64 sectors** (~37 s of
  full-rate motion; at most half the unprotected ones). It erases one sector per 10 ms tick, and only while the logger
  is still, so a flight's boost, coast and ejection run with no erase at all; past them it erases as it goes. Half the
  unprotected space, the first choice, cost the ring half its history (a bench round overwritten, 2026-10-18). Space comes from the oldest unprotected sector. In the rare case the reserve runs out in motion,
  the eraser goes on, one sector per tick, and the FIFO covers the stall.
- **Flights are never erased.** A launch protects its boot from 30 s before the 3 g began. The sector numbers go to
  NVS (`flights`: boot and first protected sequence, as the old `flights.txt`), and every sector opened after the
  launch has its own protected byte set. The protected byte is also programmed into the pre-roll sectors. When the
  next sector could only come from a flight, recording stops ("flash full of flights"), and at power-on it does not
  start.
- `clean confirm` (console) erases the whole partition and the flights, after a read-out: the flights first, then one
  sector at a time with the logger released between them (~28 s), so the sampling loop keeps feeding its watchdog. It
  refuses while the logger records (`err clean: still recording`): `stop` first. On 2026-12-06, after TMS-8A's
  read-out, it took 10.4 s for 576 sectors.

## Records

A chunk holds tagged, delta-coded records. Each value is a zigzag LEB128 varint against the sector's last value of
the same kind, starting from the keyframe.

| tag | record |
|---|---|
| `0x00`-`0x7F` | an IMU frame, `tag + 1` frames after the last one stored (1 = the next frame), then six varints: ax ay az gx gy gz |
| `0x80` | an IMU frame after a longer gap: a varint gap, then the six varints |
| `0x81` | the pressure from the next IMU frame on: one varint |
| `0x82` | the temperature from the next IMU frame on: one varint |
| `0x83` | an event: a varint code (1 launch, 2 flight complete, 3 stopped by BOOT, 4 flash full of flights, 5 stopped by the console), then a varint frame index |

At rest a frame is about 8 bytes, and in the boost about 14. Time is the sensor's clock: frame `n` of a boot is
`n x 1250 us` after its first frame. No MCU jitter enters the timeline. The headers carry the MCU's clock as a
cross-check, as the old segments did.

## Text export, the old format

The console (`export`) prints a boot's sectors as text. Each sector is one segment, in the old CLG3 terms:

```
segment <boot> <segment> <period_us> <mcu_ms>
<ms>;<ax>;<ay>;<az>;<gx>;<gy>;<gz>;<pressure>;<temperature>
...
event <name> <ms>
end <count> <crc32>
```

Each row is one old 24-byte record, `<I6hii`, in decimal: the millisecond timestamp, the raw IMU counts, and the raw
BMP581 pressure (x64 Pa) and temperature (x65536 C). The CRC-32 covers the rows, `\n` included. `pull.py` asks for
every segment, asks again for one whose CRC fails (the console's text is not byte-exact over a hub), and writes
`bBBBBB_sSSSS.bin` CLG3 files. It joins consecutive segments into files of up to 12,000 records (~15 s at full
rate). `decode.py`, `flight.py` and `flight_plots.py` then read them as before. Their only change: the continuity check
allows joins of up to the 1 s heartbeat at any period, and the median windows are in seconds rather than samples
(the same at 50 Hz).

## The beacon and its page

5 s into the rest after a launch (the landing's test, above) the beacon comes up: SSID **`glider_logger`**, open, **channel 9**,
the highest TX power (IDF's 84 quarter-dBm, clamped to the C6's maximum). It stays on the air for its first 5 minutes,
then cycles 60 s on, 60 s silent, and it stays on while a phone is connected. When the flight is complete (10 s
still) recording stops; the beacon goes on. The operator's bench test (2026-10-18) is why it does not wait for the
complete minute: raised only then, and at once on a 60/60 cycle, it took minutes to find. It uses the glider's portal (`crates/beacon` `esp`): 192.168.4.1, every
DNS name answered, every path redirected. A software reset keeps it (a panic, a watchdog, the USB reset of a read-out): NVS records "stopped after a
flight", and such a boot goes straight back to the beacon and records nothing until BOOT. **Cycling the power switch
records again**, the completed flight protected, so the next glider's flight is recorded (the operator, 2026-10-18;
the old logger did the same with its RTC flag). The boot's reset reason tells the two apart: power-on, brownout and
power glitch record, every other reason beacons.

**The position since the launch, in metres.** The IMU sees the flight only until its attitude is lost, and the
estimate says so:

- On the pad (still), the gravity vector and the gyro bias are averaged.
- From the first moving frame, a strapdown runs on board, as `flight.py` runs it on the host. The gyro attitude is
  levelled on the pad's gravity, the bias is removed, and the accelerometer is integrated in that frame, with
  trapezoids. A motion that ends without a launch is dropped.
- It stops at the ejection: a shock over 3 g at least 1 s after burnout, or the gyro at its +-2000 dps rail. Past
  that the nose tumbles beyond the gyro's range. On 2026-10-03 the host's strapdown put the ejection 166 m downrange.
- **The drift under the chute is not measured.** An IMU cannot see the wind. The page says so, and gives the descent
  time, so "about wind x descent time, downwind of that point" can be worked out.

The page shows:
- the ejection point: metres up, metres along the logger's own +x and +y as they lay on the pad (horizontal
  projections), and the distance;
- the barometric apogee;
- the descent: time and mean rate;
- the time since landing, and the rest elevation against the pad.

The SEN0697's BMM350 could add north, but it needs a calibration turn. That is left for later. Until then, marking
the logger's +x on the airframe gives the direction.

## Lifecycle, LEDs, console

| state | starts on | plain LED (GPIO15) | WS2812 (GPIO8) |
|---|---|---|---|
| recording | power-on | 3 long flashes, then a 0.5 s heartbeat | green blink |
| in flight | the launch | heartbeat | red blink |
| stopped | flight complete, BOOT, flash full of flights, `stop` | 3 short flashes, then solid | yellow; blue blink while the beacon is on air |

- **BOOT** stops recording, and BOOT while stopped starts recording again under a new boot number. Every press waits
  for the release: GPIO9 is the boot strap.
- **The task watchdog** watches the sampling loop (5 s). A reboot records under a new boot and keeps every protected
  sector.
- **The console** runs on the USB Serial/JTAG, in its own thread below the sampler. Every reply starts with an empty
  line (the 64-byte FIFO trap, `src/avionics/recorder/src/console.rs`). Commands:
  - `status`
  - `list`: one line per stored boot
  - `export [<boot> [<segment>]]`
  - `clean confirm`
  - `stop`, `start`
  - `beacon on|off`
  - `position`
  - `launch` and `land`, for bench tests of the flight path without a rocket: `launch` protects as a launch would,
    and `land` completes the flight.

## Tests

- **Host** (`cargo test -p logger` on cheeta):
  - the codec round trip;
  - the store over flash_ring's `MemoryFlash`, with a power cut at every program and erase: every committed chunk
    reads back, and nothing protected is erased;
  - the eraser's order, and "full of flights";
  - stillness and the 160 ms pre-roll;
  - the launch rule, positive (a synthetic boost) and negative (a 3 g shake with no climb, a knock);
  - flight complete;
  - the export's text and CRC;
  - the page.
- **The real flight:** the 2026-10-03 TMS-7 segments (`launches/20261003/TMS-7/logger`) replayed through the
  detector and the estimator. The launch must confirm near +0.7 s, the ejection near 8.5 s, and the ejection point
  must land near the host strapdown's 166 m downrange.
- **Host tool:** `src/logger/test_pull.py` checks export text -> CLG3 -> `decode.records()`, and that a CRC mismatch
  is refused.
- **Board:**
  - bring-up (identities, the measured frame rate);
  - sampling through a burst of erases with no lost frame (the frame counter's continuity);
  - a shake for the still and active transitions;
  - `pull.py` -> `decode.py` reading LOSSLESS;
  - `launch` + `land` -> stopped, the beacon on air, the page served;
  - a reset at the beacon comes back to the beacon;
  - BOOT restarts recording.
