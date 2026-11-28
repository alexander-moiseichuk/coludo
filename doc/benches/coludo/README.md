# coludo_bench: one suite for every board

The same benchmark on every board we fly or might fly, so boards rank on the same code, and a change to the flight code
shows up in every board's numbers. It starts from the per-question benches of
[avionics-20261005](../avionics-20261005/README.md) and goes further: the coludo code itself is linked from the current
sources (the databoard, the PID, the mixer, the attitude filter, the whole control tick, the recorder's and the ring's
framing, the CC protocol), not ported, so each rebuild measures the code as it stands.

## Two stages

A run boots into the **probe** (stage 1): what the hardware really is, each item pass or fail. That covers the
instruction set by executing each extension by its raw encoding (on the ESP32s a trap reboots into the next probe, and
the results survive in RTC memory), the identity registers, the RAM, the PSRAM, the flash and the thermometer. Then it
runs the **performance** (stage 2) with the code built as the variant says (`meta;target_features`). Each board's first
build is conservative (the v1.3 P4's codegen on the P4s, the C6's on the C5 and the C6s), the probe says what more its
silicon runs, and a tuned variant builds with it. For example, the v3.2 P4 passes Zba/Zbb/Zbs/Zbc and `p4-v3-zb`
compiles them in. The S3's Xtensa cores leave nothing to add there: the probe runs one instruction of each option its
core-isa.h lists, and PIE, and the Rust target already builds every one in (though Espressif's LLVM emits no
zero-overhead `loop`: [gcc](gcc/README.md)). So its stage 2 tunes the caches and where the code runs instead
(`s3-cache`, `s3-xip`).

| group | what | where |
|---|---|---|
| probe | ISA extensions (RISC-V by trap, Xtensa options and PIE by trap, Arm by ID registers), chip and revision, RAM, PSRAM, flash, cycle counter, thermometer | runner |
| meta | variant, commit, compiler, target features, IDF, clocks (configured, measured) | runner |
| cpu | i32/i64/f32/f64 latency, integer and f32 throughput (16 chains), libm and native sqrt/sin/atan2, CRC-32 | core |
| memory | read (a volatile load a word, nothing else; Xtensa's compilers put a `memw` before each) and write (eight words a pass) and copy from 4 KB to 16 MB, and dependent-load latency (an address chase, one load a hop), on each RAM (internal SRAM, PSRAM) | core over runner buffers |
| codec | recorder row + CRC wrapper, flash-ring chunk + block header, CC reply and parse (the no_std crates) | core |
| flight | config parse and topology, databoard push/read, PID, mixer, attitude step, sim-link frames, the whole control tick in each stage, the ticks with a fresh frame and those between apart (needs std) | core |
| storage | flash erase (programmed 64 KB and 4 KB blocks, blank 4 KB), 256 B program, sustained rate, the ring's 40-200 B appends, reads | runner |
| timing | interrupt-to-task wake, a 1 kHz timer loop's lateness (each ISR against a least-squares grid of them all, in cycles); on the ESP32s the control tick inside the flight's own pacing at 100 and 400 Hz (wake, then work and ISR-to-done apart for the steps with a frame and those between, missed), task switches (notify round trips), yield, atomics, locks | runner |

Latencies come as p50 / p99 / p99.9 / max / mean (µs); costs are the best of five runs, loop and call included.

**One core.** Every figure is one core's, but for the storage figures of the dual-core ESP-IDF runs with their code in
the flash (`s3`, `s3-cache`, `s31`) and the round trips across cores (the last two items): each frame is taken as one
core's work, so boards with one core and with two compare alike, and what a second core could add stays headroom,
which a generic stack cannot count on (the operator, 2026-11-16).
- The cpu, memory, codec and flight groups, the storage cases and the rest of the timing group (yield, atomics, mutex,
  clock reads, and the same-core round trip against an echo task on core 0) run in ESP-IDF's main task on core 0 (on
  the RP2350B, bare metal on core 0).
- The timer-paced loops, the control tick's among them, run one at a time, each in a thread of its own that arms its
  timer there, so the timer's interrupt and the woken thread share a core: core 1 of the dual-core P4, S3 and S31,
  where the P4's flight runs its control, and the only high-performance core of the C5 and the C6 (the RP2350B's timer
  loop: core 0). No run starts a chip's low-power core.
- CoreMark and the GCC kernels run in one thread on core 0.
- Meanwhile a dual-core chip's other core idles, and no board runs Wi-Fi. One exception: with the code in the flash
  (`s3`, `s3-cache`, `s31`), ESP-IDF parks the other core for each flash erase, program or read, so those runs'
  storage figures include it: their 256 B program and ring append take 27-30 us longer than with the code in the PSRAM.
- Two cases run work on both cores, the round trips across them (`notify_round_trip_cross_core` on the dual-core
  ESP32s, `fifo_round_trip_cross_core` on the RP2350B). They are latencies, scored only where the P4 has the same case:
  the notify round trip counts in the dual-core ESP32s' timing scores (31 metrics, the C5's and the C6's 29); the FIFO
  round trip has none on the P4, so it is reported, not scored.

## Running a board

| platform | build | flash and collect |
|---|---|---|
| ESP32-P4, ESP32-C5, ESP32-C6, ESP32-S3, ESP32-S31 (ESP-IDF) | `src/avionics/bench/build.sh <variant>` (small incremental builds, on panda), `bench/possu.sh <variant>` (a variant's first build and the massive ones, on possu, into `target/possu-bench-<variant>`); the S31's build on possu only, which holds its ESP-IDF master tree (`bench_s31`, below), and the S3's, which holds Espressif's Xtensa toolchain (`esp`) | `PORT=<by-id> bench/flash.sh <variant> <elf>` (a board on another partition table is refused with that table shown: `OVERWRITE=yes` once you have looked), then `tools/coludo_bench.py collect <port> doc/benches/coludo/<chip>_<vendor> --board <name>` |
| the kernels in C with GCC, and CoreMark (ESP-IDF) | `src/avionics/bench_gcc/possu.sh <esp32s3|esp32p4|esp32c5>` (on possu: ESP-IDF v5.5.5 and each chip's GCC) | `PORT=<by-id> bench/flash.sh <the Rust variant it mirrors: s3, p4-v1, c5> <elf>`, then `collect` into `doc/benches/coludo/gcc/<chip>_<vendor>`: [gcc](gcc/README.md) |
| RP2350 (no_std) | `cd src/avionics/bench_rp2350 && CARGO_TARGET_DIR=../target/bench-rp2350 cargo build --release`; the tuned build, `rp2350b-dcp`: `CARGO_TARGET_DIR=../target/bench-rp2350-dcp cargo build --release --features dcp-fast-f64` | `bench_rp2350/flash.sh [<elf>]` (the first build's ELF unless given; UF2 onto the BOOTSEL drive; hold BOOT at the first plug-in), then `collect` as above. The flash cases erase their scratch (2 MB in) only when it reads blank or holds the bench's own pattern: `COLUDO_BENCH_FLASH_OVERWRITE=1` builds one that erases whatever is there |

The variants live in `src/avionics/bench/variants/`: `p4-v1` (WaveShare v1.3, the flight configuration, the flight
partition table: nvs, cfg and the ring stay as they are, `ota_1` is the scratch region), `p4-v3` and `p4-v3-zb` (silicon
v3.x, 400 MHz), `c6`, `c6-16mb`, `c5` and `c5-zcb` (the Seeed XIAO ESP32-C5), `s31`, `s31-xip` and `s31-xip-zb` (the
WaveShare's ESP32-S31-Zero: code from the flash, from the PSRAM, and from the PSRAM with the probe's extensions), `s3`,
`s3-cache` and `s3-xip` (an ESP32-S3: ESP-IDF's default caches, its largest, and the largest with the code from the
PSRAM). A new board kind is one `.env` and one `.defaults` file (chip, revision, flash size and table, console). A chip
the crates.io releases do not know yet takes more: the S31, a preview target of ESP-IDF master alone in 2026-11, builds
the runner's sources from `src/avionics/bench_s31`, a workspace of its own with esp-idf-sys patched for the chip and
the five esp-idf-hal items the runner uses written over ESP-IDF, against the ESP-IDF tree its `.env` names (`idf`). A
chip Rust's own LLVM cannot target takes the toolchain that can: the S3's Xtensa cores build with Espressif's `esp`
(espup's rustc with the Xtensa backend, and its libclang for the bindings), which its `.env` names (`toolchain`). PSRAM
is found at run time and capped by `COLUDO_BENCH_PSRAM_MB` when set.

A board's folder (`<chip>_<vendor>`) keeps every run: `<date>T<hhmmss>_<commit>_<variant>.csv`
(`group;name;value;unit`) and the console log beside it, with its own README generated from the newest run
(`tools/coludo_bench.py report <folder>`). A run carries its suite (`meta;suite`, `SUITE_VERSION` in the core crate): a
changed case bumps it, and the cross-check takes each board's newest run of the highest suite among the reference's
runs, naming the boards not yet run on it. The binaries stay in the build tree: rebuild at a run's commit to
reproduce it. After a run, a flight board gets its flight firmware back (`firmware/flash.sh`).

## The ESP32-C5 against the ESP32-C6

The two small RISC-V chips side by side on suite 3 (2026-11-08): the C6 (`esp32c6_WaveShare_4MB`, 160 MHz, unit
DC:1E:D5:96:46:AC as in suite 1; suite 2's run was the spare 3C:84) and the C5 (`esp32c5_Seeed_XIAO`, 240 MHz), the
C5 once with the C6's code (`c5`) and once with the Zcb it adds (`c5-zcb`). "Faster" is how many times the C6's speed
(the geometric mean of the group's scored metrics; copies, the 1 kHz lateness, `_native` cases and p99 and worse are
shown, not scored); "per clock" divides the C5's 1.5x clock out.

| group (metrics) | `c5` faster | per clock | `c5-zcb` faster | per clock |
|---|---:|---:|---:|---:|
| cpu (18) | 1.58x | 1.06x | 1.58x | 1.06x |
| memory, internal SRAM (5) | 1.62x | 1.08x | 1.62x | 1.08x |
| codec (9) | 1.49x | 0.99x | 1.50x | 1.00x |
| flight (32) | 1.34x | 0.89x | 1.45x | 0.97x |
| timing (29) | 1.53x | 1.02x | 1.51x | 1.00x |
| storage (13), the XIAO's flash part | 0.63x | -- | 0.65x | -- |

| metric | C6 | `c5` | `c5-zcb` |
|---|---:|---:|---:|
| clock | 160 MHz | 240 MHz | 240 MHz |
| instructions against the P4 v1.3 | -F -Zcb -Zcmp | -F | -F |
| f32 add, f64 divide (software) | 365, 2041 ns | 226, 1094 ns | 226, 1093 ns |
| SRAM read, write (64 KB); dependent load | 508, 508 MB/s; 18.9 ns | 764, 764 MB/s; 8.7 ns | 764, 764 MB/s; 8.7 ns |
| attitude filter step | 176 us | 123 us | 123 us |
| control tick, GLIDING mean: with a frame, between | 525, 67 us | 411, 57 us | 361, 57 us |
| control tick with a frame, the worst stage's p99 | 698 us | 539 us | 492 us |
| 400 Hz loop with a frame: ISR-to-done p50, p99, missed | 713, 893 us, 0 | 542, 668 us, 0 | 456, 596 us, 0 |
| timer ISR to task, notify round trip | 4.33, 14.3 us | 2.86, 8.7 us | 2.74, 8.7 us |
| internal heap: total, lowest | 464, 144 KB | 358, 39 KB | 358, 39 KB |
| PSRAM beyond the cache: read, write | none | 25, 13.8 MB/s | 25, 13.8 MB/s |
| portable score (the P4 v1.3 = 100) | 38 | 54 | 55 |

- Per clock the C5 core matches the C6 in integer and codec work (0.95-1.02x per clock in integer, 0.99-1.00x over
  the codec), so those scale by the 1.5x clock, and software float gains more (1.06x per clock over the cpu group,
  1.20-1.25x in f32 divide, f64 add and f64 divide; suite 1 timed the divides with an add on the chain).
- SRAM read and write match per clock too (read equals write, 3.2 bytes a cycle on both), but a dependent load takes
  2.1 cycles on the C5 against 3.0 on the C6 (1.44x per clock), so the SRAM group is 1.08x per clock. Suite 1's
  1.00x, the C5 matching the C6 in SRAM, came from its cases, not the chips: 4 cycles a word to read or write and 7.1
  a hop on its index chase, on both.
- The whole control tick follows the build more than the core. With Zcb its steps with a frame run 1.46-1.71x the
  C6's (means), as its parts do (1.41-1.80x), and the flight group is 0.97x per clock; with the C6's code 1.04-1.37x,
  0.89x per clock. Zcb leaves every kernel, the SRAM and the codec at 1.00x of `c5` and the steps between at
  0.85-1.01x, so the tick looks bound by fetching its code from the flash (80 MHz DIO on both) through the cache, and
  where the code lands likely counts for more than the instructions themselves.
- Both hold the 400 Hz loop with nothing missed, the C5 done at 24-27% of the period (ISR-to-done p99 with a frame),
  the C6 at 36%. The C5's tight spot is its 105 KB less SRAM: 39 KB left at the lowest with the TMS-8 config loaded
  (the C6's 144 KB), before any Wi-Fi.
- The storage row is the XIAO's flash part (JEDEC 0x852017: 64 KB erases and programs at about half the C6's speed,
  4 KB erases at 0.29x), not the C5.

## The ESP32-S3 against the ESP32-C5: Xtensa LX7 against RISC-V

One core against one at the same 240 MHz (every figure is one core's; the S3's other core idles), running the same
code on the same ESP-IDF (v5.5.5), both with DIO flash at 80 MHz, so each ratio is per clock as it stands:
- the S3 (`esp32s3_HW678`, 2026-11-16): Cadence's Xtensa LX7 as Espressif configures it, with a single-precision FPU.
  Its best build is `s3-xip`, made with espup's `esp` toolchain (rustc 1.95 on Espressif's LLVM 21 fork);
- the C5 (`esp32c5_Seeed_XIAO`, 2026-11-08): Espressif's own RISC-V core (the P4's core ids, without the F extension).
  Its run is `c5-zcb`, made with upstream Rust (nightly-2026-10-05: rustc 1.101 on LLVM 23).

"Faster" is the geometric mean of the group's scored metrics, as in the tables above.

| work (metrics) | S3 faster, per clock |
|---|---:|
| integer: i32, i64, CRC-32 (6) | 0.61x |
| f32: hardware on the S3, software on the C5 (7) | 3.17x |
| f64: software on both (5) | 0.81x |
| cpu, the whole group (18) | 1.25x |
| memory, internal SRAM (5) | 0.69x |
| psram: octal at 80 MHz against quad at 80 MHz (11) | 3.27x |
| codec: framing, CRC, parsing (9) | 0.85x |
| flight: coludo's code, float-heavy (32) | 2.41x |
| timing, the whole group (29) | 1.47x |
| of it, the RTOS: timer wake, notify, yield, mutex, atomic (5) | 0.44x |
| storage (13), the boards' flash parts | 2.10x |

| metric | C5 (`c5-zcb`) | S3 (`s3-xip`) |
|---|---:|---:|
| i32 add/xor/shift; multiply-add | 227; 227 MOPS | 155; 153 MOPS |
| i32 divide; i64 multiply | 80; 88 ns | 101; 151 ns |
| f32 add; divide | 226; 593 ns (software) | 54; 268 ns |
| f64 divide (software on both) | 1093 ns | 2387 ns |
| SRAM read, write (64 KB) | 764, 764 MB/s | 381, 636 MB/s |
| PSRAM beyond the cache: read, write; dependent load | 25, 13.8 MB/s; 1259 ns | 86, 49 MB/s; 716 ns |
| PID step; attitude filter step | 3.10; 123 us | 0.48; 20.9 us |
| control tick, GLIDING mean: with a frame, between | 361, 57 us | 80, 21 us |
| 400 Hz loop with a frame: ISR-to-done p99 | 596 us | 130 us |
| timer ISR to task; notify round trip; yield | 2.74; 8.7; 3.5 us | 6.70; 20.7; 6.9 us |
| std Mutex lock and unlock; atomic add | 1.49 us; 46 ns | 4.33 us; 88 ns |
| internal heap: total, lowest with the TMS-8 config | 358, 39 KB | 373, 51 KB |
| portable score (the P4 v1.3 = 100) | 55 | 49 |
| spare over coludo's 200 Hz floor, one core | 4.1x | 18.6x |

- **Integer work favours the RISC-V core.** Per clock the LX7 does, under Rust:
  - 0.61x the C5's integer work and 0.85x of its codec;
  - the SRAM read kernel at half its rate, 1.6 bytes a cycle against 3.2: its loads are volatile, and Xtensa's
    compilers put a `memw` before each. A 64 KB `memcpy` runs alike (1.02x);
  - the f64 divide, in software on both, at 0.46x.

  Xtensa's windowed ABI shows 16 of its address registers at a time, against RISC-V's 31, and the 16-lane integer
  kernels run short of them (under GCC too, below).
- **So does the RTOS, at 0.44x over five metrics.** A timer interrupt wakes its task in 6.7 us against 2.7, a notify
  round trip takes 20.7 us against 8.7, and a mutex 4.3 us against 1.5. An Xtensa task switch spills the register
  windows, and the FPU's and PIE's state is saved lazily, per task.
- **Float work favours the S3 by far.** Its FPU (16 registers; the P4's has 32, the C5 has none) makes:
  - the f32 kernels 3.2x the C5's;
  - coludo's flight code 2.4x (the attitude filter step 5.9x, the PID step 6.5x);
  - the whole control tick 4.5x (80 against 361 us). That ratio includes where the code runs: the S3's from its
    PSRAM on its largest caches, the C5's from its flash. The kernels above sit in the caches on both.

  Paced on one core (the S3's other core idle), the S3 holds 18.6x spare over the 200 Hz floor, the C5 4.1x. The
  S3's octal PSRAM reads 3.4x the C5's quad.
- **Part of the integer gap is the silicon, part the compilers.** The same kernels were built in C with GCC 14.2 on the
  S3 and on the P4 v1.3, whose core the C5 runs ([gcc](gcc/README.md), 2026-11-16).
  - CoreMark, one thread under GCC on each chip, puts the S3 at 2.53/MHz against the P4's 3.02: 0.84x.
  - The integer kernels run 0.60x the P4 per clock under Rust and 0.75x under GCC. With each chip's faster compiler per
    kernel they run 0.91x, leaving out the 64-bit divide by a constant, which LLVM inlines on RISC-V and both
    compilers leave to the ROM on Xtensa.
  - On the S3 the compilers trade kernels. GCC runs Xtensa's zero-overhead `loop` where Espressif's LLVM counts and
    branches (the CRC-32 1.63x), and schedules the 16-lane f32 multiply-add 2.07x faster, where LLVM runs 14 of the
    16 lanes through one temporary register; on the 16-lane integer kernels GCC spills more and runs 0.57-0.60x. The f32
    kernels run 0.68x the P4 per clock under GCC, 0.50x under Rust.
  - The C5's own GCC run is pending; its Rust integer kernels match the P4's per clock to 0.2%, but for the 32-bit
    divide (one cycle more): 0.99x over the six.
- **So the choice follows the firmware.** Integer-heavy and RTOS-heavy code (protocols, parsing, many tasks) gets more
  per clock from Espressif's RISC-V core, even without an FPU. Float-heavy code like coludo's control loop gets more
  from the S3's LX7 with its FPU on its largest caches (18.6x from the PSRAM, 9.4x from the flash; on ESP-IDF's
  defaults 1.9x, under the C5's 4.1x), and most from a RISC-V core with an FPU: the P4's, at 33x spare on one core.

## Choosing a CPU for coludo

**Rate floor:** a board must hold the control loop at **200 Hz (5 ms)** at least, twice the flight's 100 Hz tick (the
operator, 2026-11-08). It passes when no period is missed, the p99 from the timer interrupt to the end of the step is
within half of 5 ms (the other half is for what the bench does not run: the sensors' bus time, the recorder, the link)
and no step takes longer than 5 ms. A step costs the same at every rate (each board's p99 at 100 and 400 Hz agree within
a few percent), so the verdict follows from the paced runs; the max rate is the rate whose half period that p99 would
just fill, and the margin, that rate over 200 Hz: the spare. The generated table under the cross-check applies the same
rule to each board's newest run; this one is suite 3, 2026-11-08, the S31's rows 2026-11-14, the S3's 2026-11-16.

**Memory floor:** at least 8 MB of PSRAM and 8 MB of flash, so the data fits and the logging runs (the operator,
2026-11-16). The two C6 boards miss it (no PSRAM, and the WaveShare one has 4 MB of flash), as does WaveShare's
ESP32-C5-Pico (no PSRAM, 4 MB of flash); the other boards here meet it.

**Every measured figure in this section is one core's** (the operator, 2026-11-16): each frame is taken as one core's
work, so the boards compare alike, and multithreading stays headroom that a generic stack cannot count on.
- The step runs in one thread: on core 1 of the dual-core P4s, S3 and S31 (the P4's flight control core), their core 0
  idle, and on the only high-performance core of the C5 and the C6. The RP2350B's estimate comes from its core 0's
  kernels. The half of 5 ms kept for the rest is on that same core.
- The step as built is one thread, so a second core neither shortens it nor multiplies the spare: the P4s' 33-34x is
  one core's, and two cores do not double it.
- What a second core can add is not counted: the rest of the stack moved off the control core (the P4's flight
  firmware runs the control tick and the I2C buses on core 1; the recorder, the logging, the GNSS, the link and the
  video on core 0), or a frame's work split over threads.
- Nor does the bench load what the two cores share: the flash, the PSRAM, the internal SRAM and caches (all of the
  S3's; the P4's and the S31's data caches, and the P4's L2; the RP2350B's XIP cache).
- A flash erase, program or read stops code that runs from the flash, as long as it lasts. With the code in the flash
  (`s3`, `s3-cache`, `s31`), ESP-IDF parks the other core for each call: 20-21 ms for a 4 KB erase on the S3's part,
  139-141 ms for 64 KB, so a recorder writing the flash from core 0 still stalls a control loop on core 1. With the
  code in the PSRAM (`s3-xip`, `s31-xip`, `s31-xip-zb`, the P4s), a lock stands in and the other core runs on. The
  RP2350B runs its code from the flash: the bench erased and programmed it before starting core 1, and a second core
  would have to be held off the flash the same way (72-74 ms for a 64 KB erase). On the one-core C5 and C6, whose code
  runs from the flash in every run, each call stops the control loop's own core (55 ms for a 4 KB erase on the XIAO's
  part, 163 ms for 64 KB).

| board | step p99 (with a frame) | of 5 ms | max rate | spare over 200 Hz, one core | verdict |
|---|---:|---:|---:|---:|---|
| P4 v3.2, 400 MHz, FPU | 73 us | 1% | 6,865 Hz | 34x | pass (measured) |
| P4 v1.3, 360 MHz, FPU | 76 us | 2% | 6,543 Hz | 33x | pass (measured) |
| S31, 320 MHz, FPU (code from the PSRAM, `s31-xip-zb`) | 128 us | 3% | 3,900 Hz | 19.5x | pass (measured) |
| S31, 320 MHz, FPU (code from the DIO flash, `s31`) | 334 us | 7% | 1,498 Hz | 7.5x | pass (measured) |
| S3, 240 MHz, FPU (code from the PSRAM, the largest caches, `s3-xip`) | 135 us | 3% | 3,716 Hz | 18.6x | pass (measured) |
| S3, 240 MHz, FPU (code from the DIO flash, the largest caches, `s3-cache`) | 266 us | 5% | 1,880 Hz | 9.4x | pass (measured) |
| S3, 240 MHz, FPU (code from the DIO flash, ESP-IDF's caches, `s3`) | 1,311 us | 26% | 381 Hz | 1.9x | pass (measured) |
| C5, 240 MHz, no FPU | 605 us | 12% | 827 Hz | 4.1x | pass (measured) |
| C6, 160 MHz, no FPU (both boards) | 893-902 us | 18% | 555-560 Hz | 2.8x | pass (measured); misses the memory floor |
| RP2350B, 150 MHz, single-precision FPU | ~140-155 us | ~3% | ~3,300 Hz | ~16x | pass (estimated) |

- **The RP2350B is estimated, not measured**: its runner is bare metal, and the flight code needs std. Across the
  five ESP32s of 2026-11-08 (the P4s, the C5, the C6s) the step's p99 follows their float and integer kernels closely
  (a two-term fit lands within 6% of each), and against the P4 v1.3 the RP2350B is 1.84x slower in the f32 kernels and
  1.8-2.0x in the codec's integer work: both halves of the mix about alike, so its step is about 1.9x the P4's 76 us
  whatever the mix, ~140-155 us (the fit: 141-147 us, 137-155 leaving any one board out). What the kernels cannot see
  is code fetch: they live in the cache, the whole tick may not fit the RP2350's 16 KB XIP cache (the C5's tick is
  fetch-bound: a code layout moved it 1.2-1.6x). At three times the estimate (~450 us, 9% of 5 ms) it still passes,
  with ~5.5x spare; at ten times, what the S3's tick lost to code fetch through a 16 KB instruction cache from its DIO
  flash (`s3` against `s3-xip`), ~1.4-1.6 ms, it would pass with ~1.6-1.8x. Its loop wakes in 0.31 us from the timer
  interrupt, bare metal.
- **The CPU is not what limits a cheaper board at 200 Hz.** Every chip measured clears the 200 Hz floor: the slowest
  chip, the C6 (160 MHz, every float in software), with 2.8x spare, and the least spare is the S3's 1.9x on ESP-IDF's
  default caches with its code in the flash (`s3`). What runs out first elsewhere: internal RAM (the C5 keeps 39 KB at
  the lowest with the TMS-8 config, before Wi-Fi), the sensors' bus time (not in the bench), the recorder's flash
  write rate (the XIAO's part programs at half the WaveShare C6's rate), and the USB path (the second SpotPear stayed
  silent behind a hub). The float hardware, the caches and where the code runs set the spare: the C5 and C6 pay a
  software call for every f32 operation, and the same FPU holds the S3 at 1.9x with its code in the flash on ESP-IDF's
  caches, 9.4x on its largest caches and 18.6x from the PSRAM on them.
- **For the fleet**, the P4 v1.3 and v3.2 keep 33-34x spare on one core, with the FPU, the PSRAM and the camera. For
  a defeatured coludo, the S3 (18.6x with its code in the PSRAM, an FPU), the C5 (4.1x, PSRAM, the least SRAM), the
  C6 (2.8x, no PSRAM, more SRAM) and the RP2350B (~16x estimated on one of its two cores, a hardware FPU, bare metal)
  all clear the 200 Hz floor, the C6 not the memory floor; a new board is measured with the bench, and the generated
  table gives its verdict and its spare.
- **The S31 (2026-11-14, a preview chip on ESP-IDF master)** computes as the P4 does per clock (the v3.2's instruction
  set; portable score 99 at 320 MHz) and keeps 19.5x spare on one core with its code in the PSRAM, 7.5x from its DIO
  flash: with no L2 cache behind its 16 KB instruction cache, where the code runs decides its tick
  ([esp32s31_WaveShare_Zero](esp32s31_WaveShare_Zero/README.md)). The operator's view (2026-11-14): a cost-saving
  option, which with 32 MB of PSRAM and 32 MB of flash would match the fleet's P4. coludo needs 30+ pins, the camera and
  an SD slot: the S31-Zero is the compact board, and the S31 boards on the market so far are large ones with Ethernet.
  Its Rust support has gaps, no ESP-IDF crate knowing the chip yet (its README lists them).
- **The S3 (2026-11-16)** was measured on an unbranded YD-ESP32-S3-WROOM-1-N16R8 marked HW678, at about a third of
  the P4-WIFI6's price. Against the C5 at the same clock, see
  [the LX7 against RISC-V](#the-esp32-s3-against-the-esp32-c5-xtensa-lx7-against-risc-v). This unit is the dearer
  version with an IPEX antenna connector, $8.69 under the P4-WIFI6 ($8.51 in the 11.11 sale; the operator;
  [esp32s3_HW678](esp32s3_HW678/README.md)).
  - **Portable score 49**: seventh, between the C5 (55) and the C6s (38). Its Xtensa LX7 runs 0.66x the P4 per clock in
    the cpu group under Rust, and 0.84x per MHz in CoreMark under GCC.
  - **Where the code runs decides its spare.** From the PSRAM on the largest caches (`s3-xip`) it holds **18.6x spare**
    on one core, the S31's class; the code and read-only data take 0.9 MB of the 8 MB PSRAM (the largest free block
    7.0 MB, 7.9 with the code in the flash). From the DIO flash it holds 9.4x on the largest caches, and 1.9x on
    ESP-IDF's defaults, where the tick runs about 25x the P4's while its parts run 2.2-2.5x.
  - **The toolchain matters on this core, less than the caches and where the code runs.** These are Rust's figures,
    from espup's `esp` (Espressif's LLVM fork). On the same S3, ESP-IDF's GCC runs some kernels faster and some
    slower ([gcc](gcc/README.md)): the CRC-32, the recorder's own checksum, 1.63x with Xtensa's zero-overhead loop;
    the 16-lane f32 multiply-add 2.07x; the 16-lane integer kernels 0.57-0.60x. Rust's library costs too: its `sqrtf`
    here is compiler-builtins' software root, 0.66x newlib's on the FPU, and coludo's attitude step calls it. coludo's
    own code has been built only in Rust, so a C stack's gain on it is not measured.
  - The larger caches take 48 KB of SRAM: the heap's low-water mark with the TMS-8 config is 51 KB, before Wi-Fi.
  - It has 44 header pins, more than coludo's 30, but no camera connector or SD slot (the S3's DVP camera interface
    would take header pins). std on ESP-IDF works as on the other ESP32s, with Espressif's Xtensa toolchain (`esp`).
- **The operator's view (2026-11-16):** the C5 can fly coludo's control without the camera. It holds 4.1x spare and
  has PSRAM for the logging. The C6 could in theory too, but with no PSRAM the logging is cut off, which is not nice.
  WaveShare's C5 boards are nice, but they cost little less than the P4: the top kit is $3.00 under the P4-WIFI6
  (below), which brings the camera, the SD slot and 8x the spare, core for core.
- **The operator's view on the S3 (2026-11-16):** this unbranded S3 board could be an effective substitute for the C5,
  at about half the price and with an FPU. The board has the C5 N16R8 kit's 8 MB of PSRAM and 16 MB of flash and costs
  $4.69 less. The bench's figures behind the view: 18.6x spare on one core with the code in the PSRAM (`s3-xip`, whose
  code and read-only data take 0.9 MB of it; from the flash 9.4x on the largest caches, 1.9x on ESP-IDF's defaults)
  against the C5's 4.1x; more internal RAM at the lowest with the TMS-8 config, 51-52 KB on the largest caches (100 KB
  on ESP-IDF's defaults) against the C5's 39 KB; and an octal PSRAM that reads 3.4x the C5's quad on the largest caches
  (2.4x on ESP-IDF's defaults). Against that, per clock, integer work at 0.61x the C5's and the RTOS at 0.44x, no 5 GHz
  band (no gain for a glider, below), and no maker's name: the board is likely a copy
  ([esp32s3_HW678](esp32s3_HW678/README.md)).

**What the money buys**: each price as its difference from the fleet's P4-WIFI6's, for one board, since absolute prices
drift (the operator's prices of 2026-11-16; two older ones are marked):

| board | price against the P4-WIFI6 | PSRAM / flash | SD slot | camera, display | spare over 200 Hz, one core |
|---|---:|---|---|---|---:|
| ESP32-C5-WIFI6-KIT, N16R8 | -$4.00 | 8 / 16 MB | no | no | 4.1x |
| ESP32-C5-WIFI6-KIT, N32R8 (the top C5 kit) | -$3.00; -$1.00 with an external antenna (its price of 2026-11-08) | 8 / 32 MB | no | no | 4.1x |
| ESP32-P4-WIFI6, the fleet's: a C6 radio; v3.2 silicon in the latest purchase | the reference | 32 / 32 MB | yes | MIPI-CSI, MIPI-DSI | 34x on v3.2 (the fleet's v1.3: 33x) |
| a P4 board with a C5 radio | +$2.00 (its price of 2026-11-08) | 32 / 32 MB | yes | MIPI-CSI, MIPI-DSI | 33-34x |
| YD-ESP32-S3-WROOM-1-N16R8 (unbranded, marked HW678) | -$8.69 with an IPEX antenna connector (-$8.51 at its 11.11 sale price) | 8 / 16 MB | no | no connector (DVP over header pins) | 18.6x from the PSRAM, 1.9x on ESP-IDF's defaults |

- **The fleet's P4 costs $3.00 more** than the top C5 kit, $1.00 more than its external-antenna version (its price of
  2026-11-08), and for that it brings 8x the spare, core for core, the FPU, a second core (headroom the spare does not
  count), four times the PSRAM at five times its read rate (126-134 against 25 MB/s, one core reading), the SD slot
  and the camera. The C5 radio on a P4 adds only the 5 GHz band, which reaches under half as far as 2.4 GHz at the
  same power and antennas: no gain for a glider hundreds of metres out.
- The latest P4-WIFI6s came with v3.2 silicon (the operator, 2026-11-16): 400 MHz and 34x on one core, once coludo
  has its v3 build, January's work ([plan](../../plan.md)); the fleet's flight firmware is built for v1.x.
- The C5's spare was measured on the XIAO, the same chip at the same clock; its step is bound by code fetch, so the
  kits' flash parts may move it a little. The XIAO itself fails on pin count: it was the C5 at hand for measuring
  (the operator, 2026-11-16). The kit is the pick where mass, size or power decide, not price.

## Cross-check

The scores below compare each board with the WaveShare v1.3 P4 (the taster), one core against one, except for the
notify round trip across two cores in the dual-core ESP32s' timing scores; 100 means the same, more is faster. A
board's PSRAM is scored in its own row (`psram`), apart from the internal RAM every board has (`memory`). They are the
geometric mean of the shared metrics per group, with p99 and worse, the copies, the `_native` cases and the 1 kHz
lateness reported but not scored. A board that lacks a group has no score there, and its overall score covers only
its groups. Regenerate with `tools/coludo_bench.py compare`.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
Each board's newest run of suite 3, scored against **esp32p4v1.3_WaveShare** (= 100; more is faster). Regenerate with `tools/coludo_bench.py compare`.

| score | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `esp32s31_WaveShare_Zero` | `esp32s3_HW678` | `rp2350b_SpotPear` | `rp2350b_WeAct` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cpu | 35 (18) | 22 (18) | 22 (18) | 100 (18) | 112 (18) | 89 (18) | 44 (18) | 57 (18) | 57 (18) |
| memory | 67 (5) | 52 (6) | 52 (6) | 100 (6) | 111 (6) | 118 (6) | 46 (5) | 61 (6) | 61 (6) |
| psram | 17 (11) | -- | -- | 100 (14) | 107 (14) | 98 (11) | 55 (11) | 18 (11) | 18 (11) |
| codec | 70 (9) | 47 (9) | 46 (9) | 100 (9) | 122 (9) | 92 (9) | 59 (9) | 56 (9) | 51 (9) |
| flight | 22 (32) | 15 (32) | 15 (32) | 100 (32) | 114 (32) | 68 (32) | 52 (32) | -- | -- |
| storage | 107 (13) | 115 (13) | 165 (13) | 100 (13) | 108 (13) | 113 (13) | 223 (13) | 203 (11) | 208 (11) |
| timing | 44 (29) | 30 (29) | 29 (29) | 100 (31) | 127 (31) | 90 (31) | 66 (31) | 71 (2) | 71 (2) |
| **portable** (cpu, memory, codec) | **55** (3) | **38** (3) | **38** (3) | **100** (3) | **115** (3) | **99** (3) | **49** (3) | **58** (3) | **56** (3) |
| overall (every group it has) | 43 (7) | 37 (6) | 40 (6) | 100 (7) | 114 (7) | 94 (7) | 65 (7) | 61 (6) | 60 (6) |

Ranking of the boards by the portable score, the same code on every board, so it ranks the hardware. Flight (std boards only), storage and timing depend on the runner and its OS (a FreeRTOS task switch against a bare-metal loop), so they are compared in their rows, not ranked: 1. `esp32p4v3.2_WaveShare` 115, 2. `esp32p4v1.3_WaveShare` 100, 3. `esp32s31_WaveShare_Zero` 99, 4. `rp2350b_SpotPear` 58, 5. `rp2350b_WeAct` 56, 6. `esp32c5_Seeed_XIAO` 55, 7. `esp32s3_HW678` 49, 8. `esp32c6_MuseLab_16MB` 38, 9. `esp32c6_WaveShare_4MB` 38

**Which board can fly the coludo control loop.** coludo needs 200 Hz at least (5 ms): twice the flight's 100 Hz tick. The bench paces the flight tick (the TMS-8 config, the real code, the sensors aside) by a hardware timer at 100 and 400 Hz; a step costs the same at each, so the 200 Hz verdict follows from those runs. It passes when no period was missed, the p99 from the timer interrupt to the end of the step is within 50% of 5 ms (the rest is for what the bench does not run: the sensors, the recorder, the link) and no step took longer than 5 ms. The max rate is the rate whose 50% that p99 would just fill; the margin, it over 200 Hz: the spare. Both are one core's: the paced loop runs in one thread (on core 1 of a dual-core ESP32, the other core idle; the tick column comes from the flight group, on core 0), and a second core does not multiply them.

| board | clock | timer ISR to loop, p99 | tick p99, worst stage | 100 Hz: ISR-to-done p99 (of 10 ms), missed | 400 Hz: ISR-to-done p99 (of 2.5 ms), missed | longest step | max rate | coludo 200 Hz |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `esp32c5_Seeed_XIAO` | 240 MHz | 2.90 us | 492 us | 605 us (6%), 0 | 596 us (24%), 0 | 1552 us | 827 Hz | **pass**: 4.1x margin, the p99 12% of 5 ms |
| `esp32c6_MuseLab_16MB` | 160 MHz | 4.35 us | 689 us | 902 us (9%), 0 | 901 us (36%), 0 | 1556 us | 555 Hz | **pass**: 2.8x margin, the p99 18% of 5 ms |
| `esp32c6_WaveShare_4MB` | 160 MHz | 4.33 us | 698 us | 893 us (9%), 0 | 893 us (36%), 0 | 1538 us | 560 Hz | **pass**: 2.8x margin, the p99 18% of 5 ms |
| `esp32p4v1.3_WaveShare` | 360 MHz | 4.90 us | 63 us | 76 us (1%), 0 | 76 us (3%), 0 | 211 us | 6,543 Hz | **pass**: 32.7x margin, the p99 2% of 5 ms |
| `esp32p4v3.2_WaveShare` | 400 MHz | 3.42 us | 55 us | 73 us (1%), 0 | 67 us (3%), 0 | 191 us | 6,865 Hz | **pass**: 34.3x margin, the p99 1% of 5 ms |
| `esp32s31_WaveShare_Zero` | 320 MHz | 4.36 us | 121 us | 128 us (1%), 0 | 128 us (5%), 0 | 205 us | 3,900 Hz | **pass**: 19.5x margin, the p99 3% of 5 ms |
| `esp32s3_HW678` | 240 MHz | 6.70 us | 111 us | 135 us (1%), 0 | 130 us (5%), 0 | 381 us | 3,716 Hz | **pass**: 18.6x margin, the p99 3% of 5 ms |
| `rp2350b_SpotPear` | 150 MHz | 0.31 us | -- | -- | -- | -- | -- | not measured: no flight group |
| `rp2350b_WeAct` | 150 MHz | 0.31 us | -- | -- | -- | -- | -- | not measured: no flight group |

| metric | unit | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `esp32s31_WaveShare_Zero` | `esp32s3_HW678` | `rp2350b_SpotPear` | `rp2350b_WeAct` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| meta `cpu_clock_measured` | MHz | 239.998 | 160.001 | 160.000 | 359.999 | 400.003 | 320.000 | 240.001 | 150.000 | 149.999 |
| meta `cores` |  | 1 | 1 | 1 | 2 | 2 | 2 | 2 | 2 | 2 |
| cpu `i32_add_xor_shift` | MOPS | 226.664 | 150.937 | 150.934 | 339.736 | 377.769 | 302.149 | 155.152 | 151.078 | 151.077 |
| cpu `f32_mul_add` | MFLOPS | 4.897 | 3.049 | 3.052 | 330.924 | 368.378 | 294.105 | 75.890 | 142.907 | 142.906 |
| cpu `f32_add` | ns | 225.979 | 365.154 | 365.157 | 22.361 | 20.079 | 25.149 | 54.438 | 46.682 | 46.682 |
| cpu `f32_div` | ns | 592.718 | 1070.616 | 1070.652 | 83.721 | 75.313 | 94.346 | 268.201 | 146.743 | 146.744 |
| cpu `f32_sin_native` | ns | 3375.457 | 5122.000 | 5122.329 | 209.489 | 190.915 | 276.649 | 448.862 | -- | -- |
| cpu `f32_sin_libm` | ns | 4755.117 | 7399.261 | 7399.497 | 3346.484 | 2978.075 | 3857.358 | 4838.866 | 3614.674 | 3614.701 |
| cpu `f64_add` | ns | 347.670 | 629.544 | 629.555 | 228.837 | 205.847 | 260.906 | 255.734 | 213.434 | 213.435 |
| cpu `crc32_16k` | MB/s | 21.674 | 14.421 | 14.420 | 32.543 | 39.829 | 31.810 | 18.334 | 19.299 | 19.261 |
| memory `internal_read_64k` | MB/s | 763.623 | 508.022 | 508.008 | 1138.472 | 1264.855 | 1017.214 | 381.602 | 532.702 | 532.737 |
| memory `internal_latency_256k` | ns | -- | 18.882 | 18.878 | 30.857 | 27.744 | 6.547 | -- | 13.472 | 13.473 |
| memory `psram_read_4m` | MB/s | 25.148 | -- | -- | 126.132 | 134.030 | 121.228 | 86.310 | 30.343 | 30.351 |
| memory `psram_copy_4m` | MB/s | -- | -- | -- | 56.912 | 62.115 | 56.566 | -- | 4.635 | 4.635 |
| memory `psram_latency_4m` | ns | 1259.343 | -- | -- | 457.795 | 427.036 | 427.954 | 716.305 | 463.434 | 463.050 |
| codec `row_13_cells` | ns | 22176.249 | 33059.139 | 33244.662 | 14566.463 | 13015.077 | 16778.995 | 21716.387 | 35558.082 | 35558.341 |
| codec `cc_build_reply` | ns | 93648.518 | 125530.725 | 126802.489 | 76223.533 | 53599.866 | 85416.777 | 106606.849 | 81184.099 | 80960.729 |
| flight `boot_config_parse` | us | 7027.901 | 9752.990 | 9838.815 | 5723.695 | 4244.076 | 5968.168 | 7930.330 | -- | -- |
| flight `databoard_read_2_sources` | ns | 322.034 | 578.417 | 578.431 | 214.887 | 185.809 | 232.322 | 607.055 | -- | -- |
| flight `pid_step` | ns | 3101.859 | 4365.118 | 4364.988 | 195.697 | 176.057 | 220.102 | 475.186 | -- | -- |
| flight `attitude_step` | ns | 122857.559 | 176197.701 | 176204.738 | 9341.070 | 8389.532 | 11149.693 | 20854.250 | -- | -- |
| flight `tick_setting_frame_mean` | us | 275.725 | 476.181 | 432.222 | 32.833 | 29.793 | 48.524 | 60.697 | -- | -- |
| flight `tick_gliding_frame_mean` | us | 360.737 | 522.595 | 525.374 | 37.759 | 34.299 | 78.394 | 80.404 | -- | -- |
| flight `tick_gliding_frame_p99` | us | 492.399 | 682.041 | 684.199 | 62.503 | 55.415 | 112.688 | 110.312 | -- | -- |
| flight `tick_gliding_between_mean` | us | 56.931 | 60.193 | 67.454 | 11.584 | 10.076 | 19.244 | 21.182 | -- | -- |
| storage `flash_erase_64k_p50` | us | 162742.000 | 209892.000 | 87817.000 | 110008.000 | 101674.000 | 98376.000 | 138949.000 | 73999.000 | 72179.000 |
| storage `flash_program_256_p50` | us | 700.000 | 886.000 | 390.000 | 551.000 | 543.000 | 477.000 | 373.000 | 415.000 | 414.000 |
| storage `flash_append_frame_p99` | us | 1112.000 | 1294.000 | 975.000 | 1153.000 | 1159.000 | 1109.000 | 973.000 | 587.000 | 585.000 |
| storage `flash_read_64k` | MB/s | 6.588 | 6.234 | 6.285 | 11.737 | 11.978 | 7.760 | 9.660 | -- | -- |
| timing `gptimer_isr_to_task_p50` | us | 2.742 | 4.350 | 4.325 | 4.900 | 3.410 | 4.338 | 6.704 | -- | -- |
| timing `notify_round_trip_same_core_p50` | us | 8.746 | 14.194 | 14.269 | 16.672 | 10.720 | 13.638 | 20.654 | -- | -- |
| timing `notify_round_trip_cross_core_p50` | us | -- | -- | -- | 17.522 | 11.792 | 15.088 | 23.150 | -- | -- |
| timing `mutex_lock_unlock` | ns | 1492.276 | 2529.836 | 2555.427 | 4163.313 | 2244.535 | 2835.266 | 4333.668 | -- | -- |

RISC-V instruction sets against `esp32p4v1.3_WaveShare`: the probe runs one instruction of each extension, and one that traps is not there. **+** runs what the baseline traps, **-** traps what it runs.

| extension | `esp32p4v1.3_WaveShare` | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v3.2_WaveShare` | `esp32s31_WaveShare_Zero` |
|---|---|---|---|---|---|---|
| M (`rv_m_mul`) | yes | yes | yes | yes | yes | yes |
| A (`rv_a_amoadd_w`) | yes | yes | yes | yes | yes | yes |
| F (`rv_f_fadd_s`) | yes | **no -** | **no -** | **no -** | yes | yes |
| D (`rv_d_fadd_d`) | no | no | no | no | no | no |
| Zba (`rv_zba_sh1add`) | no | no | no | no | **yes +** | **yes +** |
| Zbb (`rv_zbb_cpop`) | no | no | no | no | **yes +** | **yes +** |
| Zbs (`rv_zbs_bset`) | no | no | no | no | **yes +** | **yes +** |
| Zbc (`rv_zbc_clmul`) | no | no | no | no | **yes +** | **yes +** |
| Zbkb (`rv_zbkb_pack`) | no | no | no | no | no | no |
| Zicond (`rv_zicond_czero_eqz`) | no | no | no | no | no | no |
| Zcb (`rv_zcb_c_zext_b`) | yes | yes | **no -** | **no -** | yes | yes |
| Zcmp (`rv_zcmp_push_pop`) | yes | yes | **no -** | **no -** | yes | yes |
| against `esp32p4v1.3_WaveShare` | the baseline | -F | -F -Zcb -Zcmp | -F -Zcb -Zcmp | +Zba +Zbb +Zbs +Zbc | +Zba +Zbb +Zbs +Zbc |
| `misa` letters | acfimux | acimnu | acimnux | acimnux | abcfimnux | abcfimnsux |
| `marchid`, `mimpid` | 0x80000003, 0x00000001 | 0x80000003, 0x00000001 | 0x80000002, 0x00000002 | 0x80000002, 0x00000002 | 0x80000003, 0x00000001 | 0x80000003, 0x00000001 |

| probe | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `esp32s31_WaveShare_Zero` | `esp32s3_HW678` | `rp2350b_SpotPear` | `rp2350b_WeAct` |
|---|---|---|---|---|---|---|---|---|---|
| `misa` | 0x40103105 | 0x40903105 | 0x40903105 | 0x40901125 | 0x40903127 | 0x40943127 | -- | -- | -- |
| `mvendorid` | 0x00000612 | 0x00000612 | 0x00000612 | 0x00000612 | 0x00000612 | 0x00000612 | -- | -- | -- |
| `marchid` | 0x80000003 | 0x80000002 | 0x80000002 | 0x80000003 | 0x80000003 | 0x80000003 | -- | -- | -- |
| `mimpid` | 0x00000001 | 0x00000002 | 0x00000002 | 0x00000001 | 0x00000001 | 0x00000001 | -- | -- | -- |
| `rv_m_mul` | pass | pass | pass | pass | pass | pass | -- | -- | -- |
| `rv_a_amoadd_w` | pass | pass | pass | pass | pass | pass | -- | -- | -- |
| `rv_f_fadd_s` | fail | fail | fail | pass | pass | pass | -- | -- | -- |
| `rv_d_fadd_d` | fail | fail | fail | fail | fail | fail | -- | -- | -- |
| `rv_zba_sh1add` | fail | fail | fail | fail | pass | pass | -- | -- | -- |
| `rv_zbb_cpop` | fail | fail | fail | fail | pass | pass | -- | -- | -- |
| `rv_zbs_bset` | fail | fail | fail | fail | pass | pass | -- | -- | -- |
| `rv_zbc_clmul` | fail | fail | fail | fail | pass | pass | -- | -- | -- |
| `rv_zbkb_pack` | fail | fail | fail | fail | fail | fail | -- | -- | -- |
| `rv_zicond_czero_eqz` | fail | fail | fail | fail | fail | fail | -- | -- | -- |
| `rv_zcb_c_zext_b` | pass | fail | fail | pass | pass | pass | -- | -- | -- |
| `rv_zcmp_push_pop` | pass | fail | fail | pass | pass | pass | -- | -- | -- |
| `internal_ram` | 358 | 461 | 463 | 612 | 611 | 482 | 372 | 520 | 520 |
| `dma_ram` | 342 | 445 | 447 | 572 | 571 | 450 | 364 | -- | -- |
| `psram` | pass | fail | fail | pass | pass | pass | pass | pass | pass |
| `flash_id` | 0x852017 | 0x684018 | 0x464016 | 0xc84019 | 0xc84019 | 0xc84019 | 0x684018 | 0x204018 | 0x204018 |
| `flash` | pass | pass | pass | pass | pass | pass | pass | pass | pass |
| `temperature_sensor` | pass | pass | pass | pass | pass | pass | pass | pass | pass |
| `cycle_counter` | pass | pass | pass | pass | pass | pass | pass | pass | pass |
| `flash_4byte_address` | -- | -- | -- | pass | pass | -- | -- | -- | -- |
| `prid` | -- | -- | -- | -- | -- | -- | 0x0000cdcd | -- | -- |
| `configid0` | -- | -- | -- | -- | -- | -- | 0xc2f0fffe | -- | -- |
| `configid1` | -- | -- | -- | -- | -- | -- | 0x23090f1f | -- | -- |
| `xt_mul32_mull` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_mul32_high_mulsh` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_div32_quos` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_mul16_mul16s` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_mac16_mul_aa_ll` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_fp_add_s` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_fp_recip0_s` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_nsa_nsau` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_minmax_min` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_clamps` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_sext` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_loops_loop` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_s32c1i` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_booleans_orb` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `xt_pie_ee_vadds_s32` | -- | -- | -- | -- | -- | -- | pass | -- | -- |
| `chip_id` | -- | -- | -- | -- | -- | -- | -- | 0x30004927 | 0x30004927 |
| `package` | -- | -- | -- | -- | -- | -- | -- | QFN80 | QFN80 |
| `cpuid` | -- | -- | -- | -- | -- | -- | -- | 0x411fd210 | 0x411fd210 |
| `cores` | -- | -- | -- | -- | -- | -- | -- | 2 | 2 |
| `arm_dsp_simd` | -- | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_single` | -- | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_double` | -- | -- | -- | -- | -- | -- | -- | fail | fail |
| `fpu_divide` | -- | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_sqrt` | -- | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_fma` | -- | -- | -- | -- | -- | -- | -- | pass | pass |
| `dcp_f64_in_code` | -- | -- | -- | -- | -- | -- | -- | pass | pass |
| `flash_xip_read` | -- | -- | -- | -- | -- | -- | -- | ebh | ebh |
<!-- coludo_bench: end of the generated part -->
