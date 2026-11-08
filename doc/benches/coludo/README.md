# coludo_bench: one suite for every board

The same benchmark on every board we fly or might fly, so boards rank on the same code, and a change to the flight code
shows up in every board's numbers. It starts from the per-question benches of
[avionics-20261005](../avionics-20261005/README.md) and goes further: the coludo code itself is linked from the current
sources (the databoard, the PID, the mixer, the attitude filter, the whole control tick, the recorder's and the ring's
framing, the CC protocol), not ported, so each rebuild measures the code as it stands.

## Two stages

A run boots into the **probe** (stage 1): what the hardware really is, each item pass or fail. That covers the instruction
set by executing each extension by its raw encoding (on the ESP32s a trap reboots into the next probe, and the results
survive in RTC memory), the identity registers, the RAM, the PSRAM, the flash and the thermometer. Then it runs the
**performance** (stage 2) with the code built as the variant says (`meta;target_features`). Each board's first
build is conservative (the v1.3 P4's codegen), the probe says what more its silicon runs, and a tuned variant builds
with it. For example, the v3.2 P4 passes Zba/Zbb/Zbs/Zbc and `p4-v3-zb` compiles them in.

| group | what | where |
|---|---|---|
| probe | ISA extensions (RISC-V by trap, Arm by ID registers), chip and revision, RAM, PSRAM, flash, cycle counter, thermometer | runner |
| meta | variant, commit, compiler, target features, IDF, clocks (configured, measured) | runner |
| cpu | i32/i64/f32/f64 latency, integer and f32 throughput (16 chains), libm and native sqrt/sin/atan2, CRC-32 | core |
| memory | read (a load a word, nothing else) and write (eight words a pass) and copy from 4 KB to 16 MB, and dependent-load latency (an address chase, one load a hop), on each RAM (internal SRAM, PSRAM) | core over runner buffers |
| codec | recorder row + CRC wrapper, flash-ring chunk + block header, CC reply and parse (the no_std crates) | core |
| flight | config parse and topology, databoard push/read, PID, mixer, attitude step, sim-link frames, the whole control tick in each stage, the ticks with a fresh frame and those between apart (needs std) | core |
| storage | flash erase (programmed 64 KB and 4 KB blocks, blank 4 KB), 256 B program, sustained rate, the ring's 40-200 B appends, reads | runner |
| timing | interrupt-to-task wake, a 1 kHz timer loop's lateness (each ISR against a least-squares grid of them all, in cycles); on the ESP32s the control tick inside the flight's own pacing at 100 and 400 Hz (wake, then work and ISR-to-done apart for the steps with a frame and those between, missed), task switches (notify round trips), yield, atomics, locks | runner |

Latencies come as p50 / p99 / p99.9 / max / mean (µs); costs are the best of five runs, loop and call included.

## Running a board

| platform | build | flash and collect |
|---|---|---|
| ESP32-P4, ESP32-C5, ESP32-C6 (ESP-IDF) | `src/avionics/bench/build.sh <variant>` (incremental, on panda), `bench/cheeta.sh <variant>` (a variant's first build, on cheeta in its `$HOME/tmp`) | `PORT=<by-id> bench/flash.sh <variant> <elf>` (a board on another partition table is refused with that table shown: `OVERWRITE=yes` once you have looked), then `tools/coludo_bench.py collect <port> doc/benches/coludo/<chip>_<vendor> --board <name>` |
| RP2350 (no_std) | `cd src/avionics/bench_rp2350 && CARGO_TARGET_DIR=../target/bench-rp2350 cargo build --release`; the tuned build, `rp2350b-dcp`: `CARGO_TARGET_DIR=../target/bench-rp2350-dcp cargo build --release --features dcp-fast-f64` | `bench_rp2350/flash.sh [<elf>]` (the first build's ELF unless given; UF2 onto the BOOTSEL drive; hold BOOT at the first plug-in), then `collect` as above. The flash cases erase their scratch (2 MB in) only when it reads blank or holds the bench's own pattern: `COLUDO_BENCH_FLASH_OVERWRITE=1` builds one that erases whatever is there |
| host (Linux) | `cargo run --release -p coludo_bench > <host>.log` | `tools/coludo_bench.py parse <host>.log doc/benches/coludo/host_<name> --board <name>` |

The variants live in `src/avionics/bench/variants/`: `p4-v1` (WaveShare v1.3, the flight configuration, the flight
partition table: nvs, cfg and the ring stay as they are, `ota_1` is the scratch region), `p4-v3` and `p4-v3-zb` (silicon
v3.x, 400 MHz), `c6`, `c6-16mb`, `c5` and `c5-zcb` (the Seeed XIAO ESP32-C5). A new board kind is one `.env` and
one `.defaults` file (chip, revision, flash size and table, console). PSRAM is found at run time and capped by
`COLUDO_BENCH_PSRAM_MB` when set.

A board's folder (`<chip>_<vendor>`) keeps every run: `<date>T<hhmmss>_<commit>_<variant>.csv` (`group;name;value;unit`) and
the console log beside it, with its own README generated from the newest run (`tools/coludo_bench.py report <folder>`).
A run carries its suite (`meta;suite`, `SUITE_VERSION` in the core crate): a changed case bumps it, and the cross-check takes each board's newest run of the reference's newest suite, naming the boards not yet run on it. The binaries stay in the build tree: rebuild at a run's commit to reproduce it. After a run, a flight board gets its
flight firmware back (`firmware/flash.sh`).

## The ESP32-C5 against the ESP32-C6

The two small RISC-V chips side by side (2026-11-08): the C6 (`esp32c6_WaveShare_4MB`, 160 MHz) and the C5
(`esp32c5_Seeed_XIAO`, 240 MHz), the C5 once with the C6's code (`c5`) and once with the Zcb it adds (`c5-zcb`).
"Faster" is how many times the C6's speed (the geometric mean of the group's scored metrics); "per clock" divides
the C5's 1.5x clock out.

| group (metrics) | `c5` faster | per clock | `c5-zcb` faster | per clock |
|---|---:|---:|---:|---:|
| cpu (18) | 1.59x | 1.06x | 1.59x | 1.06x |
| memory, internal SRAM (7) | 1.50x | 1.00x | 1.50x | 1.00x |
| codec (9) | 1.49x | 1.00x | 1.50x | 1.00x |
| flight (22) | 1.39x | 0.93x | 1.53x | 1.02x |
| timing (21) | 1.40x | 0.93x | 1.48x | 0.99x |
| storage (13), the XIAO's flash part | 0.66x | -- | 0.66x | -- |

| metric | C6 | `c5` | `c5-zcb` |
|---|---:|---:|---:|
| clock | 160 MHz | 240 MHz | 240 MHz |
| instructions against the P4 v1.3 | -F -Zcb -Zcmp | -F | -F |
| f32 add, f64 divide (software) | 365, 2687 ns | 226, 1330 ns | 226, 1331 ns |
| attitude filter step | 176 us | 123 us | 123 us |
| control tick: GLIDING mean, the worst stage's p99 | 325, 742 us | 214, 524 us | 169, 427 us |
| 400 Hz loop: ISR-to-done p50, p99, missed | 161 us, 0.95 ms, 0 | 133 us, 0.66 ms, 0 | 122 us, 0.63 ms, 0 |
| timer ISR to task, notify round trip | 4.33, 14.4 us | 2.85, 8.8 us | 2.86, 8.8 us |
| internal heap: total, lowest | 464, 152 KB | 358, 43 KB | 358, 43 KB |
| PSRAM beyond the cache: read, write | none | 25, 13.8 MB/s | 25, 13.8 MB/s |
| portable score (the P4 v1.3 = 100) | 37 | 55 | 55 |

- Per clock the C5 core matches the C6 in integer, SRAM and codec work, so those scale by exactly the 1.5x clock;
  only software float gains more (1.06x per clock over the cpu group, 1.2-1.35x in f32 divide, f64 add and divide).
- The whole control tick scales less than its parts (0.93x per clock): it is bound by fetching its code from the
  flash (80 MHz DIO on both) through the cache. The Zcb build ran it 1.2-1.6x faster with an app only 4.3 KB
  smaller, so where the code lands in the cache likely counts for more than the instructions themselves.
- Both hold the 400 Hz loop with nothing missed. The C5's tight spot is its 105 KB less SRAM: 43 KB left at the
  lowest with the TMS-8 config loaded, before any Wi-Fi.
- The storage row is the XIAO's flash part (JEDEC 0x852017: erase and program about half the C6's speed), not the C5.

## Cross-check

The scores below compare each board with the WaveShare v1.3 P4 (the taster): 100 means the same, more is faster. A
board's PSRAM is scored in its own row (`psram`), apart from the internal RAM every board has (`memory`). They
are the geometric mean of the shared metrics per group, with p99 and worse reported but not scored. A board that lacks
a group has no score there, and its overall score covers only its groups. Regenerate with
`tools/coludo_bench.py compare`.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
Each board's newest run of suite 2, scored against **esp32p4v1.3_WaveShare** (= 100; more is faster). Regenerate with `tools/coludo_bench.py compare`. Not yet run on suite 2 (their older runs measure some cases differently, so they are left out): `rp2350b_SpotPear`.

| score | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `host_i7-1185G7_panda` | `rp2350b_WeAct` |
|---|---:|---:|---:|---:|---:|---:|---:|
| cpu | 35 (18) | 22 (18) | 22 (18) | 100 (18) | 112 (18) | 5750 (18) | 57 (18) |
| memory | 71 (7) | 52 (8) | 52 (8) | 100 (8) | 112 (8) | -- | 52 (8) |
| psram | 17 (14) | -- | -- | 100 (18) | 109 (18) | -- | 14 (15) |
| codec | 70 (9) | 46 (9) | 46 (9) | 100 (9) | 123 (9) | 5260 (9) | 50 (9) |
| flight | 22 (32) | 15 (32) | 15 (32) | 100 (32) | 114 (32) | 7991 (32) | -- |
| storage | 110 (13) | 118 (13) | 171 (13) | 100 (13) | 107 (13) | -- | 212 (11) |
| timing | 43 (31) | 28 (31) | 28 (31) | 100 (33) | 124 (33) | -- | 71 (2) |
| **portable** (cpu, memory, codec) | **56** (3) | **38** (3) | **38** (3) | **100** (3) | **115** (3) | **5500** (2) | **53** (3) |
| overall (every group it has) | 44 (7) | 37 (6) | 39 (6) | 100 (7) | 114 (7) | 6229 (3) | 56 (6) |

Ranking of the boards by the portable score, the same code on every board, so it ranks the hardware. Flight (std boards only), storage and timing depend on the runner and its OS (a FreeRTOS task switch against a bare-metal loop), so they are compared in their rows, not ranked: 1. `esp32p4v3.2_WaveShare` 115, 2. `esp32p4v1.3_WaveShare` 100, 3. `esp32c5_Seeed_XIAO` 56, 4. `rp2350b_WeAct` 53, 5. `esp32c6_WaveShare_4MB` 38, 6. `esp32c6_MuseLab_16MB` 38

**Which board holds the coludo control loop**: the flight tick (the TMS-8 config, the real code, the sensors aside) paced by a hardware timer. A rate is held when no period was missed and the p99 from the timer interrupt to the end of the tick leaves at least 50% of the period free for what the bench does not run (the sensors, the recorder, the link).

| board | clock | timer ISR to loop, p99 | tick p99, worst stage | 100 Hz: ISR-to-done p99 (of 10 ms), missed | 400 Hz: ISR-to-done p99 (of 2.5 ms), missed | holds 100 Hz | holds 400 Hz |
|---|---:|---:|---:|---:|---:|---|---|
| `esp32c5_Seeed_XIAO` | 240 MHz | 2.85 us | 491 us | 618 us (6%), 0 | 625 us (25%), 0 | **yes** | **yes** |
| `esp32c6_MuseLab_16MB` | 160 MHz | 4.34 us | 694 us | 928 us (9%), 0 | 927 us (37%), 0 | **yes** | **yes** |
| `esp32c6_WaveShare_4MB` | 160 MHz | 4.32 us | 699 us | 933 us (9%), 0 | 926 us (37%), 0 | **yes** | **yes** |
| `esp32p4v1.3_WaveShare` | 360 MHz | 5.03 us | 63 us | 77 us (1%), 0 | 76 us (3%), 0 | **yes** | **yes** |
| `esp32p4v3.2_WaveShare` | 400 MHz | 3.44 us | 56 us | 67 us (1%), 0 | 67 us (3%), 0 | **yes** | **yes** |
| `rp2350b_WeAct` | 150 MHz | 0.31 us | -- | -- | -- | not measured: no flight group | not measured: no flight group |

| metric | unit | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `host_i7-1185G7_panda` | `rp2350b_WeAct` |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| meta `cpu_clock_measured` | MHz | 240.002 | 159.998 | 159.998 | 360.000 | 400.000 | -- | 150.000 |
| meta `cores` |  | 1 | 1 | 1 | 2 | 2 | 8 | 2 |
| cpu `i32_add_xor_shift` | MOPS | 226.662 | 150.935 | 150.931 | 339.756 | 377.768 | 43588.015 | 151.078 |
| cpu `f32_mul_add` | MFLOPS | 4.889 | 3.049 | 3.048 | 330.933 | 368.374 | 18561.116 | 142.907 |
| cpu `f32_add` | ns | 226.068 | 365.159 | 365.163 | 22.318 | 20.079 | 1.921 | 46.682 |
| cpu `f32_div` | ns | 592.734 | 1070.645 | 1070.643 | 83.719 | 75.314 | 4.482 | 146.743 |
| cpu `f32_sin_native` | ns | 3412.401 | 5134.557 | 5120.999 | 212.274 | 188.436 | 7.895 | -- |
| cpu `f32_sin_libm` | ns | 4758.775 | 7417.103 | 7430.873 | 3338.378 | 2973.644 | 9.689 | 3614.667 |
| cpu `f64_add` | ns | 348.191 | 629.557 | 629.235 | 229.169 | 205.848 | 1.921 | 213.433 |
| cpu `crc32_16k` | MB/s | 21.674 | 14.420 | 14.420 | 32.541 | 39.824 | 584.400 | 19.300 |
| memory `internal_read_64k` | MB/s | 424.248 | 267.391 | 267.385 | 632.497 | 704.633 | -- | 266.271 |
| memory `internal_latency_256k` | ns | -- | 18.883 | 18.879 | 30.855 | 27.739 | -- | 13.474 |
| memory `psram_read_4m` | MB/s | 24.663 | -- | -- | 117.773 | 127.321 | -- | 28.127 |
| memory `psram_copy_4m` | MB/s | -- | -- | -- | 57.054 | 62.077 | -- | 4.673 |
| memory `psram_latency_4m` | ns | 1259.166 | -- | -- | 457.597 | 427.114 | -- | 463.096 |
| codec `row_13_cells` | ns | 22319.582 | 33369.333 | 33560.658 | 14846.338 | 12895.435 | 174.728 | 35558.007 |
| codec `cc_build_reply` | ns | 93572.443 | 124992.273 | 126365.169 | 76734.176 | 53969.005 | 299.843 | 80949.343 |
| flight `boot_config_parse` | us | 7045.293 | 9780.170 | 9865.574 | 5727.796 | 4246.399 | 25.139 | -- |
| flight `databoard_read_2_sources` | ns | 322.034 | 578.432 | 578.436 | 214.904 | 185.818 | 2.379 | -- |
| flight `pid_step` | ns | 3132.377 | 4377.785 | 4384.276 | 195.704 | 175.775 | 3.004 | -- |
| flight `attitude_step` | ns | 122851.420 | 176071.187 | 176074.896 | 9423.608 | 8509.870 | 157.713 | -- |
| flight `tick_setting_frame_mean` | us | 281.970 | 444.980 | 416.133 | 33.540 | 29.767 | 0.377 | -- |
| flight `tick_gliding_frame_mean` | us | 359.396 | 532.629 | 531.877 | 37.961 | 34.484 | 0.441 | -- |
| flight `tick_gliding_frame_p99` | us | 491.455 | 687.233 | 691.417 | 63.158 | 56.200 | 0.578 | -- |
| flight `tick_gliding_between_mean` | us | 56.199 | 61.245 | 63.295 | 11.170 | 9.885 | 0.134 | -- |
| storage `flash_erase_64k_p50` | us | 160603.000 | 204301.000 | 85297.000 | 112501.000 | 107336.000 | -- | 72145.000 |
| storage `flash_program_256_p50` | us | 693.000 | 880.000 | 389.000 | 548.000 | 533.000 | -- | 413.000 |
| storage `flash_append_frame_p99` | us | 1236.000 | 1346.000 | 960.000 | 1136.000 | 1118.000 | -- | 585.000 |
| storage `flash_read_64k` | MB/s | 6.586 | 6.234 | 6.284 | 11.734 | 11.953 | -- | -- |
| timing `gptimer_isr_to_task_p50` | us | 2.854 | 4.344 | 4.319 | 4.975 | 3.435 | -- | -- |
| timing `notify_round_trip_same_core_p50` | us | 8.696 | 14.200 | 14.275 | 16.619 | 10.700 | -- | -- |
| timing `notify_round_trip_cross_core_p50` | us | -- | -- | -- | 17.547 | 11.827 | -- | -- |
| timing `mutex_lock_unlock` | ns | 1477.495 | 2537.938 | 2562.972 | 4156.395 | 2251.791 | -- | -- |

RISC-V instruction sets against `esp32p4v1.3_WaveShare`: the probe runs one instruction of each extension, and one that traps is not there. **+** runs what the baseline traps, **-** traps what it runs.

| extension | `esp32p4v1.3_WaveShare` | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v3.2_WaveShare` |
|---|---|---|---|---|---|
| M (`rv_m_mul`) | yes | yes | yes | yes | yes |
| A (`rv_a_amoadd_w`) | yes | yes | yes | yes | yes |
| F (`rv_f_fadd_s`) | yes | **no -** | **no -** | **no -** | yes |
| D (`rv_d_fadd_d`) | no | no | no | no | no |
| Zba (`rv_zba_sh1add`) | no | no | no | no | **yes +** |
| Zbb (`rv_zbb_cpop`) | no | no | no | no | **yes +** |
| Zbs (`rv_zbs_bset`) | no | no | no | no | **yes +** |
| Zbc (`rv_zbc_clmul`) | no | no | no | no | **yes +** |
| Zbkb (`rv_zbkb_pack`) | no | no | no | no | no |
| Zicond (`rv_zicond_czero_eqz`) | no | no | no | no | no |
| Zcb (`rv_zcb_c_zext_b`) | yes | yes | **no -** | **no -** | yes |
| Zcmp (`rv_zcmp_push_pop`) | yes | yes | **no -** | **no -** | yes |
| against `esp32p4v1.3_WaveShare` | the baseline | -F | -F -Zcb -Zcmp | -F -Zcb -Zcmp | +Zba +Zbb +Zbs +Zbc |
| `misa` letters | acfimux | acimnu | acimnux | acimnux | abcfimnux |
| `marchid`, `mimpid` | 0x80000003, 0x00000001 | 0x80000003, 0x00000001 | 0x80000002, 0x00000002 | 0x80000002, 0x00000002 | 0x80000003, 0x00000001 |

| probe | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `host_i7-1185G7_panda` | `rp2350b_WeAct` |
|---|---|---|---|---|---|---|---|
| `misa` | 0x40103105 | 0x40903105 | 0x40903105 | 0x40901125 | 0x40903127 | -- | -- |
| `mvendorid` | 0x00000612 | 0x00000612 | 0x00000612 | 0x00000612 | 0x00000612 | -- | -- |
| `marchid` | 0x80000003 | 0x80000002 | 0x80000002 | 0x80000003 | 0x80000003 | -- | -- |
| `mimpid` | 0x00000001 | 0x00000002 | 0x00000002 | 0x00000001 | 0x00000001 | -- | -- |
| `rv_m_mul` | pass | pass | pass | pass | pass | -- | -- |
| `rv_a_amoadd_w` | pass | pass | pass | pass | pass | -- | -- |
| `rv_f_fadd_s` | fail | fail | fail | pass | pass | -- | -- |
| `rv_d_fadd_d` | fail | fail | fail | fail | fail | -- | -- |
| `rv_zba_sh1add` | fail | fail | fail | fail | pass | -- | -- |
| `rv_zbb_cpop` | fail | fail | fail | fail | pass | -- | -- |
| `rv_zbs_bset` | fail | fail | fail | fail | pass | -- | -- |
| `rv_zbc_clmul` | fail | fail | fail | fail | pass | -- | -- |
| `rv_zbkb_pack` | fail | fail | fail | fail | fail | -- | -- |
| `rv_zicond_czero_eqz` | fail | fail | fail | fail | fail | -- | -- |
| `rv_zcb_c_zext_b` | pass | fail | fail | pass | pass | -- | -- |
| `rv_zcmp_push_pop` | pass | fail | fail | pass | pass | -- | -- |
| `internal_ram` | 358 | 461 | 463 | 612 | 611 | -- | 520 |
| `dma_ram` | 342 | 445 | 447 | 572 | 571 | -- | -- |
| `psram` | pass | fail | fail | pass | pass | -- | pass |
| `flash_id` | 0x852017 | 0x684018 | 0x464016 | 0xc84019 | 0xc84019 | -- | 0x204018 |
| `flash` | pass | pass | pass | pass | pass | -- | pass |
| `temperature_sensor` | pass | pass | pass | pass | pass | -- | pass |
| `cycle_counter` | pass | pass | pass | pass | pass | -- | pass |
| `flash_4byte_address` | -- | -- | -- | pass | pass | -- | -- |
| `chip_id` | -- | -- | -- | -- | -- | -- | 0x30004927 |
| `package` | -- | -- | -- | -- | -- | -- | QFN80 |
| `cpuid` | -- | -- | -- | -- | -- | -- | 0x411fd210 |
| `cores` | -- | -- | -- | -- | -- | -- | 2 |
| `arm_dsp_simd` | -- | -- | -- | -- | -- | -- | pass |
| `fpu_single` | -- | -- | -- | -- | -- | -- | pass |
| `fpu_double` | -- | -- | -- | -- | -- | -- | fail |
| `fpu_divide` | -- | -- | -- | -- | -- | -- | pass |
| `fpu_sqrt` | -- | -- | -- | -- | -- | -- | pass |
| `fpu_fma` | -- | -- | -- | -- | -- | -- | pass |
| `dcp_f64_in_code` | -- | -- | -- | -- | -- | -- | pass |
| `flash_xip_read` | -- | -- | -- | -- | -- | -- | ebh |
<!-- coludo_bench: end of the generated part -->
