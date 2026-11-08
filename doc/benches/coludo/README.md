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
| memory | read and write (eight words a pass) and copy from 4 KB to 16 MB, and dependent-load latency (an address chase, one load a hop), on each RAM (internal SRAM, PSRAM) | core over runner buffers |
| codec | recorder row + CRC wrapper, flash-ring chunk + block header, CC reply and parse (the no_std crates) | core |
| flight | config parse and topology, databoard push/read, PID, mixer, attitude step, sim-link frames, the whole control tick in each stage, the ticks with a fresh frame and those between apart (needs std) | core |
| storage | flash erase (programmed 64 KB and 4 KB blocks, blank 4 KB), 256 B program, sustained rate, the ring's 40-200 B appends, reads | runner |
| timing | interrupt-to-task wake, a 1 kHz timer loop's lateness (each ISR against the alarm's grid, in cycles); on the ESP32s the control tick inside the flight's own pacing at 100 and 400 Hz (wake, then work and ISR-to-done apart for the steps with a frame and those between, missed), task switches (notify round trips), yield, atomics, locks | runner |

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
Each board's newest run of suite 1, scored against **esp32p4v1.3_WaveShare** (= 100; more is faster). Regenerate with `tools/coludo_bench.py compare`.

| score | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `host_i7-1185G7_panda` | `rp2350b_SpotPear` | `rp2350b_WeAct` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cpu | 33 (18) | 21 (18) | 21 (18) | 100 (18) | 112 (18) | 5565 (18) | 55 (18) | 55 (18) |
| memory | 71 (7) | 51 (8) | 52 (8) | 100 (8) | 115 (8) | -- | 65 (8) | 65 (8) |
| psram | 21 (14) | -- | -- | 100 (18) | 110 (18) | -- | 18 (15) | 18 (15) |
| codec | 70 (9) | 47 (9) | 47 (9) | 100 (9) | 123 (9) | 5166 (9) | 52 (9) | 52 (9) |
| flight | 22 (21) | 15 (21) | 14 (21) | 100 (22) | 116 (22) | 7751 (21) | -- | -- |
| storage | 110 (13) | 117 (13) | 168 (13) | 100 (13) | 112 (13) | -- | 204 (11) | 213 (11) |
| timing | 66 (21) | 45 (21) | 45 (21) | 100 (23) | 135 (23) | -- | 71 (2) | 71 (2) |
| **portable** (cpu, memory, codec) | **55** (3) | **37** (3) | **37** (3) | **100** (3) | **117** (3) | **5362** (2) | **57** (3) | **57** (3) |
| overall (every group it has) | 48 (7) | 40 (6) | 42 (6) | 100 (7) | 117 (7) | 6063 (3) | 60 (6) | 61 (6) |

Ranking of the boards by the portable score, the same code on every board, so it ranks the hardware. Flight (std boards only), storage and timing depend on the runner and its OS (a FreeRTOS task switch against a bare-metal loop), so they are compared in their rows, not ranked: 1. `esp32p4v3.2_WaveShare` 117, 2. `esp32p4v1.3_WaveShare` 100, 3. `rp2350b_SpotPear` 57, 4. `rp2350b_WeAct` 57, 5. `esp32c5_Seeed_XIAO` 55, 6. `esp32c6_WaveShare_4MB` 37, 7. `esp32c6_MuseLab_16MB` 37

**Which board holds the coludo control loop**: the flight tick (the TMS-8 config, the real code, the sensors aside) paced by a hardware timer. A rate is held when no period was missed and the p99 from the timer interrupt to the end of the tick leaves at least 50% of the period free for what the bench does not run (the sensors, the recorder, the link).

| board | clock | timer ISR to loop, p99 | tick p99, worst stage | 100 Hz: ISR-to-done p99 (of 10 ms), missed | 400 Hz: ISR-to-done p99 (of 2.5 ms), missed | holds 100 Hz | holds 400 Hz |
|---|---:|---:|---:|---:|---:|---|---|
| `esp32c5_Seeed_XIAO` | 240 MHz | 2.85 us | 427 us | 619 us (6%), 0 | 626 us (25%), 0 | **yes** | **yes** |
| `esp32c6_MuseLab_16MB` | 160 MHz | 4.35 us | 743 us | 935 us (9%), 0 | 934 us (37%), 0 | **yes** | **yes** |
| `esp32c6_WaveShare_4MB` | 160 MHz | 4.33 us | 742 us | 946 us (9%), 0 | 946 us (38%), 0 | **yes** | **yes** |
| `esp32p4v1.3_WaveShare` | 360 MHz | 5.05 us | 61 us | 74 us (1%), 0 | 74 us (3%), 0 | **yes** | **yes** |
| `esp32p4v3.2_WaveShare` | 400 MHz | 3.41 us | 55 us | 65 us (1%), 0 | 65 us (3%), 0 | **yes** | **yes** |
| `rp2350b_SpotPear` | 150 MHz | 0.31 us | -- | -- | -- | not measured: no flight group | not measured: no flight group |
| `rp2350b_WeAct` | 150 MHz | 0.31 us | -- | -- | -- | not measured: no flight group | not measured: no flight group |

| metric | unit | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `host_i7-1185G7_panda` | `rp2350b_SpotPear` | `rp2350b_WeAct` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| meta `cpu_clock_measured` | MHz | 240.000 | 160.001 | 160.000 | 359.999 | 399.998 | -- | 149.999 | 150.000 |
| meta `cores` |  | 1 | 1 | 1 | 2 | 2 | 8 | 2 | 2 |
| cpu `i32_add_xor_shift` | MOPS | 226.664 | 148.071 | 148.067 | 339.737 | 377.645 | 42925.552 | 151.077 | 151.078 |
| cpu `f32_mul_add` | MFLOPS | 4.897 | 3.048 | 3.048 | 330.932 | 368.538 | 18488.197 | 142.906 | 142.907 |
| cpu `f32_add` | ns | 226.084 | 365.173 | 365.182 | 22.362 | 20.076 | 1.922 | 46.682 | 46.682 |
| cpu `f32_div` | ns | 746.175 | 1427.541 | 1427.577 | 55.842 | 50.233 | 5.611 | 160.097 | 160.096 |
| cpu `f32_sin_native` | ns | 3432.900 | 5134.874 | 5121.390 | 212.265 | 188.437 | 7.894 | -- | -- |
| cpu `f32_sin_libm` | ns | 4769.711 | 7399.652 | 7399.859 | 3335.699 | 2979.719 | 9.679 | 3615.058 | 3615.041 |
| cpu `f64_add` | ns | 348.081 | 629.216 | 629.227 | 228.825 | 205.863 | 1.921 | 213.435 | 213.434 |
| cpu `crc32_16k` | MB/s | 21.672 | 14.421 | 14.420 | 32.540 | 39.829 | 584.881 | 19.297 | 19.298 |
| memory `internal_read_64k` | MB/s | 238.759 | 158.864 | 158.859 | 356.677 | 396.820 | -- | 199.893 | 199.903 |
| memory `internal_latency_256k` | ns | -- | 44.580 | 44.581 | 44.375 | 36.438 | -- | 33.889 | 33.889 |
| memory `psram_read_4m` | MB/s | 25.197 | -- | -- | 103.858 | 112.704 | -- | 27.999 | 28.007 |
| memory `psram_copy_4m` | MB/s | -- | -- | -- | 57.116 | 62.089 | -- | 4.676 | 4.674 |
| memory `psram_latency_4m` | ns | 1273.200 | -- | -- | 466.690 | 432.093 | -- | 489.551 | 489.032 |
| codec `row_13_cells` | ns | 22076.993 | 33050.926 | 33238.890 | 14742.646 | 12910.823 | 176.898 | 35758.584 | 35758.412 |
| codec `cc_build_reply` | ns | 93447.042 | 125527.192 | 126825.868 | 75775.270 | 54095.726 | 300.503 | 80973.900 | 80973.095 |
| flight `boot_config_parse` | us | 7022.705 | 9754.406 | 9840.032 | 5684.515 | 4174.812 | 25.957 | -- | -- |
| flight `databoard_read_2_sources` | ns | 322.071 | 565.917 | 565.924 | 214.902 | 185.815 | 2.348 | -- | -- |
| flight `pid_step` | ns | 3102.231 | 4373.527 | 4373.611 | 195.724 | 176.028 | 2.987 | -- | -- |
| flight `attitude_step` | ns | 122875.481 | 176115.488 | 176119.652 | 9474.784 | 8418.731 | 157.396 | -- | -- |
| flight `tick_setting_mean` | us | 142.609 | 248.527 | 238.824 | 24.285 | 21.249 | 0.248 | -- | -- |
| flight `tick_gliding_mean` | us | 168.528 | 313.345 | 325.474 | 24.437 | 21.852 | 0.286 | -- | -- |
| flight `tick_gliding_p99` | us | 409.401 | 726.070 | 738.326 | 60.572 | 55.068 | 0.557 | -- | -- |
| storage `flash_erase_64k_p50` | us | 163242.000 | 217737.000 | 86977.000 | 112016.000 | 100240.000 | -- | 74259.000 | 72930.000 |
| storage `flash_program_256_p50` | us | 678.000 | 876.000 | 391.000 | 548.000 | 499.000 | -- | 409.000 | 413.000 |
| storage `flash_append_frame_p99` | us | 1201.000 | 1344.000 | 1004.000 | 1136.000 | 1195.000 | -- | 582.000 | 584.000 |
| storage `flash_read_64k` | MB/s | 6.585 | 6.234 | 6.284 | 11.772 | 11.951 | -- | -- | -- |
| timing `gptimer_isr_to_task_p50` | us | 2.854 | 4.350 | 4.325 | 5.031 | 3.403 | -- | -- | -- |
| timing `notify_round_trip_same_core_p50` | us | 8.721 | 14.194 | 14.269 | 16.636 | 10.740 | -- | -- | -- |
| timing `notify_round_trip_cross_core_p50` | us | -- | -- | -- | 17.550 | 11.828 | -- | -- | -- |
| timing `mutex_lock_unlock` | ns | 1488.461 | 2536.962 | 2556.557 | 4162.054 | 2259.212 | -- | -- | -- |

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

| probe | `esp32c5_Seeed_XIAO` | `esp32c6_MuseLab_16MB` | `esp32c6_WaveShare_4MB` | `esp32p4v1.3_WaveShare` | `esp32p4v3.2_WaveShare` | `host_i7-1185G7_panda` | `rp2350b_SpotPear` | `rp2350b_WeAct` |
|---|---|---|---|---|---|---|---|---|
| `misa` | 0x40103105 | 0x40903105 | 0x40903105 | 0x40901125 | 0x40903127 | -- | -- | -- |
| `mvendorid` | 0x00000612 | 0x00000612 | 0x00000612 | 0x00000612 | 0x00000612 | -- | -- | -- |
| `marchid` | 0x80000003 | 0x80000002 | 0x80000002 | 0x80000003 | 0x80000003 | -- | -- | -- |
| `mimpid` | 0x00000001 | 0x00000002 | 0x00000002 | 0x00000001 | 0x00000001 | -- | -- | -- |
| `rv_m_mul` | pass | pass | pass | pass | pass | -- | -- | -- |
| `rv_a_amoadd_w` | pass | pass | pass | pass | pass | -- | -- | -- |
| `rv_f_fadd_s` | fail | fail | fail | pass | pass | -- | -- | -- |
| `rv_d_fadd_d` | fail | fail | fail | fail | fail | -- | -- | -- |
| `rv_zba_sh1add` | fail | fail | fail | fail | pass | -- | -- | -- |
| `rv_zbb_cpop` | fail | fail | fail | fail | pass | -- | -- | -- |
| `rv_zbs_bset` | fail | fail | fail | fail | pass | -- | -- | -- |
| `rv_zbc_clmul` | fail | fail | fail | fail | pass | -- | -- | -- |
| `rv_zbkb_pack` | fail | fail | fail | fail | fail | -- | -- | -- |
| `rv_zicond_czero_eqz` | fail | fail | fail | fail | fail | -- | -- | -- |
| `rv_zcb_c_zext_b` | pass | fail | fail | pass | pass | -- | -- | -- |
| `rv_zcmp_push_pop` | pass | fail | fail | pass | pass | -- | -- | -- |
| `internal_ram` | 358 | 461 | 463 | 612 | 611 | -- | 520 | 520 |
| `dma_ram` | 342 | 445 | 447 | 572 | 571 | -- | -- | -- |
| `psram` | pass | fail | fail | pass | pass | -- | pass | pass |
| `flash_id` | 0x852017 | 0x684018 | 0x464016 | 0xc84019 | 0xc84019 | -- | 0x204018 | 0x204018 |
| `flash` | pass | pass | pass | pass | pass | -- | pass | pass |
| `temperature_sensor` | pass | pass | pass | pass | pass | -- | pass | pass |
| `cycle_counter` | pass | pass | pass | pass | pass | -- | pass | pass |
| `flash_4byte_address` | -- | -- | -- | pass | pass | -- | -- | -- |
| `chip_id` | -- | -- | -- | -- | -- | -- | 0x30004927 | 0x30004927 |
| `package` | -- | -- | -- | -- | -- | -- | QFN80 | QFN80 |
| `cpuid` | -- | -- | -- | -- | -- | -- | 0x411fd210 | 0x411fd210 |
| `cores` | -- | -- | -- | -- | -- | -- | 2 | 2 |
| `arm_dsp_simd` | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_single` | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_double` | -- | -- | -- | -- | -- | -- | fail | fail |
| `fpu_divide` | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_sqrt` | -- | -- | -- | -- | -- | -- | pass | pass |
| `fpu_fma` | -- | -- | -- | -- | -- | -- | pass | pass |
| `dcp_f64_in_code` | -- | -- | -- | -- | -- | -- | pass | pass |
| `flash_xip_read` | -- | -- | -- | -- | -- | -- | ebh | ebh |
<!-- coludo_bench: end of the generated part -->
