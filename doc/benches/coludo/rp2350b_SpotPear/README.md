# coludo_bench: rp2350b_SpotPear

A **SpotPear RP2350B** board (QFN80, chip id c247ca91b321275b from OTP) with **8 MB PSRAM on GPIO19** (its schematic's
PSRAM CSn) and 16 MB flash: the same chip, the same flash part (JEDEC 0x204018) and the same PSRAM part (id 0x5D 0x46,
an ESP-PSRAM64H) as the [WeAct](../rp2350b_WeAct/README.md), with the same runner and builds (`rp2350b`, then the
DCP-tuned `rp2350b-dcp`, the newest run).

- Within 3% of the WeAct on every compute, memory and timing case, and its PSRAM figures equal to the third digit
  (read 28 MB/s, write 9.6, copy 4.7, miss 489 ns): the chip and the parts decide those. The PSRAM search found it on
  GPIO19 where the WeAct's is on GPIO0, with no build-time setting.
- A programmed 4 KB sector erases in 13.6 ms against the WeAct's 10.5 ms on the same flash part: unit-to-unit spread
  of NOR erase, not a different chip (64 KB blocks 74 against 73 ms; programs and reads equal).
- The die ran cooler: 27 C against the WeAct's 37 C, on the same bench and suite.
- Its first two runs were withdrawn (the board was reset meanwhile) and rerun untouched; the reruns matched them.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T150353_299f4ebc6b4c_rp2350b-dcp.csv`](2026-11-08T150353_299f4ebc6b4c_rp2350b-dcp.csv) (console: [`2026-11-08T150353_299f4ebc6b4c_rp2350b-dcp.log`](2026-11-08T150353_299f4ebc6b4c_rp2350b-dcp.log)), board `spotpear`, variant `rp2350b-dcp`, commit `299f4ebc6b4c`.

| probe | result | detail |
|---|---|---|
| `chip_id` | 0x30004927 | part 0x0004, revision 3 |
| `package` | QFN80 | PACKAGE_SEL 0 (QFN80: RP2350B, 48 GPIO) |
| `cpuid` | 0x411fd210 | part 0xd21 (0xd21 = Cortex-M33), r1p0 |
| `cores` | 2 | Cortex-M33 (and 2 Hazard3 RISC-V, not this build) |
| `arm_dsp_simd` | pass | ID_ISAR3.SIMD 3 |
| `fpu_single` | pass | MVFR0.SP 2 |
| `fpu_double` | fail | MVFR0.DP 0 (the DCP coprocessor is apart) |
| `fpu_divide` | pass | MVFR0.Divide 1 |
| `fpu_sqrt` | pass | MVFR0.Sqrt 1 |
| `fpu_fma` | pass | MVFR1.FMAC 1 |
| `dcp_f64_in_code` | pass | dcp-fast-f64 (f64 add/mul via the DCP) |
| `internal_ram` | 520 | KB SRAM (512 striped + 2 x 4 direct) |
| `flash_xip_read` | ebh | clkdiv 3, M0_TIMING 0x60007203 |
| `flash_id` | 0x204018 | JEDEC |
| `flash` | pass | 16 MB from the JEDEC capacity 0x18 |
| `psram` | pass | 8 MB on GPIO19 (id 0x5d 0x46) |
| `temperature_sensor` | pass | ADC input, on-die |
| `cycle_counter` | pass | 150.0 MHz |

| build and chip | |
|---|---|
| `board` | spotpear  |
| `suite` | 1  |
| `platform` | rp2350b-dcp  |
| `mcu` | rp2350  |
| `commit` | 299f4ebc6b4c  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | acquire-release,dsp,fpregs,mclass,thumb-mode,thumb2,v5te,v6,v6k,v6m,v6t2,v7,v8m,v8m.main,vfp2sp  |
| `cores` | 2  |
| `cpu_mhz_configured` | 150  |
| `cpu_clock_measured` | 149.999 MHz |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 151.077 | MOPS |
| `i32_mul_add` | 118.698 | MOPS |
| `i32_div` | 93.373 | ns |
| `i64_mul` | 106.727 | ns |
| `i64_div` | 220.221 | ns |
| `f32_add` | 46.682 | ns |
| `f32_mul` | 46.682 | ns |
| `f32_div` | 160.097 | ns |
| `f32_mul_add` | 142.906 | MFLOPS |
| `f32_sqrt_libm` | 526.922 | ns |
| `f32_sin_libm` | 3615.058 | ns |
| `f32_atan2_libm` | 593.762 | ns |
| `f64_add` | 213.435 | ns |
| `f64_mul` | 326.870 | ns |
| `f64_div` | 1441.485 | ns |
| `f64_sqrt_libm` | 1195.926 | ns |
| `f64_sin_libm` | 4491.477 | ns |
| `crc32_16k` | 19.297 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 198.589 | MB/s |
| `internal_write_4k` | 338.817 | MB/s |
| `internal_copy_4k` | 167.671 | MB/s |
| `internal_read_64k` | 199.893 | MB/s |
| `internal_write_64k` | 342.584 | MB/s |
| `internal_copy_64k` | 171.181 | MB/s |
| `internal_latency_16k` | 33.889 | ns |
| `internal_latency_256k` | 33.889 | ns |
| `psram_offered` | 8192.000 | KB |
| `psram_read_4k` | 183.469 | MB/s |
| `psram_write_4k` | 296.690 | MB/s |
| `psram_copy_4k` | 131.072 | MB/s |
| `psram_read_64k` | 28.046 | MB/s |
| `psram_write_64k` | 9.706 | MB/s |
| `psram_copy_64k` | 4.673 | MB/s |
| `psram_read_512k` | 27.987 | MB/s |
| `psram_write_512k` | 9.628 | MB/s |
| `psram_copy_512k` | 4.674 | MB/s |
| `psram_read_4m` | 27.999 | MB/s |
| `psram_write_4m` | 9.627 | MB/s |
| `psram_copy_4m` | 4.676 | MB/s |
| `psram_latency_16k` | 48.959 | ns |
| `psram_latency_256k` | 489.209 | ns |
| `psram_latency_4m` | 489.551 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 35758.584 | ns |
| `wrap_row` | 8174.693 | ns |
| `classify_wrapped_row` | 12326.076 | ns |
| `chunk_200b` | 12928.085 | ns |
| `chunk_200b_decode` | 10351.166 | ns |
| `block_header_encode` | 4397.270 | ns |
| `block_header_decode` | 7946.879 | ns |
| `cc_build_reply` | 80973.900 | ns |
| `cc_parse_command` | 114296.217 | ns |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | 0x200000 | 256 KB |
| `flash_read_xip_cold` | 22.272 | MB/s |
| `flash_read_xip_warm_16k` | 30.196 | MB/s |
| `flash_read_uncached` | 21.748 | MB/s |
| `flash_erase_64k_p50` | 74259.000 | us |
| `flash_erase_64k_p99` | 74946.000 | us |
| `flash_erase_64k_p999` | 74946.000 | us |
| `flash_erase_64k_max` | 78336.000 | us |
| `flash_erase_64k_mean` | 75270.250 | us |
| `flash_erase_4k_p50` | 13602.000 | us |
| `flash_erase_4k_p99` | 14746.000 | us |
| `flash_erase_4k_p999` | 14746.000 | us |
| `flash_erase_4k_max` | 16488.000 | us |
| `flash_erase_4k_mean` | 13586.562 | us |
| `flash_erase_4k_blank_p50` | 2074.000 | us |
| `flash_erase_4k_blank_p99` | 2095.000 | us |
| `flash_erase_4k_blank_p999` | 2095.000 | us |
| `flash_erase_4k_blank_max` | 2198.000 | us |
| `flash_erase_4k_blank_mean` | 2080.062 | us |
| `flash_program_256_p50` | 409.000 | us |
| `flash_program_256_p99` | 419.000 | us |
| `flash_program_256_p999` | 424.000 | us |
| `flash_program_256_max` | 500.000 | us |
| `flash_program_256_mean` | 410.168 | us |
| `flash_program_rate` | 0.917 | MB/s |
| `flash_append_frame_p50` | 381.000 | us |
| `flash_append_frame_p99` | 582.000 | us |
| `flash_append_frame_p999` | 588.000 | us |
| `flash_append_frame_max` | 652.000 | us |
| `flash_append_frame_mean` | 447.706 | us |
| `flash_frames_intact` | 1.000 | bool |

**timing**

| metric | value | unit |
|---|---:|---|
| `isr_entry_p50` | 0.133 | us |
| `isr_entry_p99` | 0.133 | us |
| `isr_entry_p999` | 0.133 | us |
| `isr_entry_max` | 2.333 | us |
| `isr_entry_mean` | 0.136 | us |
| `timer_1khz_lateness_p50` | 0.000 | us |
| `timer_1khz_lateness_p99` | 0.000 | us |
| `timer_1khz_lateness_p999` | 0.000 | us |
| `timer_1khz_lateness_max` | 6.000 | us |
| `timer_1khz_lateness_mean` | 0.001 | us |
| `timer_isr_to_loop_p50` | 0.307 | us |
| `timer_isr_to_loop_p99` | 0.307 | us |
| `timer_isr_to_loop_p999` | 0.307 | us |
| `timer_isr_to_loop_max` | 3.480 | us |
| `timer_isr_to_loop_mean` | 0.307 | us |
| `timer_1khz_missed` | 0.000 | wakes |
| `fifo_round_trip_cross_core_p50` | 0.267 | us |
| `fifo_round_trip_cross_core_p99` | 0.267 | us |
| `fifo_round_trip_cross_core_p999` | 0.267 | us |
| `fifo_round_trip_cross_core_max` | 5.787 | us |
| `fifo_round_trip_cross_core_mean` | 0.268 | us |
| `atomic_fetch_add` | 51.712 | ns |
| `critical_section` | 186.983 | ns |
| `timer_read` | 40.010 | ns |
| `cycle_read` | 26.672 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 26.670 | C |
| `die_end` | 27.138 | C |
<!-- coludo_bench: end of the generated part -->
