# coludo_bench: rp2350b_SpotPear

A **SpotPear RP2350B** board (QFN80, chip id c247ca91b321275b from OTP): the same chip as the
[WeAct](../rp2350b_WeAct/README.md), and the same runner and builds (`rp2350b`, then the DCP-tuned `rp2350b-dcp`, the
newest run). PSRAM is not set up by the runner yet (it needs its chip select on the QMI).

- Within 3% of the WeAct on every compute, memory and timing case: the chip decides those. It ran the whole suite,
  the 1000 ring appends included, on its first boot.
- **The flash part differs:** a programmed 4 KB sector erases in 13.0 ms (the WeAct's 10.5) and a 64 KB block in 75 ms
  (73). Reads, programs and the ring's appends match. The bootrom chose the same XIP mode (EBh quad, clkdiv 3).
- The die ran cooler: 27 C against the WeAct's 36 C, on the same bench and suite.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T144828_10fb2fe4d31d_rp2350b-dcp.csv`](2026-11-08T144828_10fb2fe4d31d_rp2350b-dcp.csv) (console: [`2026-11-08T144828_10fb2fe4d31d_rp2350b-dcp.log`](2026-11-08T144828_10fb2fe4d31d_rp2350b-dcp.log)), board `spotpear`, variant `rp2350b-dcp`, commit `10fb2fe4d31d`.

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
| `psram` | fail | not set up by this runner (QMI chip select 1) |
| `flash_xip_read` | ebh | clkdiv 3, M0_TIMING 0x60007203 |
| `temperature_sensor` | pass | ADC input, on-die |
| `cycle_counter` | pass | 150.0 MHz |

| build and chip | |
|---|---|
| `board` | spotpear  |
| `suite` | 1  |
| `platform` | rp2350b-dcp  |
| `mcu` | rp2350  |
| `commit` | 10fb2fe4d31d  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | acquire-release,dsp,fpregs,mclass,thumb-mode,thumb2,v5te,v6,v6k,v6m,v6t2,v7,v8m,v8m.main,vfp2sp  |
| `cores` | 2  |
| `cpu_mhz_configured` | 150  |
| `cpu_clock_measured` | 150.000 MHz |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 151.078 | MOPS |
| `i32_mul_add` | 118.699 | MOPS |
| `i32_div` | 93.373 | ns |
| `i64_mul` | 106.727 | ns |
| `i64_div` | 220.220 | ns |
| `f32_add` | 46.682 | ns |
| `f32_mul` | 46.682 | ns |
| `f32_div` | 160.096 | ns |
| `f32_mul_add` | 142.907 | MFLOPS |
| `f32_sqrt_libm` | 526.919 | ns |
| `f32_sin_libm` | 3615.038 | ns |
| `f32_atan2_libm` | 593.759 | ns |
| `f64_add` | 213.434 | ns |
| `f64_mul` | 326.868 | ns |
| `f64_div` | 1441.477 | ns |
| `f64_sqrt_libm` | 1194.481 | ns |
| `f64_sin_libm` | 4491.413 | ns |
| `crc32_16k` | 19.298 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 198.590 | MB/s |
| `internal_write_4k` | 338.607 | MB/s |
| `internal_copy_4k` | 167.626 | MB/s |
| `internal_read_64k` | 199.881 | MB/s |
| `internal_write_64k` | 342.553 | MB/s |
| `internal_copy_64k` | 171.186 | MB/s |
| `internal_latency_16k` | 33.889 | ns |
| `internal_latency_256k` | 33.889 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 35740.050 | ns |
| `wrap_row` | 8166.704 | ns |
| `classify_wrapped_row` | 12322.986 | ns |
| `chunk_200b` | 12940.096 | ns |
| `chunk_200b_decode` | 10244.103 | ns |
| `block_header_encode` | 4397.923 | ns |
| `block_header_decode` | 7933.449 | ns |
| `cc_build_reply` | 80373.029 | ns |
| `cc_parse_command` | 66966.969 | ns |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | 0x200000 | 256 KB |
| `flash_read_xip_cold` | 22.200 | MB/s |
| `flash_read_xip_warm_16k` | 31.327 | MB/s |
| `flash_read_uncached` | 21.747 | MB/s |
| `flash_erase_64k_p50` | 74789.000 | us |
| `flash_erase_64k_p99` | 74970.000 | us |
| `flash_erase_64k_p999` | 74970.000 | us |
| `flash_erase_64k_max` | 77181.000 | us |
| `flash_erase_64k_mean` | 74977.750 | us |
| `flash_erase_4k_p50` | 12991.000 | us |
| `flash_erase_4k_p99` | 14814.000 | us |
| `flash_erase_4k_p999` | 14814.000 | us |
| `flash_erase_4k_max` | 15854.000 | us |
| `flash_erase_4k_mean` | 13097.562 | us |
| `flash_erase_4k_blank_p50` | 2069.000 | us |
| `flash_erase_4k_blank_p99` | 2098.000 | us |
| `flash_erase_4k_blank_p999` | 2098.000 | us |
| `flash_erase_4k_blank_max` | 2186.000 | us |
| `flash_erase_4k_blank_mean` | 2078.875 | us |
| `flash_program_256_p50` | 406.000 | us |
| `flash_program_256_p99` | 419.000 | us |
| `flash_program_256_p999` | 423.000 | us |
| `flash_program_256_max` | 501.000 | us |
| `flash_program_256_mean` | 409.414 | us |
| `flash_program_rate` | 0.918 | MB/s |
| `flash_append_frame_p50` | 379.000 | us |
| `flash_append_frame_p99` | 581.000 | us |
| `flash_append_frame_p999` | 587.000 | us |
| `flash_append_frame_max` | 657.000 | us |
| `flash_append_frame_mean` | 446.538 | us |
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
| `fifo_round_trip_cross_core_p50` | 0.273 | us |
| `fifo_round_trip_cross_core_p99` | 0.273 | us |
| `fifo_round_trip_cross_core_p999` | 0.273 | us |
| `fifo_round_trip_cross_core_max` | 5.793 | us |
| `fifo_round_trip_cross_core_mean` | 0.275 | us |
| `atomic_fetch_add` | 51.716 | ns |
| `critical_section` | 186.982 | ns |
| `timer_read` | 40.021 | ns |
| `cycle_read` | 26.672 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 25.734 | C |
| `die_end` | 28.075 | C |
<!-- coludo_bench: end of the generated part -->
