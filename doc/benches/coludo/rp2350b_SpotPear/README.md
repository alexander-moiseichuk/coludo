# coludo_bench: rp2350b_SpotPear

Two **SpotPear RP2350B** units (QFN80, chip ids from OTP): c247ca91b321275b ran suite 1, 32a729db853e4661 suite 3
(no SpotPear run of suite 2 is filed). Each has **8 MB PSRAM on GPIO19** (its schematic's PSRAM CSn) and 16 MB flash:
the same chip, the same flash part (JEDEC 0x204018) and the same PSRAM part (id 0x5D 0x46, an ESP-PSRAM64H) as the
[WeAct](../rp2350b_WeAct/README.md), with the same runner (no_std: no flight group, bare-metal timings) and builds
(`rp2350b`, then the DCP-tuned `rp2350b-dcp`, the newest run).

- On one binary the two boards are one: 034cb53478cb's two builds, here and on the WeAct, agree within 2% on every cpu,
  memory, codec and timing case short of the p99.9 and max tails, and the newest runs' PSRAM to the third digit (read
  30.34 against 30.35 MB/s, write 9.668 against 9.670, copy 4.635 on both, miss 463.4 against 463.1 ns): the chip and
  the parts decide those. The PSRAM search found it on GPIO19 where the WeAct's is on GPIO0, with no build-time setting.
- The cross-check's portable 58 against the WeAct's 56 is the builds', not the boards', all in the codec:
  `cc_parse_command` took 56.7 us in this run (f77623ab4734's DCP build) against 116.8-121.4 us in the five other
  suite-3 runs on both boards, this board's overwrite build of the same commit among them; `classify_wrapped_row`
  13.8 us in both boards' runs of 034cb53478cb's DCP build (the WeAct's newest among them) against 12.3 in the other
  four. The warm 4 KB XIP read moves by build too: 268 MB/s here, 197 in the overwrite build.
- A programmed 4 KB sector erases in 11.7 ms against the WeAct's 10.5 ms, and took 12.9-13.6 ms on c247ca91b321275b in
  suite 1: the same flash part, so unit-to-unit spread of NOR erase, not a different chip (64 KB blocks 74.0 against
  72.2 ms, blank sectors 2.02 against 2.08 ms, 256 B programs 415 against 414 us, cold reads 22.2 MB/s on both).
- The die: c247ca91b321275b ended suite 1 at 27 C against the WeAct's 37 C minutes before; 32a729db853e4661 ends
  suite 3 at 35.6 C against the WeAct's 37.9 C. The 10 C was that unit's, not the design's.
- c247ca91b321275b's first two runs were withdrawn (the board was reset meanwhile) and rerun untouched; the reruns
  matched them. 32a729db853e4661 stayed silent on a hub port and ran on a direct one; its first suite-3 runs refused
  the flash cases over foreign data at 2 MB, then an `rp2350b-overwrite` run erased it (the operator said test
  devices' data may go), and the normal DCP run accepted the bench's own state.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T173908_f77623ab4734_rp2350b-dcp.csv`](2026-11-08T173908_f77623ab4734_rp2350b-dcp.csv) (console: [`2026-11-08T173908_f77623ab4734_rp2350b-dcp.log`](2026-11-08T173908_f77623ab4734_rp2350b-dcp.log)), board `spotpear_32a729db853e4661`, variant `rp2350b-dcp`, commit `f77623ab4734`.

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
| `board` | spotpear_32a729db853e4661  |
| `suite` | 3  |
| `platform` | rp2350b-dcp  |
| `mcu` | rp2350  |
| `commit` | f77623ab4734  |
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
| `i64_mul` | 106.726 | ns |
| `i64_div` | 220.220 | ns |
| `f32_add` | 46.682 | ns |
| `f32_mul` | 46.682 | ns |
| `f32_div` | 146.743 | ns |
| `f32_mul_add` | 142.907 | MFLOPS |
| `f32_sqrt_libm` | 520.214 | ns |
| `f32_sin_libm` | 3614.674 | ns |
| `f32_atan2_libm` | 593.759 | ns |
| `f64_add` | 213.434 | ns |
| `f64_mul` | 326.868 | ns |
| `f64_div` | 1274.654 | ns |
| `f64_sqrt_libm` | 1020.420 | ns |
| `f64_sin_libm` | 4490.008 | ns |
| `crc32_16k` | 19.299 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 524.109 | MB/s |
| `internal_write_4k` | 537.356 | MB/s |
| `internal_copy_4k` | 167.715 | MB/s |
| `internal_read_64k` | 532.702 | MB/s |
| `internal_write_64k` | 547.789 | MB/s |
| `internal_copy_64k` | 171.177 | MB/s |
| `internal_latency_16k` | 13.476 | ns |
| `internal_latency_256k` | 13.472 | ns |
| `psram_offered` | 8192.000 | KB |
| `psram_read_4k` | 429.991 | MB/s |
| `psram_write_4k` | 385.185 | MB/s |
| `psram_copy_4k` | 112.651 | MB/s |
| `psram_read_64k` | 30.416 | MB/s |
| `psram_write_64k` | 9.731 | MB/s |
| `psram_copy_64k` | 4.638 | MB/s |
| `psram_read_512k` | 30.340 | MB/s |
| `psram_write_512k` | 9.666 | MB/s |
| `psram_copy_512k` | 4.642 | MB/s |
| `psram_read_4m` | 30.343 | MB/s |
| `psram_write_4m` | 9.668 | MB/s |
| `psram_copy_4m` | 4.635 | MB/s |
| `psram_latency_16k` | 18.652 | ns |
| `psram_latency_256k` | 463.369 | ns |
| `psram_latency_4m` | 463.434 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 35558.082 | ns |
| `wrap_row` | 8226.707 | ns |
| `classify_wrapped_row` | 12332.183 | ns |
| `chunk_200b` | 12994.684 | ns |
| `chunk_200b_decode` | 10340.825 | ns |
| `block_header_encode` | 4403.901 | ns |
| `block_header_decode` | 7933.425 | ns |
| `cc_build_reply` | 81184.099 | ns |
| `cc_parse_command` | 56740.411 | ns |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | 0x200000 | 256 KB |
| `flash_read_xip_cold` | 22.220 | MB/s |
| `flash_read_xip_warm_4k` | 268.179 | MB/s |
| `flash_read_uncached` | 21.807 | MB/s |
| `flash_erase_64k_p50` | 73999.000 | us |
| `flash_erase_64k_p99` | 74820.000 | us |
| `flash_erase_64k_p999` | 74820.000 | us |
| `flash_erase_64k_max` | 77520.000 | us |
| `flash_erase_64k_mean` | 75057.750 | us |
| `flash_erase_4k_p50` | 11736.000 | us |
| `flash_erase_4k_p99` | 13719.000 | us |
| `flash_erase_4k_p999` | 13719.000 | us |
| `flash_erase_4k_max` | 13727.000 | us |
| `flash_erase_4k_mean` | 12339.500 | us |
| `flash_erase_4k_blank_p50` | 2024.000 | us |
| `flash_erase_4k_blank_p99` | 2067.000 | us |
| `flash_erase_4k_blank_p999` | 2067.000 | us |
| `flash_erase_4k_blank_max` | 2128.000 | us |
| `flash_erase_4k_blank_mean` | 2037.188 | us |
| `flash_program_256_p50` | 415.000 | us |
| `flash_program_256_p99` | 426.000 | us |
| `flash_program_256_p999` | 426.000 | us |
| `flash_program_256_max` | 478.000 | us |
| `flash_program_256_mean` | 415.000 | us |
| `flash_program_rate` | 0.901 | MB/s |
| `flash_append_frame_p50` | 385.000 | us |
| `flash_append_frame_p99` | 587.000 | us |
| `flash_append_frame_p999` | 592.000 | us |
| `flash_append_frame_max` | 675.000 | us |
| `flash_append_frame_mean` | 450.353 | us |
| `flash_frames_intact` | 1.000 | bool |

**timing**

| metric | value | unit |
|---|---:|---|
| `isr_entry_p50` | 0.133 | us |
| `isr_entry_p99` | 0.133 | us |
| `isr_entry_p999` | 0.133 | us |
| `isr_entry_max` | 2.667 | us |
| `isr_entry_mean` | 0.136 | us |
| `timer_1khz_lateness_p50` | 0.000 | us |
| `timer_1khz_lateness_p99` | 0.000 | us |
| `timer_1khz_lateness_p999` | 0.000 | us |
| `timer_1khz_lateness_max` | 5.000 | us |
| `timer_1khz_lateness_mean` | 0.001 | us |
| `timer_isr_to_loop_p50` | 0.307 | us |
| `timer_isr_to_loop_p99` | 0.307 | us |
| `timer_isr_to_loop_p999` | 0.307 | us |
| `timer_isr_to_loop_max` | 2.680 | us |
| `timer_isr_to_loop_mean` | 0.307 | us |
| `timer_1khz_missed` | 0.000 | wakes |
| `fifo_round_trip_cross_core_p50` | 0.267 | us |
| `fifo_round_trip_cross_core_p99` | 0.267 | us |
| `fifo_round_trip_cross_core_p999` | 0.267 | us |
| `fifo_round_trip_cross_core_max` | 5.787 | us |
| `fifo_round_trip_cross_core_mean` | 0.268 | us |
| `atomic_fetch_add` | 51.711 | ns |
| `critical_section` | 186.982 | ns |
| `timer_read` | 40.021 | ns |
| `cycle_read` | 26.672 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 34.629 | C |
| `die_end` | 35.565 | C |
<!-- coludo_bench: end of the generated part -->
