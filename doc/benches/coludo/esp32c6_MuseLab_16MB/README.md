# coludo_bench: esp32c6_MuseLab_16MB

A **MuseLab ESP32-C6 dev kit with 16 MB of external flash** (ESP32-C6, QFN40, silicon v0.2, a CH343 on UART0:
5B14061790). Built `c6-16mb`, its console on UART0 with the native USB as the secondary output.

- The same chip as the 4 MB WaveShare: the probe and every compute, memory and timing figure agree to the third digit
  (f32 add 365 ns, the control tick ~315 us mean, the 400 Hz loop's ISR-to-done 0.93 ms p99, 0 missed).
- **The flash part is the difference.** Its external JEDEC 0x684018 against the 4 MB board's in-package 0x464016:
  a programmed 64 KB block erases in 218 ms (87), a 4 KB sector in 28 ms (16), a 256 B page programs in 876 us (391),
  the sustained program rate is 0.30 MB/s (0.71), and the ring's append is 502 us p50 (254). Reads are the same (6.2
  MB/s). For the telemetry ring, the flash part matters more than the chip.
- Against the C5 (`esp32c5_Seeed_XIAO`, 240 MHz) it stands as the 4 MB board does: the C5 is 1.5x on integer, SRAM
  and codec work (the clock exactly), 1.59x on cpu, 1.39x on flight (1.53x with Zcb). The side-by-side is in the
  [common README](../README.md#the-esp32-c5-against-the-esp32-c6).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T163022_ae25e6b09d5b_c6-16mb.csv`](2026-11-08T163022_ae25e6b09d5b_c6-16mb.csv) (console: [`2026-11-08T163022_ae25e6b09d5b_c6-16mb.log`](2026-11-08T163022_ae25e6b09d5b_c6-16mb.log)), board `c6_5B14061790`, variant `c6-16mb`, commit `ae25e6b09d5b`.

| probe | result | detail |
|---|---|---|
| `misa` | 0x40903105 | acimnux |
| `mvendorid` | 0x00000612 |  |
| `marchid` | 0x80000002 |  |
| `mimpid` | 0x00000002 |  |
| `rv_m_mul` | pass | supported |
| `rv_a_amoadd_w` | pass | supported |
| `rv_f_fadd_s` | fail | trapped |
| `rv_d_fadd_d` | fail | trapped |
| `rv_zba_sh1add` | fail | trapped |
| `rv_zbb_cpop` | fail | trapped |
| `rv_zbs_bset` | fail | trapped |
| `rv_zbc_clmul` | fail | trapped |
| `rv_zbkb_pack` | fail | trapped |
| `rv_zicond_czero_eqz` | fail | trapped |
| `rv_zcb_c_zext_b` | fail | trapped |
| `rv_zcmp_push_pop` | fail | trapped |
| `internal_ram` | 461 | KB heap |
| `dma_ram` | 445 | KB heap |
| `psram` | fail | not in this variant |
| `flash_id` | 0x684018 | JEDEC |
| `flash` | pass | 16 MB physical, 16 MB in the image |
| `temperature_sensor` | pass | on-die |
| `cycle_counter` | pass | 160.0 MHz |

| build and chip | |
|---|---|
| `board` | c6_5B14061790  |
| `suite` | 2  |
| `platform` | c6-16mb  |
| `mcu` | esp32c6  |
| `commit` | ae25e6b09d5b  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,m,zaamo,zalrsc,zca,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 13  |
| `chip_revision` | v0.2  |
| `cores` | 1  |
| `chip_features` | 0x00000052  |
| `cpu_mhz_configured` | 160  |
| `mac` | 98:a3:16:ff:fe:96  |
| `cpu_clock_measured` | 159.998 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 150.935 | MOPS |
| `i32_mul_add` | 148.068 | MOPS |
| `i32_div` | 119.513 | ns |
| `i64_mul` | 126.097 | ns |
| `i64_div` | 303.141 | ns |
| `f32_add` | 365.159 | ns |
| `f32_mul` | 340.204 | ns |
| `f32_div` | 1070.645 | ns |
| `f32_mul_add` | 3.049 | MFLOPS |
| `f32_sqrt_libm` | 730.773 | ns |
| `f32_sin_libm` | 7417.103 | ns |
| `f32_atan2_libm` | 5964.400 | ns |
| `f32_sqrt_native` | 749.707 | ns |
| `f32_sin_native` | 5134.557 | ns |
| `f32_atan2_native` | 10164.938 | ns |
| `f32_fma_native` | 0.972 | MFLOPS |
| `f64_add` | 629.557 | ns |
| `f64_mul` | 553.997 | ns |
| `f64_div` | 2041.442 | ns |
| `f64_sqrt_libm` | 1164.378 | ns |
| `f64_sin_libm` | 9803.337 | ns |
| `f64_sin_native` | 8714.652 | ns |
| `crc32_16k` | 14.420 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 461.945 | KB |
| `internal_heap_free` | 409.902 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 264.059 | MB/s |
| `internal_write_4k` | 500.946 | MB/s |
| `internal_copy_4k` | 230.848 | MB/s |
| `internal_read_64k` | 267.391 | MB/s |
| `internal_write_64k` | 507.964 | MB/s |
| `internal_copy_64k` | 245.643 | MB/s |
| `internal_latency_16k` | 18.885 | ns |
| `internal_latency_256k` | 18.883 | ns |
| `internal_heap_free_end` | 257.043 | KB |
| `internal_heap_lowest` | 142.234 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 33369.333 | ns |
| `wrap_row` | 8586.452 | ns |
| `classify_wrapped_row` | 12473.241 | ns |
| `chunk_200b` | 16943.117 | ns |
| `chunk_200b_decode` | 14602.416 | ns |
| `block_header_encode` | 5171.813 | ns |
| `block_header_decode` | 8360.278 | ns |
| `cc_build_reply` | 124992.273 | ns |
| `cc_parse_command` | 85279.507 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 9780.170 | us |
| `boot_topology` | 1726.432 | us |
| `databoard_push` | 264.211 | ns |
| `databoard_read_2_sources` | 578.432 | ns |
| `pid_step` | 4377.785 | ns |
| `mixer_mix` | 14815.993 | ns |
| `attitude_step` | 176071.187 | ns |
| `sim_link_encode` | 9762.760 | ns |
| `sim_link_decode` | 10321.946 | ns |
| `boot_control_core` | 5610.565 | us |
| `tick_setting_frame_p50` | 433.736 | us |
| `tick_setting_frame_p99` | 580.144 | us |
| `tick_setting_frame_p999` | 594.232 | us |
| `tick_setting_frame_max` | 1239.514 | us |
| `tick_setting_frame_mean` | 444.980 | us |
| `tick_setting_between_p50` | 40.425 | us |
| `tick_setting_between_p99` | 187.565 | us |
| `tick_setting_between_p999` | 194.165 | us |
| `tick_setting_between_max` | 194.427 | us |
| `tick_setting_between_mean` | 66.823 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 550.838 | us |
| `tick_boosting_frame_p99` | 581.432 | us |
| `tick_boosting_frame_p999` | 585.738 | us |
| `tick_boosting_frame_max` | 882.560 | us |
| `tick_boosting_frame_mean` | 552.072 | us |
| `tick_boosting_between_p50` | 129.083 | us |
| `tick_boosting_between_p99` | 141.727 | us |
| `tick_boosting_between_p999` | 142.445 | us |
| `tick_boosting_between_max` | 289.366 | us |
| `tick_boosting_between_mean` | 130.557 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 511.587 | us |
| `tick_gliding_frame_p99` | 687.233 | us |
| `tick_gliding_frame_p999` | 705.421 | us |
| `tick_gliding_frame_max` | 1278.240 | us |
| `tick_gliding_frame_mean` | 532.629 | us |
| `tick_gliding_between_p50` | 58.113 | us |
| `tick_gliding_between_p99` | 93.876 | us |
| `tick_gliding_between_p999` | 104.520 | us |
| `tick_gliding_between_max` | 150.395 | us |
| `tick_gliding_between_mean` | 61.245 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 518.331 | us |
| `tick_landing_frame_p99` | 693.527 | us |
| `tick_landing_frame_p999` | 706.889 | us |
| `tick_landing_frame_max` | 1145.663 | us |
| `tick_landing_frame_mean` | 546.110 | us |
| `tick_landing_between_p50` | 60.069 | us |
| `tick_landing_between_p99` | 95.345 | us |
| `tick_landing_between_p999` | 97.482 | us |
| `tick_landing_between_max` | 98.526 | us |
| `tick_landing_between_mean` | 62.886 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 18.713 | us |
| `tick_done_frame_p99` | 56.126 | us |
| `tick_done_frame_p999` | 96.832 | us |
| `tick_done_frame_max` | 349.317 | us |
| `tick_done_frame_mean` | 24.224 | us |
| `tick_done_between_p50` | 18.606 | us |
| `tick_done_between_p99` | 27.007 | us |
| `tick_done_between_p999` | 32.925 | us |
| `tick_done_between_max` | 35.475 | us |
| `tick_done_between_mean` | 19.813 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 202.171 | us |
| `hitl_publish_p99` | 213.440 | us |
| `hitl_publish_p999` | 237.428 | us |
| `hitl_publish_max` | 264.678 | us |
| `hitl_publish_mean` | 197.858 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x400000 + 0x200000 |
| `flash_erase_64k_p50` | 204301.000 | us |
| `flash_erase_64k_p99` | 216247.000 | us |
| `flash_erase_64k_p999` | 216247.000 | us |
| `flash_erase_64k_max` | 219753.000 | us |
| `flash_erase_64k_mean` | 205662.438 | us |
| `flash_erase_4k_p50` | 27415.000 | us |
| `flash_erase_4k_p99` | 28690.000 | us |
| `flash_erase_4k_p999` | 28690.000 | us |
| `flash_erase_4k_max` | 38889.000 | us |
| `flash_erase_4k_mean` | 28226.375 | us |
| `flash_erase_4k_blank_p50` | 712.000 | us |
| `flash_erase_4k_blank_p99` | 718.000 | us |
| `flash_erase_4k_blank_p999` | 718.000 | us |
| `flash_erase_4k_blank_max` | 718.000 | us |
| `flash_erase_4k_blank_mean` | 712.625 | us |
| `flash_program_256_p50` | 880.000 | us |
| `flash_program_256_p99` | 1731.000 | us |
| `flash_program_256_p999` | 1828.000 | us |
| `flash_program_256_max` | 1892.000 | us |
| `flash_program_256_mean` | 908.773 | us |
| `flash_program_rate` | 0.304 | MB/s |
| `flash_append_frame_p50` | 504.000 | us |
| `flash_append_frame_p99` | 1346.000 | us |
| `flash_append_frame_p999` | 1649.000 | us |
| `flash_append_frame_max` | 1792.000 | us |
| `flash_append_frame_mean` | 521.418 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.092 | MB/s |
| `flash_read_64k` | 6.234 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 3.406 | us |
| `gptimer_1khz_lateness_p99` | 6.744 | us |
| `gptimer_1khz_lateness_p999` | 6.806 | us |
| `gptimer_1khz_lateness_max` | 6.813 | us |
| `gptimer_1khz_lateness_mean` | 3.405 | us |
| `gptimer_isr_to_task_p50` | 4.344 | us |
| `gptimer_isr_to_task_p99` | 4.344 | us |
| `gptimer_isr_to_task_p999` | 4.344 | us |
| `gptimer_isr_to_task_max` | 7.156 | us |
| `gptimer_isr_to_task_mean` | 4.344 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 5.075 | us |
| `control_100hz_wake_p99` | 7.163 | us |
| `control_100hz_wake_p999` | 7.163 | us |
| `control_100hz_wake_max` | 7.163 | us |
| `control_100hz_wake_mean` | 5.755 | us |
| `control_100hz_frame_work_p50` | 733.865 | us |
| `control_100hz_frame_work_p99` | 923.298 | us |
| `control_100hz_frame_work_p999` | 929.761 | us |
| `control_100hz_frame_work_max` | 1534.555 | us |
| `control_100hz_frame_work_mean` | 761.049 | us |
| `control_100hz_frame_total_p50` | 738.215 | us |
| `control_100hz_frame_total_p99` | 927.648 | us |
| `control_100hz_frame_total_p999` | 934.111 | us |
| `control_100hz_frame_total_max` | 1541.718 | us |
| `control_100hz_frame_total_mean` | 765.405 | us |
| `control_100hz_between_work_p50` | 64.032 | us |
| `control_100hz_between_work_p99` | 101.001 | us |
| `control_100hz_between_work_p999` | 103.182 | us |
| `control_100hz_between_work_max` | 149.902 | us |
| `control_100hz_between_work_mean` | 66.506 | us |
| `control_100hz_between_total_p50` | 71.195 | us |
| `control_100hz_between_total_p99` | 108.164 | us |
| `control_100hz_between_total_p999` | 110.345 | us |
| `control_100hz_between_total_max` | 157.064 | us |
| `control_100hz_between_total_mean` | 73.660 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 5.075 | us |
| `control_400hz_wake_p99` | 7.163 | us |
| `control_400hz_wake_p999` | 7.163 | us |
| `control_400hz_wake_max` | 7.163 | us |
| `control_400hz_wake_mean` | 5.756 | us |
| `control_400hz_frame_work_p50` | 740.327 | us |
| `control_400hz_frame_work_p99` | 923.054 | us |
| `control_400hz_frame_work_p999` | 934.198 | us |
| `control_400hz_frame_work_max` | 1542.205 | us |
| `control_400hz_frame_work_mean` | 763.343 | us |
| `control_400hz_frame_total_p50` | 744.677 | us |
| `control_400hz_frame_total_p99` | 927.405 | us |
| `control_400hz_frame_total_p999` | 938.548 | us |
| `control_400hz_frame_total_max` | 1549.368 | us |
| `control_400hz_frame_total_mean` | 767.696 | us |
| `control_400hz_between_work_p50` | 64.013 | us |
| `control_400hz_between_work_p99` | 101.001 | us |
| `control_400hz_between_work_p999` | 103.182 | us |
| `control_400hz_between_work_max` | 149.902 | us |
| `control_400hz_between_work_mean` | 66.398 | us |
| `control_400hz_between_total_p50` | 71.176 | us |
| `control_400hz_between_total_p99` | 108.164 | us |
| `control_400hz_between_total_p999` | 110.345 | us |
| `control_400hz_between_total_max` | 157.064 | us |
| `control_400hz_between_total_mean` | 73.557 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 14.200 | us |
| `notify_round_trip_same_core_p99` | 21.125 | us |
| `notify_round_trip_same_core_p999` | 21.138 | us |
| `notify_round_trip_same_core_max` | 232.203 | us |
| `notify_round_trip_same_core_mean` | 14.343 | us |
| `thread_yield` | 5153.417 | ns |
| `atomic_fetch_add` | 50.344 | ns |
| `mutex_lock_unlock` | 2537.938 | ns |
| `esp_timer_read` | 1032.223 | ns |
| `cycle_read` | 44.108 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 24.700 | C |
| `die_end` | 24.700 | C |
<!-- coludo_bench: end of the generated part -->
