# coludo_bench: esp32c6_MuseLab_16MB

A **MuseLab ESP32-C6 dev kit with 16 MB of external flash** (ESP32-C6, QFN40, silicon v0.2, a CH343 on UART0:
5B14061790, the one unit in all three suites). Built `c6-16mb`, its console on UART0 with the native USB as the
secondary output.

- The same chip as the 4 MB WaveShare: the ISA and CSR probe rows are identical, the heap rows 2 KB smaller (461 KB
  internal and 445 DMA against 463 and 447, in all three suites); the cpu figures and the SRAM's read, write and latency
  agree to the third digit (f32 add 365 ns, 508 MB/s), the 400 Hz loop's ISR-to-done is 901 us p99 (893 there), 0
  missed, and the 1 kHz lateness the same flat 5.5 us. The copies (memcpy, not scored) run 4-5% slower here in every
  suite, and the stage ticks differ by up to 11% either way (GLIDING 523 us mean with a fresh frame, 525 there).
- **The flash part is the difference.** Its external JEDEC 0x684018 against the 4 MB board's in-package 0x464016:
  a programmed 64 KB block erases in 210 ms (88), a 4 KB sector in 27 ms (16), a 256 B page programs in 886 us (390),
  the sustained program rate is 0.30 MB/s (0.71), and the ring's append is 509 us p50 (254). Only a blank 4 KB sector
  erases faster (0.71 ms against 2.1), and reads are about the same (6.2 MB/s against 6.3). For the telemetry ring,
  the flash part matters more than the chip.
- Against the C5 (`esp32c5_Seeed_XIAO`, 240 MHz; suite 3, against this board's own run) it stands as the 4 MB board
  does: the C5 is 1.5x on integer, SRAM bandwidth and codec work (the clock exactly), 1.58x on cpu, 1.62x on memory,
  1.33x on flight (1.45x with Zcb); only storage differs, 0.90x here against 0.63x on the 4 MB part. The side-by-side
  is in the [common README](../README.md#the-esp32-c5-against-the-esp32-c6).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T173228_9439d50c0a7e_c6-16mb.csv`](2026-11-08T173228_9439d50c0a7e_c6-16mb.csv) (console: [`2026-11-08T173228_9439d50c0a7e_c6-16mb.log`](2026-11-08T173228_9439d50c0a7e_c6-16mb.log)), board `c6_5B14061790`, variant `c6-16mb`, commit `9439d50c0a7e`.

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
| `suite` | 3  |
| `platform` | c6-16mb  |
| `mcu` | esp32c6  |
| `commit` | 9439d50c0a7e  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,m,zaamo,zalrsc,zca,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 13  |
| `chip_revision` | v0.2  |
| `cores` | 1  |
| `chip_features` | 0x00000052  |
| `cpu_mhz_configured` | 160  |
| `mac` | 98:a3:16:ff:fe:96  |
| `cpu_clock_measured` | 160.001 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 150.937 | MOPS |
| `i32_mul_add` | 148.071 | MOPS |
| `i32_div` | 119.695 | ns |
| `i64_mul` | 126.095 | ns |
| `i64_div` | 303.137 | ns |
| `f32_add` | 365.154 | ns |
| `f32_mul` | 339.447 | ns |
| `f32_div` | 1070.616 | ns |
| `f32_mul_add` | 3.049 | MFLOPS |
| `f32_sqrt_libm` | 724.515 | ns |
| `f32_sin_libm` | 7399.261 | ns |
| `f32_atan2_libm` | 5995.617 | ns |
| `f32_sqrt_native` | 761.980 | ns |
| `f32_sin_native` | 5122.000 | ns |
| `f32_atan2_native` | 10158.527 | ns |
| `f32_fma_native` | 0.975 | MFLOPS |
| `f64_add` | 629.544 | ns |
| `f64_mul` | 554.102 | ns |
| `f64_div` | 2041.404 | ns |
| `f64_sqrt_libm` | 1158.589 | ns |
| `f64_sin_libm` | 9778.182 | ns |
| `f64_sin_native` | 8752.014 | ns |
| `crc32_16k` | 14.421 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 461.945 | KB |
| `internal_heap_free` | 409.902 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 501.753 | MB/s |
| `internal_write_4k` | 500.968 | MB/s |
| `internal_copy_4k` | 230.801 | MB/s |
| `internal_read_64k` | 508.022 | MB/s |
| `internal_write_64k` | 507.973 | MB/s |
| `internal_copy_64k` | 245.647 | MB/s |
| `internal_latency_16k` | 18.880 | ns |
| `internal_latency_256k` | 18.882 | ns |
| `internal_heap_free_end` | 257.043 | KB |
| `internal_heap_lowest` | 142.234 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 33059.139 | ns |
| `wrap_row` | 8957.799 | ns |
| `classify_wrapped_row` | 11863.671 | ns |
| `chunk_200b` | 15692.757 | ns |
| `chunk_200b_decode` | 14600.330 | ns |
| `block_header_encode` | 5182.742 | ns |
| `block_header_decode` | 8703.919 | ns |
| `cc_build_reply` | 125530.725 | ns |
| `cc_parse_command` | 85333.823 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 9752.990 | us |
| `boot_topology` | 1745.967 | us |
| `databoard_push` | 264.206 | ns |
| `databoard_read_2_sources` | 578.417 | ns |
| `pid_step` | 4365.118 | ns |
| `mixer_mix` | 14763.464 | ns |
| `attitude_step` | 176197.701 | ns |
| `sim_link_encode` | 9162.559 | ns |
| `sim_link_decode` | 10947.659 | ns |
| `boot_control_core` | 5518.377 | us |
| `tick_setting_frame_p50` | 463.142 | us |
| `tick_setting_frame_p99` | 611.410 | us |
| `tick_setting_frame_p999` | 623.610 | us |
| `tick_setting_frame_max` | 1246.757 | us |
| `tick_setting_frame_mean` | 476.181 | us |
| `tick_setting_between_p50` | 36.162 | us |
| `tick_setting_between_p99` | 177.999 | us |
| `tick_setting_between_p999` | 179.699 | us |
| `tick_setting_between_max` | 183.118 | us |
| `tick_setting_between_mean` | 62.110 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 547.691 | us |
| `tick_boosting_frame_p99` | 577.491 | us |
| `tick_boosting_frame_p999` | 586.441 | us |
| `tick_boosting_frame_max` | 867.109 | us |
| `tick_boosting_frame_mean` | 548.116 | us |
| `tick_boosting_between_p50` | 129.799 | us |
| `tick_boosting_between_p99` | 140.618 | us |
| `tick_boosting_between_p999` | 146.462 | us |
| `tick_boosting_between_max` | 277.261 | us |
| `tick_boosting_between_mean` | 131.447 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 500.342 | us |
| `tick_gliding_frame_p99` | 682.041 | us |
| `tick_gliding_frame_p999` | 707.197 | us |
| `tick_gliding_frame_max` | 1277.776 | us |
| `tick_gliding_frame_mean` | 522.595 | us |
| `tick_gliding_between_p50` | 56.081 | us |
| `tick_gliding_between_p99` | 93.193 | us |
| `tick_gliding_between_p999` | 97.268 | us |
| `tick_gliding_between_max` | 141.162 | us |
| `tick_gliding_between_mean` | 60.193 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 498.298 | us |
| `tick_landing_frame_p99` | 689.310 | us |
| `tick_landing_frame_p999` | 697.253 | us |
| `tick_landing_frame_max` | 1146.783 | us |
| `tick_landing_frame_mean` | 525.211 | us |
| `tick_landing_between_p50` | 60.118 | us |
| `tick_landing_between_p99` | 97.262 | us |
| `tick_landing_between_p999` | 98.056 | us |
| `tick_landing_between_max` | 99.343 | us |
| `tick_landing_between_mean` | 64.192 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 18.575 | us |
| `tick_done_frame_p99` | 60.887 | us |
| `tick_done_frame_p999` | 102.487 | us |
| `tick_done_frame_max` | 334.561 | us |
| `tick_done_frame_mean` | 24.382 | us |
| `tick_done_between_p50` | 18.456 | us |
| `tick_done_between_p99` | 29.406 | us |
| `tick_done_between_p999` | 36.237 | us |
| `tick_done_between_max` | 37.800 | us |
| `tick_done_between_mean` | 19.783 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 195.912 | us |
| `hitl_publish_p99` | 211.443 | us |
| `hitl_publish_p999` | 258.018 | us |
| `hitl_publish_max` | 266.568 | us |
| `hitl_publish_mean` | 193.450 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x400000 + 0x200000 |
| `flash_erase_64k_p50` | 209892.000 | us |
| `flash_erase_64k_p99` | 216201.000 | us |
| `flash_erase_64k_p999` | 216201.000 | us |
| `flash_erase_64k_max` | 216378.000 | us |
| `flash_erase_64k_mean` | 209877.938 | us |
| `flash_erase_4k_p50` | 27281.000 | us |
| `flash_erase_4k_p99` | 29038.000 | us |
| `flash_erase_4k_p999` | 29038.000 | us |
| `flash_erase_4k_max` | 32171.000 | us |
| `flash_erase_4k_mean` | 27681.562 | us |
| `flash_erase_4k_blank_p50` | 712.000 | us |
| `flash_erase_4k_blank_p99` | 718.000 | us |
| `flash_erase_4k_blank_p999` | 718.000 | us |
| `flash_erase_4k_blank_max` | 719.000 | us |
| `flash_erase_4k_blank_mean` | 712.562 | us |
| `flash_program_256_p50` | 886.000 | us |
| `flash_program_256_p99` | 1548.000 | us |
| `flash_program_256_p999` | 1594.000 | us |
| `flash_program_256_max` | 1602.000 | us |
| `flash_program_256_mean` | 909.898 | us |
| `flash_program_rate` | 0.302 | MB/s |
| `flash_append_frame_p50` | 509.000 | us |
| `flash_append_frame_p99` | 1294.000 | us |
| `flash_append_frame_p999` | 1720.000 | us |
| `flash_append_frame_max` | 1748.000 | us |
| `flash_append_frame_mean` | 526.161 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.092 | MB/s |
| `flash_read_64k` | 6.234 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 5.494 | us |
| `gptimer_1khz_lateness_p99` | 5.500 | us |
| `gptimer_1khz_lateness_p999` | 5.500 | us |
| `gptimer_1khz_lateness_max` | 5.500 | us |
| `gptimer_1khz_lateness_mean` | 5.496 | us |
| `gptimer_isr_to_task_p50` | 4.350 | us |
| `gptimer_isr_to_task_p99` | 4.350 | us |
| `gptimer_isr_to_task_p999` | 4.350 | us |
| `gptimer_isr_to_task_max` | 6.425 | us |
| `gptimer_isr_to_task_mean` | 4.350 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 6.419 | us |
| `control_100hz_wake_p99` | 6.419 | us |
| `control_100hz_wake_p999` | 6.419 | us |
| `control_100hz_wake_max` | 6.419 | us |
| `control_100hz_wake_mean` | 5.383 | us |
| `control_100hz_frame_work_p50` | 718.353 | us |
| `control_100hz_frame_work_p99` | 897.159 | us |
| `control_100hz_frame_work_p999` | 906.965 | us |
| `control_100hz_frame_work_max` | 1543.487 | us |
| `control_100hz_frame_work_mean` | 738.982 | us |
| `control_100hz_frame_total_p50` | 722.697 | us |
| `control_100hz_frame_total_p99` | 901.502 | us |
| `control_100hz_frame_total_p999` | 911.309 | us |
| `control_100hz_frame_total_max` | 1549.906 | us |
| `control_100hz_frame_total_mean` | 743.330 | us |
| `control_100hz_between_work_p50` | 73.850 | us |
| `control_100hz_between_work_p99` | 112.600 | us |
| `control_100hz_between_work_p999` | 115.562 | us |
| `control_100hz_between_work_max` | 156.437 | us |
| `control_100hz_between_work_mean` | 78.230 | us |
| `control_100hz_between_total_p50` | 80.268 | us |
| `control_100hz_between_total_p99` | 119.018 | us |
| `control_100hz_between_total_p999` | 121.981 | us |
| `control_100hz_between_total_max` | 162.856 | us |
| `control_100hz_between_total_mean` | 84.649 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 6.419 | us |
| `control_400hz_wake_p99` | 6.419 | us |
| `control_400hz_wake_p999` | 6.419 | us |
| `control_400hz_wake_max` | 6.419 | us |
| `control_400hz_wake_mean` | 5.382 | us |
| `control_400hz_frame_work_p50` | 720.041 | us |
| `control_400hz_frame_work_p99` | 896.728 | us |
| `control_400hz_frame_work_p999` | 909.502 | us |
| `control_400hz_frame_work_max` | 1549.637 | us |
| `control_400hz_frame_work_mean` | 741.175 | us |
| `control_400hz_frame_total_p50` | 724.384 | us |
| `control_400hz_frame_total_p99` | 901.071 | us |
| `control_400hz_frame_total_p999` | 913.846 | us |
| `control_400hz_frame_total_max` | 1556.056 | us |
| `control_400hz_frame_total_mean` | 745.521 | us |
| `control_400hz_between_work_p50` | 73.837 | us |
| `control_400hz_between_work_p99` | 111.362 | us |
| `control_400hz_between_work_p999` | 117.700 | us |
| `control_400hz_between_work_max` | 156.437 | us |
| `control_400hz_between_work_mean` | 78.175 | us |
| `control_400hz_between_total_p50` | 80.256 | us |
| `control_400hz_between_total_p99` | 117.781 | us |
| `control_400hz_between_total_p999` | 124.118 | us |
| `control_400hz_between_total_max` | 162.856 | us |
| `control_400hz_between_total_mean` | 84.594 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 14.194 | us |
| `notify_round_trip_same_core_p99` | 21.119 | us |
| `notify_round_trip_same_core_p999` | 21.131 | us |
| `notify_round_trip_same_core_max` | 226.443 | us |
| `notify_round_trip_same_core_mean` | 14.334 | us |
| `thread_yield` | 5122.110 | ns |
| `atomic_fetch_add` | 50.450 | ns |
| `mutex_lock_unlock` | 2529.836 | ns |
| `esp_timer_read` | 1032.198 | ns |
| `cycle_read` | 44.091 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 25.700 | C |
| `die_end` | 25.700 | C |
<!-- coludo_bench: end of the generated part -->
