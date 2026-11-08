# coludo_bench: esp32p4v1.3_WaveShare

The **taster** (WaveShare ESP32-P4-WIFI6, silicon v1.3, CH343 console 5B61091057): the reference board, the one the
fleet flies, built as the flight firmware is (`p4-v1`: 360 MHz, PSRAM at 200 MHz, code executing from PSRAM, the flight
partition table, so its settings and ring stayed; it got its flight firmware back after each run).

- The probe confirms isa.rs's finding of 10-05: M, A, F, Zcb and Zcmp run, while D, Zba, Zbb, Zbs, Zbc, Zbkb and Zicond trap.
- Against [avionics-20261005](../../avionics-20261005/README.md), the same board's figures: f32 add 22 ns, a PSRAM miss
  467 ns, PSRAM copy 57 MB/s, a 64 KB erase ~110 ms, a 256 B program ~545 us, a std Mutex 4.2 us.
- The whole control tick (TMS-8, armed, gliding) is 24 us mean, 61 us p99. Inside the flight's own pacing, a gptimer
  ISR waking a priority-20 thread on core 1, the ISR-to-done time is 32 us p50 and 74-80 us p99 at 100 and 400 Hz, with
  0 ticks missed. The wake alone is 5.0 us.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T161450_5c4002f6e223-dirty_p4-v1.csv`](2026-11-08T161450_5c4002f6e223-dirty_p4-v1.csv) (console: [`2026-11-08T161450_5c4002f6e223-dirty_p4-v1.log`](2026-11-08T161450_5c4002f6e223-dirty_p4-v1.log)), board `taster`, variant `p4-v1`, commit `5c4002f6e223-dirty`.

| probe | result | detail |
|---|---|---|
| `misa` | 0x40901125 | acfimux |
| `mvendorid` | 0x00000612 |  |
| `marchid` | 0x80000003 |  |
| `mimpid` | 0x00000001 |  |
| `rv_m_mul` | pass | supported |
| `rv_a_amoadd_w` | pass | supported |
| `rv_f_fadd_s` | pass | supported |
| `rv_d_fadd_d` | fail | trapped |
| `rv_zba_sh1add` | fail | trapped |
| `rv_zbb_cpop` | fail | trapped |
| `rv_zbs_bset` | fail | trapped |
| `rv_zbc_clmul` | fail | trapped |
| `rv_zbkb_pack` | fail | trapped |
| `rv_zicond_czero_eqz` | fail | trapped |
| `rv_zcb_c_zext_b` | pass | supported |
| `rv_zcmp_push_pop` | pass | supported |
| `internal_ram` | 612 | KB heap |
| `dma_ram` | 572 | KB heap |
| `psram` | pass | 32 MB |
| `flash_id` | 0xc84019 | JEDEC |
| `flash` | pass | 32 MB physical, 32 MB in the image |
| `flash_4byte_address` | pass | a read at 16 MB + 64 KB |
| `temperature_sensor` | pass | on-die |
| `cycle_counter` | pass | 360.0 MHz |

| build and chip | |
|---|---|
| `board` | taster  |
| `suite` | 2  |
| `platform` | p4-v1  |
| `mcu` | esp32p4  |
| `commit` | 5c4002f6e223-dirty  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,f,m,zaamo,zalrsc,zca,zcb,zicsr,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 18  |
| `chip_revision` | v1.3  |
| `cores` | 2  |
| `chip_features` | 0x00000000  |
| `cpu_mhz_configured` | 360  |
| `mac` | e8:f6:0a:e0:ec:a4  |
| `cpu_clock_measured` | 360.000 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 339.756 | MOPS |
| `i32_mul_add` | 339.763 | MOPS |
| `i32_div` | 50.252 | ns |
| `i64_mul` | 58.674 | ns |
| `i64_div` | 134.065 | ns |
| `f32_add` | 22.318 | ns |
| `f32_mul` | 22.362 | ns |
| `f32_div` | 83.719 | ns |
| `f32_mul_add` | 330.933 | MFLOPS |
| `f32_sqrt_libm` | 212.231 | ns |
| `f32_sin_libm` | 3338.378 | ns |
| `f32_atan2_libm` | 307.145 | ns |
| `f32_sqrt_native` | 80.945 | ns |
| `f32_sin_native` | 212.274 | ns |
| `f32_atan2_native` | 503.149 | ns |
| `f32_fma_native` | 615.475 | MFLOPS |
| `f64_add` | 229.169 | ns |
| `f64_mul` | 231.904 | ns |
| `f64_div` | 804.021 | ns |
| `f64_sqrt_libm` | 469.416 | ns |
| `f64_sin_libm` | 4150.221 | ns |
| `f64_sin_native` | 3778.433 | ns |
| `crc32_16k` | 32.541 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 612.354 | KB |
| `internal_heap_free` | 526.647 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 626.828 | MB/s |
| `internal_write_4k` | 1128.088 | MB/s |
| `internal_copy_4k` | 546.370 | MB/s |
| `internal_read_64k` | 632.497 | MB/s |
| `internal_write_64k` | 1138.802 | MB/s |
| `internal_copy_64k` | 370.276 | MB/s |
| `internal_latency_16k` | 5.818 | ns |
| `internal_latency_256k` | 30.855 | ns |
| `psram_offered` | 30720.000 | KB |
| `psram_read_4k` | 626.838 | MB/s |
| `psram_write_4k` | 1128.275 | MB/s |
| `psram_copy_4k` | 547.270 | MB/s |
| `psram_read_64k` | 632.500 | MB/s |
| `psram_write_64k` | 1138.794 | MB/s |
| `psram_copy_64k` | 368.436 | MB/s |
| `psram_read_512k` | 117.773 | MB/s |
| `psram_write_512k` | 87.672 | MB/s |
| `psram_copy_512k` | 57.056 | MB/s |
| `psram_read_4m` | 117.773 | MB/s |
| `psram_write_4m` | 87.622 | MB/s |
| `psram_copy_4m` | 57.054 | MB/s |
| `psram_read_16m` | 117.762 | MB/s |
| `psram_write_16m` | 87.608 | MB/s |
| `psram_latency_16k` | 5.818 | ns |
| `psram_latency_256k` | 458.320 | ns |
| `psram_latency_4m` | 457.597 | ns |
| `psram_latency_16m` | 457.538 | ns |
| `internal_heap_free_end` | 377.690 | KB |
| `internal_heap_lowest` | 227.113 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 14846.338 | ns |
| `wrap_row` | 3654.613 | ns |
| `classify_wrapped_row` | 5133.918 | ns |
| `chunk_200b` | 6952.624 | ns |
| `chunk_200b_decode` | 6376.278 | ns |
| `block_header_encode` | 2279.684 | ns |
| `block_header_decode` | 3584.623 | ns |
| `cc_build_reply` | 76734.176 | ns |
| `cc_parse_command` | 53420.642 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 5727.796 | us |
| `boot_topology` | 969.499 | us |
| `databoard_push` | 108.838 | ns |
| `databoard_read_2_sources` | 214.904 | ns |
| `pid_step` | 195.704 | ns |
| `mixer_mix` | 458.158 | ns |
| `attitude_step` | 9423.608 | ns |
| `sim_link_encode` | 3987.596 | ns |
| `sim_link_decode` | 4601.849 | ns |
| `boot_control_core` | 1837.563 | us |
| `tick_setting_frame_p50` | 32.075 | us |
| `tick_setting_frame_p99` | 46.589 | us |
| `tick_setting_frame_p999` | 48.711 | us |
| `tick_setting_frame_max` | 119.608 | us |
| `tick_setting_frame_mean` | 33.540 | us |
| `tick_setting_between_p50` | 13.550 | us |
| `tick_setting_between_p99` | 22.556 | us |
| `tick_setting_between_p999` | 30.872 | us |
| `tick_setting_between_max` | 30.928 | us |
| `tick_setting_between_mean` | 15.398 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 37.978 | us |
| `tick_boosting_frame_p99` | 46.447 | us |
| `tick_boosting_frame_p999` | 47.664 | us |
| `tick_boosting_frame_max` | 47.892 | us |
| `tick_boosting_frame_mean` | 38.661 | us |
| `tick_boosting_between_p50` | 18.178 | us |
| `tick_boosting_between_p99` | 26.472 | us |
| `tick_boosting_between_p999` | 27.736 | us |
| `tick_boosting_between_max` | 33.300 | us |
| `tick_boosting_between_mean` | 18.920 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 33.325 | us |
| `tick_gliding_frame_p99` | 63.158 | us |
| `tick_gliding_frame_p999` | 68.964 | us |
| `tick_gliding_frame_max` | 79.158 | us |
| `tick_gliding_frame_mean` | 37.961 | us |
| `tick_gliding_between_p50` | 10.261 | us |
| `tick_gliding_between_p99` | 19.217 | us |
| `tick_gliding_between_p999` | 21.944 | us |
| `tick_gliding_between_max` | 25.872 | us |
| `tick_gliding_between_mean` | 11.170 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 33.197 | us |
| `tick_landing_frame_p99` | 62.147 | us |
| `tick_landing_frame_p999` | 62.731 | us |
| `tick_landing_frame_max` | 69.058 | us |
| `tick_landing_frame_mean` | 37.960 | us |
| `tick_landing_between_p50` | 10.183 | us |
| `tick_landing_between_p99` | 19.272 | us |
| `tick_landing_between_p999` | 19.350 | us |
| `tick_landing_between_max` | 28.228 | us |
| `tick_landing_between_mean` | 11.147 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 6.767 | us |
| `tick_done_frame_p99` | 14.289 | us |
| `tick_done_frame_p999` | 14.875 | us |
| `tick_done_frame_max` | 16.294 | us |
| `tick_done_frame_mean` | 7.911 | us |
| `tick_done_between_p50` | 6.714 | us |
| `tick_done_between_p99` | 9.161 | us |
| `tick_done_between_p999` | 12.697 | us |
| `tick_done_between_max` | 15.450 | us |
| `tick_done_between_mean` | 7.234 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 6.256 | us |
| `hitl_publish_p99` | 6.639 | us |
| `hitl_publish_p999` | 14.503 | us |
| `hitl_publish_max` | 14.769 | us |
| `hitl_publish_mean` | 6.243 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | ota_1 | 0x420000 + 0x400000 |
| `flash_erase_64k_p50` | 112501.000 | us |
| `flash_erase_64k_p99` | 119379.000 | us |
| `flash_erase_64k_p999` | 119379.000 | us |
| `flash_erase_64k_max` | 119797.000 | us |
| `flash_erase_64k_mean` | 112433.062 | us |
| `flash_erase_4k_p50` | 27464.000 | us |
| `flash_erase_4k_p99` | 28299.000 | us |
| `flash_erase_4k_p999` | 28299.000 | us |
| `flash_erase_4k_max` | 29463.000 | us |
| `flash_erase_4k_mean` | 27629.062 | us |
| `flash_erase_4k_blank_p50` | 20809.000 | us |
| `flash_erase_4k_blank_p99` | 21160.000 | us |
| `flash_erase_4k_blank_p999` | 21160.000 | us |
| `flash_erase_4k_blank_max` | 21545.000 | us |
| `flash_erase_4k_blank_mean` | 20541.062 | us |
| `flash_program_256_p50` | 548.000 | us |
| `flash_program_256_p99` | 1120.000 | us |
| `flash_program_256_p999` | 1176.000 | us |
| `flash_program_256_max` | 1221.000 | us |
| `flash_program_256_mean` | 563.234 | us |
| `flash_program_rate` | 0.510 | MB/s |
| `flash_append_frame_p50` | 369.000 | us |
| `flash_append_frame_p99` | 1136.000 | us |
| `flash_append_frame_p999` | 1463.000 | us |
| `flash_append_frame_max` | 1487.000 | us |
| `flash_append_frame_mean` | 364.890 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 11.379 | MB/s |
| `flash_read_64k` | 11.734 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.242 | us |
| `gptimer_1khz_lateness_p99` | 0.478 | us |
| `gptimer_1khz_lateness_p999` | 0.483 | us |
| `gptimer_1khz_lateness_max` | 0.483 | us |
| `gptimer_1khz_lateness_mean` | 0.241 | us |
| `gptimer_isr_to_task_p50` | 4.975 | us |
| `gptimer_isr_to_task_p99` | 5.031 | us |
| `gptimer_isr_to_task_p999` | 5.031 | us |
| `gptimer_isr_to_task_max` | 5.481 | us |
| `gptimer_isr_to_task_mean` | 4.986 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 5.331 | us |
| `control_100hz_wake_p99` | 5.475 | us |
| `control_100hz_wake_p999` | 5.475 | us |
| `control_100hz_wake_max` | 5.492 | us |
| `control_100hz_wake_mean` | 5.254 | us |
| `control_100hz_frame_work_p50` | 42.697 | us |
| `control_100hz_frame_work_p99` | 71.381 | us |
| `control_100hz_frame_work_p999` | 71.692 | us |
| `control_100hz_frame_work_max` | 200.208 | us |
| `control_100hz_frame_work_mean` | 47.278 | us |
| `control_100hz_frame_total_p50` | 47.828 | us |
| `control_100hz_frame_total_p99` | 76.578 | us |
| `control_100hz_frame_total_p999` | 76.822 | us |
| `control_100hz_frame_total_max` | 205.680 | us |
| `control_100hz_frame_total_mean` | 52.409 | us |
| `control_100hz_between_work_p50` | 13.339 | us |
| `control_100hz_between_work_p99` | 22.278 | us |
| `control_100hz_between_work_p999` | 22.439 | us |
| `control_100hz_between_work_max` | 28.500 | us |
| `control_100hz_between_work_mean` | 14.296 | us |
| `control_100hz_between_total_p50` | 18.747 | us |
| `control_100hz_between_total_p99` | 27.631 | us |
| `control_100hz_between_total_p999` | 27.792 | us |
| `control_100hz_between_total_max` | 33.969 | us |
| `control_100hz_between_total_mean` | 19.672 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 5.353 | us |
| `control_400hz_wake_p99` | 5.503 | us |
| `control_400hz_wake_p999` | 5.519 | us |
| `control_400hz_wake_max` | 5.525 | us |
| `control_400hz_wake_mean` | 5.303 | us |
| `control_400hz_frame_work_p50` | 42.747 | us |
| `control_400hz_frame_work_p99` | 71.358 | us |
| `control_400hz_frame_work_p999` | 71.764 | us |
| `control_400hz_frame_work_max` | 101.881 | us |
| `control_400hz_frame_work_mean` | 47.123 | us |
| `control_400hz_frame_total_p50` | 47.961 | us |
| `control_400hz_frame_total_p99` | 76.478 | us |
| `control_400hz_frame_total_p999` | 76.889 | us |
| `control_400hz_frame_total_max` | 107.367 | us |
| `control_400hz_frame_total_mean` | 52.311 | us |
| `control_400hz_between_work_p50` | 13.306 | us |
| `control_400hz_between_work_p99` | 22.322 | us |
| `control_400hz_between_work_p999` | 22.561 | us |
| `control_400hz_between_work_max` | 22.767 | us |
| `control_400hz_between_work_mean` | 14.228 | us |
| `control_400hz_between_total_p50` | 18.742 | us |
| `control_400hz_between_total_p99` | 27.747 | us |
| `control_400hz_between_total_p999` | 27.947 | us |
| `control_400hz_between_total_max` | 28.264 | us |
| `control_400hz_between_total_mean` | 19.646 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 16.619 | us |
| `notify_round_trip_same_core_p99` | 22.108 | us |
| `notify_round_trip_same_core_p999` | 22.319 | us |
| `notify_round_trip_same_core_max` | 144.842 | us |
| `notify_round_trip_same_core_mean` | 16.754 | us |
| `notify_round_trip_cross_core_p50` | 17.547 | us |
| `notify_round_trip_cross_core_p99` | 21.481 | us |
| `notify_round_trip_cross_core_p999` | 23.103 | us |
| `notify_round_trip_cross_core_max` | 24.964 | us |
| `notify_round_trip_cross_core_mean` | 17.567 | us |
| `thread_yield` | 5550.655 | ns |
| `atomic_fetch_add` | 30.727 | ns |
| `mutex_lock_unlock` | 4156.395 | ns |
| `esp_timer_read` | 756.760 | ns |
| `cycle_read` | 22.347 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 36.300 | C |
| `die_end` | 36.300 | C |
<!-- coludo_bench: end of the generated part -->
