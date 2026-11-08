# coludo_bench: esp32p4v1.3_WaveShare

The **taster** (WaveShare ESP32-P4-WIFI6, silicon v1.3, CH343 console 5B61091057): the reference board, the one the
fleet flies, built as the flight firmware is (`p4-v1`: 360 MHz, PSRAM at 200 MHz, code executing from PSRAM, the flight
partition table, so its settings and ring stayed; it got its flight firmware back after each run).

- The probe confirms isa.rs's finding of 10-05: M, A, F, Zcb and Zcmp run, while D, Zba, Zbb, Zbs, Zbc, Zbkb and
  Zicond trap.
- Against [avionics-20261005](../../avionics-20261005/README.md), the same board's figures: f32 add 22 ns, a PSRAM miss
  458 ns, PSRAM copy 57 MB/s, a 64 KB erase 110 ms, a 256 B program 551 us, a std Mutex 4.2 us.
- The whole control tick (TMS-8, armed, GLIDING) is 38 us mean and 63 us p99 with a fresh frame, 12 and 20 us between
  frames (suite 1 timed both as one series: 24 us mean). Inside the flight's own pacing, a gptimer ISR waking a
  priority-20 thread on core 1, the ISR-to-done time is 48 us p50 and 76 us p99 with a frame (19 and 28 us between) at
  100 and 400 Hz, with 0 ticks missed. The wake alone is 5.3-5.4 us; the 1 kHz ISR's lateness is 4 cycles p50, the
  cold first ISR its max (0.54 us).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T170142_08a3df0b00db_p4-v1.csv`](2026-11-08T170142_08a3df0b00db_p4-v1.csv) (console: [`2026-11-08T170142_08a3df0b00db_p4-v1.log`](2026-11-08T170142_08a3df0b00db_p4-v1.log)), board `taster`, variant `p4-v1`, commit `08a3df0b00db`.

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
| `suite` | 3  |
| `platform` | p4-v1  |
| `mcu` | esp32p4  |
| `commit` | 08a3df0b00db  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,f,m,zaamo,zalrsc,zca,zcb,zicsr,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 18  |
| `chip_revision` | v1.3  |
| `cores` | 2  |
| `chip_features` | 0x00000000  |
| `cpu_mhz_configured` | 360  |
| `mac` | e8:f6:0a:e0:ec:a4  |
| `cpu_clock_measured` | 359.999 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 339.736 | MOPS |
| `i32_mul_add` | 339.753 | MOPS |
| `i32_div` | 50.252 | ns |
| `i64_mul` | 58.675 | ns |
| `i64_div` | 134.064 | ns |
| `f32_add` | 22.361 | ns |
| `f32_mul` | 22.315 | ns |
| `f32_div` | 83.721 | ns |
| `f32_mul_add` | 330.924 | MFLOPS |
| `f32_sqrt_libm` | 215.006 | ns |
| `f32_sin_libm` | 3346.484 | ns |
| `f32_atan2_libm` | 307.112 | ns |
| `f32_sqrt_native` | 80.940 | ns |
| `f32_sin_native` | 209.489 | ns |
| `f32_atan2_native` | 514.425 | ns |
| `f32_fma_native` | 615.467 | MFLOPS |
| `f64_add` | 228.837 | ns |
| `f64_mul` | 231.902 | ns |
| `f64_div` | 803.564 | ns |
| `f64_sqrt_libm` | 469.416 | ns |
| `f64_sin_libm` | 4180.462 | ns |
| `f64_sin_native` | 3762.118 | ns |
| `crc32_16k` | 32.543 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 612.354 | KB |
| `internal_heap_free` | 526.651 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 1129.845 | MB/s |
| `internal_write_4k` | 1128.056 | MB/s |
| `internal_copy_4k` | 548.417 | MB/s |
| `internal_read_64k` | 1138.472 | MB/s |
| `internal_write_64k` | 1138.610 | MB/s |
| `internal_copy_64k` | 370.266 | MB/s |
| `internal_latency_16k` | 5.818 | ns |
| `internal_latency_256k` | 30.857 | ns |
| `psram_offered` | 30720.000 | KB |
| `psram_read_4k` | 1129.826 | MB/s |
| `psram_write_4k` | 1128.050 | MB/s |
| `psram_copy_4k` | 548.331 | MB/s |
| `psram_read_64k` | 1138.603 | MB/s |
| `psram_write_64k` | 1138.552 | MB/s |
| `psram_copy_64k` | 368.421 | MB/s |
| `psram_read_512k` | 125.934 | MB/s |
| `psram_write_512k` | 87.685 | MB/s |
| `psram_copy_512k` | 56.876 | MB/s |
| `psram_read_4m` | 126.132 | MB/s |
| `psram_write_4m` | 87.664 | MB/s |
| `psram_copy_4m` | 56.912 | MB/s |
| `psram_read_16m` | 126.056 | MB/s |
| `psram_write_16m` | 87.652 | MB/s |
| `psram_latency_16k` | 5.818 | ns |
| `psram_latency_256k` | 458.548 | ns |
| `psram_latency_4m` | 457.795 | ns |
| `psram_latency_16m` | 457.768 | ns |
| `internal_heap_free_end` | 377.659 | KB |
| `internal_heap_lowest` | 227.113 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 14566.463 | ns |
| `wrap_row` | 3646.718 | ns |
| `classify_wrapped_row` | 5139.026 | ns |
| `chunk_200b` | 6941.081 | ns |
| `chunk_200b_decode` | 6376.301 | ns |
| `block_header_encode` | 2279.918 | ns |
| `block_header_decode` | 3615.764 | ns |
| `cc_build_reply` | 76223.533 | ns |
| `cc_parse_command` | 52346.132 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 5723.695 | us |
| `boot_topology` | 974.572 | us |
| `databoard_push` | 108.834 | ns |
| `databoard_read_2_sources` | 214.887 | ns |
| `pid_step` | 195.697 | ns |
| `mixer_mix` | 458.084 | ns |
| `attitude_step` | 9341.070 | ns |
| `sim_link_encode` | 3999.836 | ns |
| `sim_link_decode` | 4604.064 | ns |
| `boot_control_core` | 1831.568 | us |
| `tick_setting_frame_p50` | 31.322 | us |
| `tick_setting_frame_p99` | 45.681 | us |
| `tick_setting_frame_p999` | 48.070 | us |
| `tick_setting_frame_max` | 122.509 | us |
| `tick_setting_frame_mean` | 32.833 | us |
| `tick_setting_between_p50` | 13.203 | us |
| `tick_setting_between_p99` | 22.428 | us |
| `tick_setting_between_p999` | 22.983 | us |
| `tick_setting_between_max` | 30.600 | us |
| `tick_setting_between_mean` | 15.075 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 37.881 | us |
| `tick_boosting_frame_p99` | 46.120 | us |
| `tick_boosting_frame_p999` | 47.481 | us |
| `tick_boosting_frame_max` | 48.097 | us |
| `tick_boosting_frame_mean` | 38.400 | us |
| `tick_boosting_between_p50` | 18.181 | us |
| `tick_boosting_between_p99` | 27.697 | us |
| `tick_boosting_between_p999` | 27.725 | us |
| `tick_boosting_between_max` | 35.520 | us |
| `tick_boosting_between_mean` | 19.077 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 33.125 | us |
| `tick_gliding_frame_p99` | 62.503 | us |
| `tick_gliding_frame_p999` | 71.325 | us |
| `tick_gliding_frame_max` | 78.270 | us |
| `tick_gliding_frame_mean` | 37.759 | us |
| `tick_gliding_between_p50` | 10.489 | us |
| `tick_gliding_between_p99` | 19.550 | us |
| `tick_gliding_between_p999` | 21.644 | us |
| `tick_gliding_between_max` | 21.989 | us |
| `tick_gliding_between_mean` | 11.584 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 33.020 | us |
| `tick_landing_frame_p99` | 62.064 | us |
| `tick_landing_frame_p999` | 63.747 | us |
| `tick_landing_frame_max` | 64.542 | us |
| `tick_landing_frame_mean` | 37.693 | us |
| `tick_landing_between_p50` | 10.400 | us |
| `tick_landing_between_p99` | 19.361 | us |
| `tick_landing_between_p999` | 19.422 | us |
| `tick_landing_between_max` | 22.356 | us |
| `tick_landing_between_mean` | 11.441 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 7.117 | us |
| `tick_done_frame_p99` | 15.950 | us |
| `tick_done_frame_p999` | 16.786 | us |
| `tick_done_frame_max` | 17.381 | us |
| `tick_done_frame_mean` | 8.338 | us |
| `tick_done_between_p50` | 7.017 | us |
| `tick_done_between_p99` | 9.750 | us |
| `tick_done_between_p999` | 12.828 | us |
| `tick_done_between_max` | 15.197 | us |
| `tick_done_between_mean` | 7.456 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 6.256 | us |
| `hitl_publish_p99` | 6.689 | us |
| `hitl_publish_p999` | 14.553 | us |
| `hitl_publish_max` | 14.792 | us |
| `hitl_publish_mean` | 6.253 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | ota_1 | 0x420000 + 0x400000 |
| `flash_erase_64k_p50` | 110008.000 | us |
| `flash_erase_64k_p99` | 117759.000 | us |
| `flash_erase_64k_p999` | 117759.000 | us |
| `flash_erase_64k_max` | 127016.000 | us |
| `flash_erase_64k_mean` | 111523.500 | us |
| `flash_erase_4k_p50` | 26072.000 | us |
| `flash_erase_4k_p99` | 27543.000 | us |
| `flash_erase_4k_p999` | 27543.000 | us |
| `flash_erase_4k_max` | 27807.000 | us |
| `flash_erase_4k_mean` | 26399.375 | us |
| `flash_erase_4k_blank_p50` | 19404.000 | us |
| `flash_erase_4k_blank_p99` | 19995.000 | us |
| `flash_erase_4k_blank_p999` | 19995.000 | us |
| `flash_erase_4k_blank_max` | 20027.000 | us |
| `flash_erase_4k_blank_mean` | 19463.125 | us |
| `flash_program_256_p50` | 551.000 | us |
| `flash_program_256_p99` | 1132.000 | us |
| `flash_program_256_p999` | 1178.000 | us |
| `flash_program_256_max` | 1568.000 | us |
| `flash_program_256_mean` | 567.039 | us |
| `flash_program_rate` | 0.500 | MB/s |
| `flash_append_frame_p50` | 368.000 | us |
| `flash_append_frame_p99` | 1153.000 | us |
| `flash_append_frame_p999` | 1449.000 | us |
| `flash_append_frame_max` | 1503.000 | us |
| `flash_append_frame_mean` | 365.691 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 11.350 | MB/s |
| `flash_read_64k` | 11.737 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.011 | us |
| `gptimer_1khz_lateness_p99` | 0.011 | us |
| `gptimer_1khz_lateness_p999` | 0.011 | us |
| `gptimer_1khz_lateness_max` | 0.536 | us |
| `gptimer_1khz_lateness_mean` | 0.006 | us |
| `gptimer_isr_to_task_p50` | 4.900 | us |
| `gptimer_isr_to_task_p99` | 4.900 | us |
| `gptimer_isr_to_task_p999` | 4.900 | us |
| `gptimer_isr_to_task_max` | 5.853 | us |
| `gptimer_isr_to_task_mean` | 4.900 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 5.347 | us |
| `control_100hz_wake_p99` | 5.486 | us |
| `control_100hz_wake_p999` | 5.531 | us |
| `control_100hz_wake_max` | 6.006 | us |
| `control_100hz_wake_mean` | 5.264 | us |
| `control_100hz_frame_work_p50` | 42.508 | us |
| `control_100hz_frame_work_p99` | 70.809 | us |
| `control_100hz_frame_work_p999` | 71.259 | us |
| `control_100hz_frame_work_max` | 204.909 | us |
| `control_100hz_frame_work_mean` | 47.047 | us |
| `control_100hz_frame_total_p50` | 47.639 | us |
| `control_100hz_frame_total_p99` | 76.022 | us |
| `control_100hz_frame_total_p999` | 76.378 | us |
| `control_100hz_frame_total_max` | 210.914 | us |
| `control_100hz_frame_total_mean` | 52.174 | us |
| `control_100hz_between_work_p50` | 13.114 | us |
| `control_100hz_between_work_p99` | 22.069 | us |
| `control_100hz_between_work_p999` | 22.364 | us |
| `control_100hz_between_work_max` | 28.031 | us |
| `control_100hz_between_work_mean` | 14.056 | us |
| `control_100hz_between_total_p50` | 18.517 | us |
| `control_100hz_between_total_p99` | 27.528 | us |
| `control_100hz_between_total_p999` | 27.817 | us |
| `control_100hz_between_total_max` | 33.383 | us |
| `control_100hz_between_total_mean` | 19.457 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 5.369 | us |
| `control_400hz_wake_p99` | 5.547 | us |
| `control_400hz_wake_p999` | 5.553 | us |
| `control_400hz_wake_max` | 5.564 | us |
| `control_400hz_wake_mean` | 5.344 | us |
| `control_400hz_frame_work_p50` | 42.775 | us |
| `control_400hz_frame_work_p99` | 71.142 | us |
| `control_400hz_frame_work_p999` | 71.464 | us |
| `control_400hz_frame_work_max` | 98.036 | us |
| `control_400hz_frame_work_mean` | 47.061 | us |
| `control_400hz_frame_total_p50` | 48.017 | us |
| `control_400hz_frame_total_p99` | 76.417 | us |
| `control_400hz_frame_total_p999` | 76.734 | us |
| `control_400hz_frame_total_max` | 103.578 | us |
| `control_400hz_frame_total_mean` | 52.298 | us |
| `control_400hz_between_work_p50` | 13.169 | us |
| `control_400hz_between_work_p99` | 22.364 | us |
| `control_400hz_between_work_p999` | 22.514 | us |
| `control_400hz_between_work_max` | 22.731 | us |
| `control_400hz_between_work_mean` | 14.122 | us |
| `control_400hz_between_total_p50` | 18.622 | us |
| `control_400hz_between_total_p99` | 27.811 | us |
| `control_400hz_between_total_p999` | 27.961 | us |
| `control_400hz_between_total_max` | 28.217 | us |
| `control_400hz_between_total_mean` | 19.574 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 16.672 | us |
| `notify_round_trip_same_core_p99` | 22.131 | us |
| `notify_round_trip_same_core_p999` | 22.344 | us |
| `notify_round_trip_same_core_max` | 139.406 | us |
| `notify_round_trip_same_core_mean` | 16.807 | us |
| `notify_round_trip_cross_core_p50` | 17.522 | us |
| `notify_round_trip_cross_core_p99` | 21.556 | us |
| `notify_round_trip_cross_core_p999` | 22.956 | us |
| `notify_round_trip_cross_core_max` | 24.945 | us |
| `notify_round_trip_cross_core_mean` | 17.552 | us |
| `thread_yield` | 5678.600 | ns |
| `atomic_fetch_add` | 30.726 | ns |
| `mutex_lock_unlock` | 4163.313 | ns |
| `esp_timer_read` | 765.847 | ns |
| `cycle_read` | 22.349 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 35.300 | C |
| `die_end` | 36.300 | C |
<!-- coludo_bench: end of the generated part -->
