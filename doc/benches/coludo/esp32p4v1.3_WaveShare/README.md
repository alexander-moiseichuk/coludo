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
The latest run: [`2026-11-08T1258_96d4109d8729.csv`](2026-11-08T1258_96d4109d8729.csv) (console: [`2026-11-08T1258_96d4109d8729.log`](2026-11-08T1258_96d4109d8729.log)), board `taster`, variant `p4-v1`, commit `96d4109d8729`.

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
| `suite` | 1  |
| `platform` | p4-v1  |
| `mcu` | esp32p4  |
| `commit` | 96d4109d8729  |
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
| `i32_add_xor_shift` | 339.737 | MOPS |
| `i32_mul_add` | 339.745 | MOPS |
| `i32_div` | 50.255 | ns |
| `i64_mul` | 58.530 | ns |
| `i64_div` | 134.068 | ns |
| `f32_add` | 22.362 | ns |
| `f32_mul` | 22.315 | ns |
| `f32_div` | 55.842 | ns |
| `f32_mul_add` | 330.932 | MFLOPS |
| `f32_sqrt_libm` | 220.629 | ns |
| `f32_sin_libm` | 3335.699 | ns |
| `f32_atan2_libm` | 307.068 | ns |
| `f32_sqrt_native` | 55.844 | ns |
| `f32_sin_native` | 212.265 | ns |
| `f32_atan2_native` | 503.277 | ns |
| `f32_fma_native` | 615.478 | MFLOPS |
| `f64_add` | 228.825 | ns |
| `f64_mul` | 231.898 | ns |
| `f64_div` | 934.122 | ns |
| `f64_sqrt_libm` | 570.483 | ns |
| `f64_sin_libm` | 4147.118 | ns |
| `f64_sin_native` | 3780.198 | ns |
| `crc32_16k` | 32.540 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 612.386 | KB |
| `internal_heap_free` | 526.683 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 356.171 | MB/s |
| `internal_write_4k` | 356.543 | MB/s |
| `internal_copy_4k` | 548.320 | MB/s |
| `internal_read_64k` | 356.677 | MB/s |
| `internal_write_64k` | 357.756 | MB/s |
| `internal_copy_64k` | 370.248 | MB/s |
| `internal_latency_16k` | 19.782 | ns |
| `internal_latency_256k` | 44.375 | ns |
| `psram_offered` | 30720.000 | KB |
| `psram_read_4k` | 356.181 | MB/s |
| `psram_write_4k` | 356.537 | MB/s |
| `psram_copy_4k` | 548.317 | MB/s |
| `psram_read_64k` | 356.693 | MB/s |
| `psram_write_64k` | 357.740 | MB/s |
| `psram_copy_64k` | 368.355 | MB/s |
| `psram_read_512k` | 103.856 | MB/s |
| `psram_write_512k` | 85.017 | MB/s |
| `psram_copy_512k` | 57.115 | MB/s |
| `psram_read_4m` | 103.858 | MB/s |
| `psram_write_4m` | 85.010 | MB/s |
| `psram_copy_4m` | 57.116 | MB/s |
| `psram_read_16m` | 103.853 | MB/s |
| `psram_write_16m` | 84.997 | MB/s |
| `psram_latency_16k` | 19.782 | ns |
| `psram_latency_256k` | 467.127 | ns |
| `psram_latency_4m` | 466.690 | ns |
| `psram_latency_16m` | 466.448 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 14742.646 | ns |
| `wrap_row` | 3630.336 | ns |
| `classify_wrapped_row` | 5160.369 | ns |
| `chunk_200b` | 6952.057 | ns |
| `chunk_200b_decode` | 6376.269 | ns |
| `block_header_encode` | 2287.386 | ns |
| `block_header_decode` | 3602.700 | ns |
| `cc_build_reply` | 75775.270 | ns |
| `cc_parse_command` | 53084.981 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 5684.515 | us |
| `boot_topology` | 973.800 | us |
| `databoard_push` | 108.841 | ns |
| `databoard_read_2_sources` | 214.902 | ns |
| `pid_step` | 195.724 | ns |
| `mixer_mix` | 458.096 | ns |
| `attitude_step` | 9474.784 | ns |
| `sim_link_encode` | 3988.313 | ns |
| `sim_link_decode` | 4597.586 | ns |
| `boot_flight_loop` | 7658.294 | us |
| `tick_setting_p50` | 29.725 | us |
| `tick_setting_p99` | 40.483 | us |
| `tick_setting_p999` | 48.361 | us |
| `tick_setting_max` | 126.878 | us |
| `tick_setting_mean` | 24.285 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_p50` | 34.261 | us |
| `tick_boosting_p99` | 46.195 | us |
| `tick_boosting_p999` | 47.078 | us |
| `tick_boosting_max` | 47.114 | us |
| `tick_boosting_mean` | 28.710 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_p50` | 22.044 | us |
| `tick_gliding_p99` | 60.572 | us |
| `tick_gliding_p999` | 64.572 | us |
| `tick_gliding_max` | 79.195 | us |
| `tick_gliding_mean` | 24.437 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_p50` | 19.236 | us |
| `tick_landing_p99` | 59.378 | us |
| `tick_landing_p999` | 64.756 | us |
| `tick_landing_max` | 70.084 | us |
| `tick_landing_mean` | 24.442 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_p50` | 7.097 | us |
| `tick_done_p99` | 14.011 | us |
| `tick_done_p999` | 16.258 | us |
| `tick_done_max` | 16.864 | us |
| `tick_done_mean` | 7.873 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 6.383 | us |
| `hitl_publish_p99` | 6.681 | us |
| `hitl_publish_p999` | 14.808 | us |
| `hitl_publish_max` | 16.050 | us |
| `hitl_publish_mean` | 6.353 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | ota_1 | 0x420000 + 0x400000 |
| `flash_erase_64k_p50` | 112016.000 | us |
| `flash_erase_64k_p99` | 122891.000 | us |
| `flash_erase_64k_p999` | 122891.000 | us |
| `flash_erase_64k_max` | 128970.000 | us |
| `flash_erase_64k_mean` | 113265.625 | us |
| `flash_erase_4k_p50` | 27453.000 | us |
| `flash_erase_4k_p99` | 29613.000 | us |
| `flash_erase_4k_p999` | 29613.000 | us |
| `flash_erase_4k_max` | 29798.000 | us |
| `flash_erase_4k_mean` | 27816.500 | us |
| `flash_erase_4k_blank_p50` | 20695.000 | us |
| `flash_erase_4k_blank_p99` | 21747.000 | us |
| `flash_erase_4k_blank_p999` | 21747.000 | us |
| `flash_erase_4k_blank_max` | 21773.000 | us |
| `flash_erase_4k_blank_mean` | 20717.812 | us |
| `flash_program_256_p50` | 548.000 | us |
| `flash_program_256_p99` | 1221.000 | us |
| `flash_program_256_p999` | 1234.000 | us |
| `flash_program_256_max` | 1240.000 | us |
| `flash_program_256_mean` | 563.758 | us |
| `flash_program_rate` | 0.511 | MB/s |
| `flash_append_frame_p50` | 376.000 | us |
| `flash_append_frame_p99` | 1136.000 | us |
| `flash_append_frame_p999` | 1446.000 | us |
| `flash_append_frame_max` | 1759.000 | us |
| `flash_append_frame_mean` | 372.969 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 11.358 | MB/s |
| `flash_read_64k` | 11.772 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.000 | us |
| `gptimer_1khz_lateness_p99` | 0.000 | us |
| `gptimer_1khz_lateness_p999` | 0.000 | us |
| `gptimer_1khz_lateness_max` | 0.000 | us |
| `gptimer_1khz_lateness_mean` | 0.000 | us |
| `gptimer_isr_to_task_p50` | 5.031 | us |
| `gptimer_isr_to_task_p99` | 5.053 | us |
| `gptimer_isr_to_task_p999` | 5.053 | us |
| `gptimer_isr_to_task_max` | 6.014 | us |
| `gptimer_isr_to_task_mean` | 4.998 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 5.400 | us |
| `control_100hz_wake_p99` | 5.550 | us |
| `control_100hz_wake_p999` | 5.572 | us |
| `control_100hz_wake_max` | 6.050 | us |
| `control_100hz_wake_mean` | 5.414 | us |
| `control_100hz_work_p50` | 28.075 | us |
| `control_100hz_work_p99` | 68.997 | us |
| `control_100hz_work_p999` | 71.264 | us |
| `control_100hz_work_max` | 189.459 | us |
| `control_100hz_work_mean` | 30.683 | us |
| `control_100hz_total_p50` | 33.586 | us |
| `control_100hz_total_p99` | 74.359 | us |
| `control_100hz_total_p999` | 76.675 | us |
| `control_100hz_total_max` | 195.509 | us |
| `control_100hz_total_mean` | 36.097 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 5.406 | us |
| `control_400hz_wake_p99` | 5.544 | us |
| `control_400hz_wake_p999` | 5.567 | us |
| `control_400hz_wake_max` | 6.111 | us |
| `control_400hz_wake_mean` | 5.380 | us |
| `control_400hz_work_p50` | 26.942 | us |
| `control_400hz_work_p99` | 68.875 | us |
| `control_400hz_work_p999` | 71.159 | us |
| `control_400hz_work_max` | 128.059 | us |
| `control_400hz_work_mean` | 30.522 | us |
| `control_400hz_total_p50` | 32.464 | us |
| `control_400hz_total_p99` | 74.170 | us |
| `control_400hz_total_p999` | 76.486 | us |
| `control_400hz_total_max` | 134.170 | us |
| `control_400hz_total_mean` | 35.902 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 16.636 | us |
| `notify_round_trip_same_core_p99` | 22.119 | us |
| `notify_round_trip_same_core_p999` | 22.347 | us |
| `notify_round_trip_same_core_max` | 144.820 | us |
| `notify_round_trip_same_core_mean` | 16.772 | us |
| `notify_round_trip_cross_core_p50` | 17.550 | us |
| `notify_round_trip_cross_core_p99` | 21.500 | us |
| `notify_round_trip_cross_core_p999` | 23.156 | us |
| `notify_round_trip_cross_core_max` | 24.761 | us |
| `notify_round_trip_cross_core_mean` | 17.564 | us |
| `thread_yield` | 5538.745 | ns |
| `atomic_fetch_add` | 30.721 | ns |
| `mutex_lock_unlock` | 4162.054 | ns |
| `esp_timer_read` | 770.744 | ns |
| `cycle_read` | 22.348 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 34.300 | C |
| `die_end` | 34.300 | C |
<!-- coludo_bench: end of the generated part -->
