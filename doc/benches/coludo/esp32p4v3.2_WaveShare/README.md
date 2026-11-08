# coludo_bench: esp32p4v3.2_WaveShare

A WaveShare ESP32-P4-WIFI6 on **silicon v3.2** (CH343 console 5CF7155896, one of the five shelved for the February
v3 build). Its factory app was overwritten by the bench, and it holds the bench now. Built `p4-v3` (rev >= 3.1,
400 MHz, PSRAM at 200 MHz like the v1.3, for a like-for-like row), then, per the probe, `p4-v3-zb`.

- The probe finds `misa` gaining B (and N), and **Zba, Zbb, Zbs and Zbc running** (all trap on v1.3). Zbkb, Zicond
  and D still trap.
- The newest run is the tuned one (`+zcb,+zba,+zbb,+zbs,+zbc`). Against the baseline run of the same day, bit-heavy
  code gains 7-10% (CRC-32, the ring's chunk and block header, sim-link frames, a 16 KB pointer chase), and the control
  tick gains about 2%: it is float-bound.
- Beyond the 400/360 clock ratio, interrupts and task switches got faster: ISR-to-task 3.4 us against 5.0, and a
  same-core notify round trip 10.7 us against 16.6.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T162421_ae25e6b09d5b_p4-v3-zb.csv`](2026-11-08T162421_ae25e6b09d5b_p4-v3-zb.csv) (console: [`2026-11-08T162421_ae25e6b09d5b_p4-v3-zb.log`](2026-11-08T162421_ae25e6b09d5b_p4-v3-zb.log)), board `waveshare_v3.2_5CF7152891`, variant `p4-v3-zb`, commit `ae25e6b09d5b`.

| probe | result | detail |
|---|---|---|
| `misa` | 0x40903127 | abcfimnux |
| `mvendorid` | 0x00000612 |  |
| `marchid` | 0x80000003 |  |
| `mimpid` | 0x00000001 |  |
| `rv_m_mul` | pass | supported |
| `rv_a_amoadd_w` | pass | supported |
| `rv_f_fadd_s` | pass | supported |
| `rv_d_fadd_d` | fail | trapped |
| `rv_zba_sh1add` | pass | supported |
| `rv_zbb_cpop` | pass | supported |
| `rv_zbs_bset` | pass | supported |
| `rv_zbc_clmul` | pass | supported |
| `rv_zbkb_pack` | fail | trapped |
| `rv_zicond_czero_eqz` | fail | trapped |
| `rv_zcb_c_zext_b` | pass | supported |
| `rv_zcmp_push_pop` | pass | supported |
| `internal_ram` | 611 | KB heap |
| `dma_ram` | 571 | KB heap |
| `psram` | pass | 32 MB |
| `flash_id` | 0xc84019 | JEDEC |
| `flash` | pass | 32 MB physical, 32 MB in the image |
| `flash_4byte_address` | pass | a read at 16 MB + 64 KB |
| `temperature_sensor` | pass | on-die |
| `cycle_counter` | pass | 400.0 MHz |

| build and chip | |
|---|---|
| `board` | waveshare_v3.2_5CF7152891  |
| `suite` | 2  |
| `platform` | p4-v3-zb  |
| `mcu` | esp32p4  |
| `commit` | ae25e6b09d5b  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,f,m,zaamo,zalrsc,zba,zbb,zbc,zbkc,zbs,zca,zcb,zicsr,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 18  |
| `chip_revision` | v3.2  |
| `cores` | 2  |
| `chip_features` | 0x00000000  |
| `cpu_mhz_configured` | 400  |
| `mac` | 80:f1:b2:d7:26:c7  |
| `cpu_clock_measured` | 400.000 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 377.768 | MOPS |
| `i32_mul_add` | 377.771 | MOPS |
| `i32_div` | 45.208 | ns |
| `i64_mul` | 52.709 | ns |
| `i64_div` | 120.440 | ns |
| `f32_add` | 20.079 | ns |
| `f32_mul` | 20.076 | ns |
| `f32_div` | 75.314 | ns |
| `f32_mul_add` | 368.374 | MFLOPS |
| `f32_sqrt_libm` | 195.931 | ns |
| `f32_sin_libm` | 2973.644 | ns |
| `f32_atan2_libm` | 271.229 | ns |
| `f32_sqrt_native` | 72.816 | ns |
| `f32_sin_native` | 188.436 | ns |
| `f32_atan2_native` | 460.077 | ns |
| `f32_fma_native` | 684.199 | MFLOPS |
| `f64_add` | 205.848 | ns |
| `f64_mul` | 208.337 | ns |
| `f64_div` | 726.507 | ns |
| `f64_sqrt_libm` | 421.702 | ns |
| `f64_sin_libm` | 3765.038 | ns |
| `f64_sin_native` | 3325.790 | ns |
| `crc32_16k` | 39.824 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 611.269 | KB |
| `internal_heap_free` | 527.394 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 697.650 | MB/s |
| `internal_write_4k` | 1255.789 | MB/s |
| `internal_copy_4k` | 634.519 | MB/s |
| `internal_read_64k` | 704.633 | MB/s |
| `internal_write_64k` | 1264.493 | MB/s |
| `internal_copy_64k` | 413.231 | MB/s |
| `internal_latency_16k` | 5.231 | ns |
| `internal_latency_256k` | 27.739 | ns |
| `psram_offered` | 30720.000 | KB |
| `psram_read_4k` | 697.651 | MB/s |
| `psram_write_4k` | 1255.592 | MB/s |
| `psram_copy_4k` | 635.304 | MB/s |
| `psram_read_64k` | 704.629 | MB/s |
| `psram_write_64k` | 1264.401 | MB/s |
| `psram_copy_64k` | 412.446 | MB/s |
| `psram_read_512k` | 127.337 | MB/s |
| `psram_write_512k` | 90.283 | MB/s |
| `psram_copy_512k` | 62.095 | MB/s |
| `psram_read_4m` | 127.321 | MB/s |
| `psram_write_4m` | 90.225 | MB/s |
| `psram_copy_4m` | 62.077 | MB/s |
| `psram_read_16m` | 127.324 | MB/s |
| `psram_write_16m` | 90.193 | MB/s |
| `psram_latency_16k` | 5.231 | ns |
| `psram_latency_256k` | 427.775 | ns |
| `psram_latency_4m` | 427.114 | ns |
| `psram_latency_16m` | 427.000 | ns |
| `internal_heap_free_end` | 378.374 | KB |
| `internal_heap_lowest` | 228.152 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 12895.435 | ns |
| `wrap_row` | 3085.409 | ns |
| `classify_wrapped_row` | 4405.931 | ns |
| `chunk_200b` | 5738.103 | ns |
| `chunk_200b_decode` | 5218.431 | ns |
| `block_header_encode` | 1935.013 | ns |
| `block_header_decode` | 3097.435 | ns |
| `cc_build_reply` | 53969.005 | ns |
| `cc_parse_command` | 37625.065 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 4246.399 | us |
| `boot_topology` | 805.629 | us |
| `databoard_push` | 97.906 | ns |
| `databoard_read_2_sources` | 185.818 | ns |
| `pid_step` | 175.775 | ns |
| `mixer_mix` | 427.077 | ns |
| `attitude_step` | 8509.870 | ns |
| `sim_link_encode` | 3322.492 | ns |
| `sim_link_decode` | 3895.931 | ns |
| `boot_control_core` | 1516.787 | us |
| `tick_setting_frame_p50` | 28.545 | us |
| `tick_setting_frame_p99` | 37.175 | us |
| `tick_setting_frame_p999` | 41.915 | us |
| `tick_setting_frame_max` | 114.805 | us |
| `tick_setting_frame_mean` | 29.767 | us |
| `tick_setting_between_p50` | 11.327 | us |
| `tick_setting_between_p99` | 19.075 | us |
| `tick_setting_between_p999` | 19.385 | us |
| `tick_setting_between_max` | 25.930 | us |
| `tick_setting_between_mean` | 12.902 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 34.122 | us |
| `tick_boosting_frame_p99` | 40.990 | us |
| `tick_boosting_frame_p999` | 41.000 | us |
| `tick_boosting_frame_max` | 41.065 | us |
| `tick_boosting_frame_mean` | 34.609 | us |
| `tick_boosting_between_p50` | 15.662 | us |
| `tick_boosting_between_p99` | 22.482 | us |
| `tick_boosting_between_p999` | 23.192 | us |
| `tick_boosting_between_max` | 31.222 | us |
| `tick_boosting_between_mean` | 16.430 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 30.545 | us |
| `tick_gliding_frame_p99` | 56.200 | us |
| `tick_gliding_frame_p999` | 63.505 | us |
| `tick_gliding_frame_max` | 70.967 | us |
| `tick_gliding_frame_mean` | 34.484 | us |
| `tick_gliding_between_p50` | 8.850 | us |
| `tick_gliding_between_p99` | 16.940 | us |
| `tick_gliding_between_p999` | 19.532 | us |
| `tick_gliding_between_max` | 23.555 | us |
| `tick_gliding_between_mean` | 9.885 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 30.375 | us |
| `tick_landing_frame_p99` | 53.725 | us |
| `tick_landing_frame_p999` | 55.610 | us |
| `tick_landing_frame_max` | 55.640 | us |
| `tick_landing_frame_mean` | 34.473 | us |
| `tick_landing_between_p50` | 8.802 | us |
| `tick_landing_between_p99` | 16.830 | us |
| `tick_landing_between_p999` | 16.950 | us |
| `tick_landing_between_max` | 17.225 | us |
| `tick_landing_between_mean` | 9.724 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 5.905 | us |
| `tick_done_frame_p99` | 12.805 | us |
| `tick_done_frame_p999` | 13.180 | us |
| `tick_done_frame_max` | 15.315 | us |
| `tick_done_frame_mean` | 6.997 | us |
| `tick_done_between_p50` | 5.902 | us |
| `tick_done_between_p99` | 8.207 | us |
| `tick_done_between_p999` | 8.445 | us |
| `tick_done_between_max` | 11.087 | us |
| `tick_done_between_mean` | 6.318 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 5.622 | us |
| `hitl_publish_p99` | 5.832 | us |
| `hitl_publish_p999` | 12.435 | us |
| `hitl_publish_max` | 15.380 | us |
| `hitl_publish_mean` | 5.575 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | ota_1 | 0x420000 + 0x400000 |
| `flash_erase_64k_p50` | 107336.000 | us |
| `flash_erase_64k_p99` | 131373.000 | us |
| `flash_erase_64k_p999` | 131373.000 | us |
| `flash_erase_64k_max` | 136208.000 | us |
| `flash_erase_64k_mean` | 112729.312 | us |
| `flash_erase_4k_p50` | 23047.000 | us |
| `flash_erase_4k_p99` | 24797.000 | us |
| `flash_erase_4k_p999` | 24797.000 | us |
| `flash_erase_4k_max` | 25004.000 | us |
| `flash_erase_4k_mean` | 23357.375 | us |
| `flash_erase_4k_blank_p50` | 18093.000 | us |
| `flash_erase_4k_blank_p99` | 18832.000 | us |
| `flash_erase_4k_blank_p999` | 18832.000 | us |
| `flash_erase_4k_blank_max` | 18871.000 | us |
| `flash_erase_4k_blank_mean` | 17796.188 | us |
| `flash_program_256_p50` | 533.000 | us |
| `flash_program_256_p99` | 1185.000 | us |
| `flash_program_256_p999` | 1236.000 | us |
| `flash_program_256_max` | 1473.000 | us |
| `flash_program_256_mean` | 549.402 | us |
| `flash_program_rate` | 0.503 | MB/s |
| `flash_append_frame_p50` | 345.000 | us |
| `flash_append_frame_p99` | 1118.000 | us |
| `flash_append_frame_p999` | 1407.000 | us |
| `flash_append_frame_max` | 1416.000 | us |
| `flash_append_frame_mean` | 344.353 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 11.605 | MB/s |
| `flash_read_64k` | 11.953 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.275 | us |
| `gptimer_1khz_lateness_p99` | 0.547 | us |
| `gptimer_1khz_lateness_p999` | 0.552 | us |
| `gptimer_1khz_lateness_max` | 0.552 | us |
| `gptimer_1khz_lateness_mean` | 0.279 | us |
| `gptimer_isr_to_task_p50` | 3.435 | us |
| `gptimer_isr_to_task_p99` | 3.437 | us |
| `gptimer_isr_to_task_p999` | 3.437 | us |
| `gptimer_isr_to_task_max` | 4.347 | us |
| `gptimer_isr_to_task_mean` | 3.432 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 3.725 | us |
| `control_100hz_wake_p99` | 3.835 | us |
| `control_100hz_wake_p999` | 3.840 | us |
| `control_100hz_wake_max` | 4.280 | us |
| `control_100hz_wake_mean` | 3.734 | us |
| `control_100hz_frame_work_p50` | 38.222 | us |
| `control_100hz_frame_work_p99` | 63.730 | us |
| `control_100hz_frame_work_p999` | 64.100 | us |
| `control_100hz_frame_work_max` | 181.330 | us |
| `control_100hz_frame_work_mean` | 42.307 | us |
| `control_100hz_frame_total_p50` | 41.875 | us |
| `control_100hz_frame_total_p99` | 67.425 | us |
| `control_100hz_frame_total_p999` | 67.775 | us |
| `control_100hz_frame_total_max` | 185.610 | us |
| `control_100hz_frame_total_mean` | 45.972 | us |
| `control_100hz_between_work_p50` | 11.757 | us |
| `control_100hz_between_work_p99` | 19.922 | us |
| `control_100hz_between_work_p999` | 19.992 | us |
| `control_100hz_between_work_max` | 24.512 | us |
| `control_100hz_between_work_mean` | 12.576 | us |
| `control_100hz_between_total_p50` | 15.562 | us |
| `control_100hz_between_total_p99` | 23.677 | us |
| `control_100hz_between_total_p999` | 23.792 | us |
| `control_100hz_between_total_max` | 28.312 | us |
| `control_100hz_between_total_mean` | 16.377 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 3.715 | us |
| `control_400hz_wake_p99` | 3.895 | us |
| `control_400hz_wake_p999` | 3.920 | us |
| `control_400hz_wake_max` | 3.920 | us |
| `control_400hz_wake_mean` | 3.728 | us |
| `control_400hz_frame_work_p50` | 38.167 | us |
| `control_400hz_frame_work_p99` | 63.540 | us |
| `control_400hz_frame_work_p999` | 64.020 | us |
| `control_400hz_frame_work_max` | 81.955 | us |
| `control_400hz_frame_work_mean` | 42.024 | us |
| `control_400hz_frame_total_p50` | 41.815 | us |
| `control_400hz_frame_total_p99` | 67.115 | us |
| `control_400hz_frame_total_p999` | 67.685 | us |
| `control_400hz_frame_total_max` | 85.790 | us |
| `control_400hz_frame_total_mean` | 45.671 | us |
| `control_400hz_between_work_p50` | 11.657 | us |
| `control_400hz_between_work_p99` | 19.842 | us |
| `control_400hz_between_work_p999` | 19.962 | us |
| `control_400hz_between_work_max` | 22.672 | us |
| `control_400hz_between_work_mean` | 12.476 | us |
| `control_400hz_between_total_p50` | 15.472 | us |
| `control_400hz_between_total_p99` | 23.597 | us |
| `control_400hz_between_total_p999` | 23.842 | us |
| `control_400hz_between_total_max` | 26.502 | us |
| `control_400hz_between_total_mean` | 16.285 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 10.700 | us |
| `notify_round_trip_same_core_p99` | 15.137 | us |
| `notify_round_trip_same_core_p999` | 15.362 | us |
| `notify_round_trip_same_core_max` | 98.207 | us |
| `notify_round_trip_same_core_mean` | 10.769 | us |
| `notify_round_trip_cross_core_p50` | 11.827 | us |
| `notify_round_trip_cross_core_p99` | 15.002 | us |
| `notify_round_trip_cross_core_p999` | 17.147 | us |
| `notify_round_trip_cross_core_max` | 17.950 | us |
| `notify_round_trip_cross_core_mean` | 11.867 | us |
| `thread_yield` | 3813.273 | ns |
| `atomic_fetch_add` | 27.602 | ns |
| `mutex_lock_unlock` | 2251.791 | ns |
| `esp_timer_read` | 696.281 | ns |
| `cycle_read` | 17.567 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 35.200 | C |
| `die_end` | 36.200 | C |
<!-- coludo_bench: end of the generated part -->
