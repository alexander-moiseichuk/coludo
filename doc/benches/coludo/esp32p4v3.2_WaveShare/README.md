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
The latest run: [`2026-11-08T1300_96d4109d8729.csv`](2026-11-08T1300_96d4109d8729.csv) (console: [`2026-11-08T1300_96d4109d8729.log`](2026-11-08T1300_96d4109d8729.log)), board `waveshare_v3.2_5CF7155896`, variant `p4-v3-zb`, commit `96d4109d8729`.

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
| `board` | waveshare_v3.2_5CF7155896  |
| `suite` | 1  |
| `platform` | p4-v3-zb  |
| `mcu` | esp32p4  |
| `commit` | 96d4109d8729  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,f,m,zaamo,zalrsc,zba,zbb,zbc,zbkc,zbs,zca,zcb,zicsr,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 18  |
| `chip_revision` | v3.2  |
| `cores` | 2  |
| `chip_features` | 0x00000000  |
| `cpu_mhz_configured` | 400  |
| `mac` | e8:f6:0a:e8:a9:a4  |
| `cpu_clock_measured` | 399.998 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 377.645 | MOPS |
| `i32_mul_add` | 377.654 | MOPS |
| `i32_div` | 45.208 | ns |
| `i64_mul` | 52.715 | ns |
| `i64_div` | 120.440 | ns |
| `f32_add` | 20.076 | ns |
| `f32_mul` | 20.076 | ns |
| `f32_div` | 50.233 | ns |
| `f32_mul_add` | 368.538 | MFLOPS |
| `f32_sqrt_libm` | 200.937 | ns |
| `f32_sin_libm` | 2979.719 | ns |
| `f32_atan2_libm` | 271.216 | ns |
| `f32_sqrt_native` | 50.233 | ns |
| `f32_sin_native` | 188.437 | ns |
| `f32_atan2_native` | 461.294 | ns |
| `f32_fma_native` | 684.200 | MFLOPS |
| `f64_add` | 205.863 | ns |
| `f64_mul` | 208.336 | ns |
| `f64_div` | 836.393 | ns |
| `f64_sqrt_libm` | 512.303 | ns |
| `f64_sin_libm` | 3757.867 | ns |
| `f64_sin_native` | 3323.356 | ns |
| `crc32_16k` | 39.829 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 611.284 | KB |
| `internal_heap_free` | 527.409 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 396.115 | MB/s |
| `internal_write_4k` | 396.708 | MB/s |
| `internal_copy_4k` | 636.879 | MB/s |
| `internal_read_64k` | 396.820 | MB/s |
| `internal_write_64k` | 397.922 | MB/s |
| `internal_copy_64k` | 413.342 | MB/s |
| `internal_latency_16k` | 15.276 | ns |
| `internal_latency_256k` | 36.438 | ns |
| `psram_offered` | 30720.000 | KB |
| `psram_read_4k` | 396.112 | MB/s |
| `psram_write_4k` | 396.696 | MB/s |
| `psram_copy_4k` | 636.875 | MB/s |
| `psram_read_64k` | 396.830 | MB/s |
| `psram_write_64k` | 397.924 | MB/s |
| `psram_copy_64k` | 413.257 | MB/s |
| `psram_read_512k` | 112.702 | MB/s |
| `psram_write_512k` | 87.886 | MB/s |
| `psram_copy_512k` | 62.110 | MB/s |
| `psram_read_4m` | 112.704 | MB/s |
| `psram_write_4m` | 87.855 | MB/s |
| `psram_copy_4m` | 62.089 | MB/s |
| `psram_read_16m` | 112.705 | MB/s |
| `psram_write_16m` | 87.855 | MB/s |
| `psram_latency_16k` | 15.276 | ns |
| `psram_latency_256k` | 432.584 | ns |
| `psram_latency_4m` | 432.093 | ns |
| `psram_latency_16m` | 432.052 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 12910.823 | ns |
| `wrap_row` | 3085.803 | ns |
| `classify_wrapped_row` | 4403.190 | ns |
| `chunk_200b` | 5744.886 | ns |
| `chunk_200b_decode` | 5217.662 | ns |
| `block_header_encode` | 1913.683 | ns |
| `block_header_decode` | 3118.250 | ns |
| `cc_build_reply` | 54095.726 | ns |
| `cc_parse_command` | 38174.634 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 4174.812 | us |
| `boot_topology` | 812.618 | us |
| `databoard_push` | 97.908 | ns |
| `databoard_read_2_sources` | 185.815 | ns |
| `pid_step` | 176.028 | ns |
| `mixer_mix` | 427.088 | ns |
| `attitude_step` | 8418.731 | ns |
| `sim_link_encode` | 3322.914 | ns |
| `sim_link_decode` | 3890.824 | ns |
| `boot_flight_loop` | 6503.558 | us |
| `tick_setting_p50` | 26.093 | us |
| `tick_setting_p99` | 36.058 | us |
| `tick_setting_p999` | 43.528 | us |
| `tick_setting_max` | 115.261 | us |
| `tick_setting_mean` | 21.249 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_p50` | 30.965 | us |
| `tick_boosting_p99` | 40.593 | us |
| `tick_boosting_p999` | 40.998 | us |
| `tick_boosting_max` | 43.888 | us |
| `tick_boosting_mean` | 25.352 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_p50` | 19.140 | us |
| `tick_gliding_p99` | 55.068 | us |
| `tick_gliding_p999` | 59.013 | us |
| `tick_gliding_max` | 78.113 | us |
| `tick_gliding_mean` | 21.852 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_p50` | 17.345 | us |
| `tick_landing_p99` | 53.863 | us |
| `tick_landing_p999` | 55.718 | us |
| `tick_landing_max` | 55.978 | us |
| `tick_landing_mean` | 21.950 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_p50` | 5.910 | us |
| `tick_done_p99` | 11.503 | us |
| `tick_done_p999` | 13.140 | us |
| `tick_done_max` | 15.323 | us |
| `tick_done_mean` | 6.612 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 5.425 | us |
| `hitl_publish_p99` | 6.570 | us |
| `hitl_publish_p999` | 12.443 | us |
| `hitl_publish_max` | 14.853 | us |
| `hitl_publish_mean` | 5.436 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | ota_1 | 0x420000 + 0x400000 |
| `flash_erase_64k_p50` | 100240.000 | us |
| `flash_erase_64k_p99` | 113328.000 | us |
| `flash_erase_64k_p999` | 113328.000 | us |
| `flash_erase_64k_max` | 117876.000 | us |
| `flash_erase_64k_mean` | 102288.875 | us |
| `flash_erase_4k_p50` | 23007.000 | us |
| `flash_erase_4k_p99` | 24989.000 | us |
| `flash_erase_4k_p999` | 24989.000 | us |
| `flash_erase_4k_max` | 25018.000 | us |
| `flash_erase_4k_mean` | 23380.188 | us |
| `flash_erase_4k_blank_p50` | 16431.000 | us |
| `flash_erase_4k_blank_p99` | 16808.000 | us |
| `flash_erase_4k_blank_p999` | 16808.000 | us |
| `flash_erase_4k_blank_max` | 17053.000 | us |
| `flash_erase_4k_blank_mean` | 16454.938 | us |
| `flash_program_256_p50` | 499.000 | us |
| `flash_program_256_p99` | 1425.000 | us |
| `flash_program_256_p999` | 1431.000 | us |
| `flash_program_256_max` | 1434.000 | us |
| `flash_program_256_mean` | 520.688 | us |
| `flash_program_rate` | 0.535 | MB/s |
| `flash_append_frame_p50` | 337.000 | us |
| `flash_append_frame_p99` | 1195.000 | us |
| `flash_append_frame_p999` | 1395.000 | us |
| `flash_append_frame_max` | 1448.000 | us |
| `flash_append_frame_mean` | 332.957 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 11.570 | MB/s |
| `flash_read_64k` | 11.951 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.000 | us |
| `gptimer_1khz_lateness_p99` | 0.000 | us |
| `gptimer_1khz_lateness_p999` | 0.000 | us |
| `gptimer_1khz_lateness_max` | 0.000 | us |
| `gptimer_1khz_lateness_mean` | 0.000 | us |
| `gptimer_isr_to_task_p50` | 3.403 | us |
| `gptimer_isr_to_task_p99` | 3.413 | us |
| `gptimer_isr_to_task_p999` | 3.418 | us |
| `gptimer_isr_to_task_max` | 4.193 | us |
| `gptimer_isr_to_task_mean` | 3.368 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 3.635 | us |
| `control_100hz_wake_p99` | 3.763 | us |
| `control_100hz_wake_p999` | 3.793 | us |
| `control_100hz_wake_max` | 3.865 | us |
| `control_100hz_wake_mean` | 3.655 | us |
| `control_100hz_work_p50` | 23.845 | us |
| `control_100hz_work_p99` | 61.850 | us |
| `control_100hz_work_p999` | 63.995 | us |
| `control_100hz_work_max` | 178.358 | us |
| `control_100hz_work_mean` | 27.119 | us |
| `control_100hz_total_p50` | 27.525 | us |
| `control_100hz_total_p99` | 65.448 | us |
| `control_100hz_total_p999` | 67.603 | us |
| `control_100hz_total_max` | 182.223 | us |
| `control_100hz_total_mean` | 30.773 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 3.668 | us |
| `control_400hz_wake_p99` | 3.815 | us |
| `control_400hz_wake_p999` | 3.838 | us |
| `control_400hz_wake_max` | 3.900 | us |
| `control_400hz_wake_mean` | 3.684 | us |
| `control_400hz_work_p50` | 20.978 | us |
| `control_400hz_work_p99` | 61.768 | us |
| `control_400hz_work_p999` | 63.843 | us |
| `control_400hz_work_max` | 113.733 | us |
| `control_400hz_work_mean` | 26.994 | us |
| `control_400hz_total_p50` | 24.750 | us |
| `control_400hz_total_p99` | 65.398 | us |
| `control_400hz_total_p999` | 67.488 | us |
| `control_400hz_total_max` | 117.633 | us |
| `control_400hz_total_mean` | 30.678 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 10.740 | us |
| `notify_round_trip_same_core_p99` | 15.140 | us |
| `notify_round_trip_same_core_p999` | 15.360 | us |
| `notify_round_trip_same_core_max` | 99.090 | us |
| `notify_round_trip_same_core_mean` | 10.797 | us |
| `notify_round_trip_cross_core_p50` | 11.828 | us |
| `notify_round_trip_cross_core_p99` | 15.108 | us |
| `notify_round_trip_cross_core_p999` | 16.983 | us |
| `notify_round_trip_cross_core_max` | 17.758 | us |
| `notify_round_trip_cross_core_mean` | 11.864 | us |
| `thread_yield` | 3824.112 | ns |
| `atomic_fetch_add` | 27.604 | ns |
| `mutex_lock_unlock` | 2259.212 | ns |
| `esp_timer_read` | 703.278 | ns |
| `cycle_read` | 17.567 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 36.900 | C |
| `die_end` | 37.900 | C |
<!-- coludo_bench: end of the generated part -->
