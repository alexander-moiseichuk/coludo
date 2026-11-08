# coludo_bench: esp32p4v3.2_WaveShare

A WaveShare ESP32-P4-WIFI6 on **silicon v3.2**: CH343 console 5CF7155896 (one of the five shelved for the February v3
build) in suite 1, then 5CF7152891, a second unit of the same delivery that probes the same, in suites 2 and 3. The
bench overwrote each one's WaveShare factory demo. Built `p4-v3` (rev >= 3.1, 400 MHz, PSRAM at 200 MHz like the
v1.3, for a like-for-like row), then, per the probe, `p4-v3-zb`.

- The probe finds `misa` gaining B (and N), and **Zba, Zbb, Zbs and Zbc running** (all trap on v1.3). Zbkb, Zicond
  and D still trap.
- The newest run is the tuned one (`+zcb,+zba,+zbb,+zbs,+zbc`). Against suite 3's baseline run (`p4-v3`, 17:24),
  bit-heavy code gains 4-10% (CRC-32, the ring's chunk and block header, sim-link frames) and the ticks between frames
  5-8%, while those with a fresh frame gain 0-1% from SETTING to LANDING: they are float-bound. The mixer loses 4%
  (412 to 428 ns), in every suite. Suite 1's 16% on a 16 KB pointer chase was Zba on its index arithmetic; the
  address chase reads 5.23 ns on both builds.
- Like for like (`p4-v3` against the taster), the cpu group and the SRAM keep the 400/360 clock ratio exactly (1.11x),
  the PSRAM beyond the cache only 1.03-1.07x (a miss 427 ns against 458). Beyond the ratio, interrupts and task
  switches got faster (ISR-to-task 3.4 us against 4.9, a same-core notify round trip 10.7 us against 16.7, a std Mutex
  2.2 us against 4.2), and so did the CC reply and parse and the config parse (1.35-1.41x).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T172641_c9be398253d5_p4-v3-zb.csv`](2026-11-08T172641_c9be398253d5_p4-v3-zb.csv) (console: [`2026-11-08T172641_c9be398253d5_p4-v3-zb.log`](2026-11-08T172641_c9be398253d5_p4-v3-zb.log)), board `waveshare_v3.2_5CF7152891`, variant `p4-v3-zb`, commit `c9be398253d5`.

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
| `suite` | 3  |
| `platform` | p4-v3-zb  |
| `mcu` | esp32p4  |
| `commit` | c9be398253d5  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,f,m,zaamo,zalrsc,zba,zbb,zbc,zbkc,zbs,zca,zcb,zicsr,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 18  |
| `chip_revision` | v3.2  |
| `cores` | 2  |
| `chip_features` | 0x00000000  |
| `cpu_mhz_configured` | 400  |
| `mac` | 80:f1:b2:d7:26:c7  |
| `cpu_clock_measured` | 400.003 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 377.769 | MOPS |
| `i32_mul_add` | 377.774 | MOPS |
| `i32_div` | 45.209 | ns |
| `i64_mul` | 52.709 | ns |
| `i64_div` | 120.441 | ns |
| `f32_add` | 20.079 | ns |
| `f32_mul` | 20.076 | ns |
| `f32_div` | 75.313 | ns |
| `f32_mul_add` | 368.378 | MFLOPS |
| `f32_sqrt_libm` | 190.931 | ns |
| `f32_sin_libm` | 2978.075 | ns |
| `f32_atan2_libm` | 276.230 | ns |
| `f32_sqrt_native` | 72.814 | ns |
| `f32_sin_native` | 190.915 | ns |
| `f32_atan2_native` | 451.906 | ns |
| `f32_fma_native` | 684.196 | MFLOPS |
| `f64_add` | 205.847 | ns |
| `f64_mul` | 208.336 | ns |
| `f64_div` | 726.363 | ns |
| `f64_sqrt_libm` | 421.725 | ns |
| `f64_sin_libm` | 3761.019 | ns |
| `f64_sin_native` | 3334.447 | ns |
| `crc32_16k` | 39.829 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 611.269 | KB |
| `internal_heap_free` | 527.394 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 1256.496 | MB/s |
| `internal_write_4k` | 1255.798 | MB/s |
| `internal_copy_4k` | 636.873 | MB/s |
| `internal_read_64k` | 1264.855 | MB/s |
| `internal_write_64k` | 1264.701 | MB/s |
| `internal_copy_64k` | 413.244 | MB/s |
| `internal_latency_16k` | 5.231 | ns |
| `internal_latency_256k` | 27.744 | ns |
| `psram_offered` | 30720.000 | KB |
| `psram_read_4k` | 1256.642 | MB/s |
| `psram_write_4k` | 1255.578 | MB/s |
| `psram_copy_4k` | 636.759 | MB/s |
| `psram_read_64k` | 1264.852 | MB/s |
| `psram_write_64k` | 1264.500 | MB/s |
| `psram_copy_64k` | 413.242 | MB/s |
| `psram_read_512k` | 134.025 | MB/s |
| `psram_write_512k` | 90.255 | MB/s |
| `psram_copy_512k` | 62.139 | MB/s |
| `psram_read_4m` | 134.030 | MB/s |
| `psram_write_4m` | 90.211 | MB/s |
| `psram_copy_4m` | 62.115 | MB/s |
| `psram_read_16m` | 134.027 | MB/s |
| `psram_write_16m` | 90.194 | MB/s |
| `psram_latency_16k` | 5.231 | ns |
| `psram_latency_256k` | 427.655 | ns |
| `psram_latency_4m` | 427.036 | ns |
| `psram_latency_16m` | 426.867 | ns |
| `internal_heap_free_end` | 378.374 | KB |
| `internal_heap_lowest` | 228.152 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 13015.077 | ns |
| `wrap_row` | 3107.891 | ns |
| `classify_wrapped_row` | 4416.967 | ns |
| `chunk_200b` | 5724.067 | ns |
| `chunk_200b_decode` | 5217.323 | ns |
| `block_header_encode` | 1921.717 | ns |
| `block_header_decode` | 3130.982 | ns |
| `cc_build_reply` | 53599.866 | ns |
| `cc_parse_command` | 37639.741 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 4244.076 | us |
| `boot_topology` | 803.575 | us |
| `databoard_push` | 97.906 | ns |
| `databoard_read_2_sources` | 185.809 | ns |
| `pid_step` | 176.057 | ns |
| `mixer_mix` | 427.680 | ns |
| `attitude_step` | 8389.532 | ns |
| `sim_link_encode` | 3322.458 | ns |
| `sim_link_decode` | 3891.367 | ns |
| `boot_control_core` | 1518.077 | us |
| `tick_setting_frame_p50` | 28.582 | us |
| `tick_setting_frame_p99` | 37.027 | us |
| `tick_setting_frame_p999` | 43.542 | us |
| `tick_setting_frame_max` | 112.674 | us |
| `tick_setting_frame_mean` | 29.793 | us |
| `tick_setting_between_p50` | 11.482 | us |
| `tick_setting_between_p99` | 19.347 | us |
| `tick_setting_between_p999` | 26.212 | us |
| `tick_setting_between_max` | 26.530 | us |
| `tick_setting_between_mean` | 13.120 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 34.130 | us |
| `tick_boosting_frame_p99` | 41.730 | us |
| `tick_boosting_frame_p999` | 42.675 | us |
| `tick_boosting_frame_max` | 43.030 | us |
| `tick_boosting_frame_mean` | 34.688 | us |
| `tick_boosting_between_p50` | 15.645 | us |
| `tick_boosting_between_p99` | 19.590 | us |
| `tick_boosting_between_p999` | 22.220 | us |
| `tick_boosting_between_max` | 30.545 | us |
| `tick_boosting_between_mean` | 16.339 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 30.355 | us |
| `tick_gliding_frame_p99` | 55.415 | us |
| `tick_gliding_frame_p999` | 63.310 | us |
| `tick_gliding_frame_max` | 70.080 | us |
| `tick_gliding_frame_mean` | 34.299 | us |
| `tick_gliding_between_p50` | 9.055 | us |
| `tick_gliding_between_p99` | 17.230 | us |
| `tick_gliding_between_p999` | 19.185 | us |
| `tick_gliding_between_max` | 21.585 | us |
| `tick_gliding_between_mean` | 10.076 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 30.420 | us |
| `tick_landing_frame_p99` | 53.615 | us |
| `tick_landing_frame_p999` | 55.400 | us |
| `tick_landing_frame_max` | 55.425 | us |
| `tick_landing_frame_mean` | 34.347 | us |
| `tick_landing_between_p50` | 9.125 | us |
| `tick_landing_between_p99` | 16.930 | us |
| `tick_landing_between_p999` | 16.985 | us |
| `tick_landing_between_max` | 17.170 | us |
| `tick_landing_between_mean` | 10.062 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 6.222 | us |
| `tick_done_frame_p99` | 12.297 | us |
| `tick_done_frame_p999` | 14.832 | us |
| `tick_done_frame_max` | 18.180 | us |
| `tick_done_frame_mean` | 7.133 | us |
| `tick_done_between_p50` | 6.212 | us |
| `tick_done_between_p99` | 7.997 | us |
| `tick_done_between_p999` | 11.297 | us |
| `tick_done_between_max` | 12.425 | us |
| `tick_done_between_mean` | 6.566 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 5.477 | us |
| `hitl_publish_p99` | 5.762 | us |
| `hitl_publish_p999` | 12.302 | us |
| `hitl_publish_max` | 12.982 | us |
| `hitl_publish_mean` | 5.441 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | ota_1 | 0x420000 + 0x400000 |
| `flash_erase_64k_p50` | 101674.000 | us |
| `flash_erase_64k_p99` | 130738.000 | us |
| `flash_erase_64k_p999` | 130738.000 | us |
| `flash_erase_64k_max` | 131340.000 | us |
| `flash_erase_64k_mean` | 106468.875 | us |
| `flash_erase_4k_p50` | 21928.000 | us |
| `flash_erase_4k_p99` | 24223.000 | us |
| `flash_erase_4k_p999` | 24223.000 | us |
| `flash_erase_4k_max` | 24385.000 | us |
| `flash_erase_4k_mean` | 22178.375 | us |
| `flash_erase_4k_blank_p50` | 16206.000 | us |
| `flash_erase_4k_blank_p99` | 16903.000 | us |
| `flash_erase_4k_blank_p999` | 16903.000 | us |
| `flash_erase_4k_blank_max` | 17277.000 | us |
| `flash_erase_4k_blank_mean` | 16409.125 | us |
| `flash_program_256_p50` | 543.000 | us |
| `flash_program_256_p99` | 1049.000 | us |
| `flash_program_256_p999` | 1400.000 | us |
| `flash_program_256_max` | 1501.000 | us |
| `flash_program_256_mean` | 553.895 | us |
| `flash_program_rate` | 0.492 | MB/s |
| `flash_append_frame_p50` | 349.000 | us |
| `flash_append_frame_p99` | 1159.000 | us |
| `flash_append_frame_p999` | 1322.000 | us |
| `flash_append_frame_max` | 1397.000 | us |
| `flash_append_frame_mean` | 348.877 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 11.612 | MB/s |
| `flash_read_64k` | 11.978 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.010 | us |
| `gptimer_1khz_lateness_p99` | 0.020 | us |
| `gptimer_1khz_lateness_p999` | 0.020 | us |
| `gptimer_1khz_lateness_max` | 0.925 | us |
| `gptimer_1khz_lateness_mean` | 0.015 | us |
| `gptimer_isr_to_task_p50` | 3.410 | us |
| `gptimer_isr_to_task_p99` | 3.420 | us |
| `gptimer_isr_to_task_p999` | 3.420 | us |
| `gptimer_isr_to_task_max` | 3.805 | us |
| `gptimer_isr_to_task_mean` | 3.411 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 3.705 | us |
| `control_100hz_wake_p99` | 3.840 | us |
| `control_100hz_wake_p999` | 3.865 | us |
| `control_100hz_wake_max` | 3.870 | us |
| `control_100hz_wake_mean` | 3.720 | us |
| `control_100hz_frame_work_p50` | 37.827 | us |
| `control_100hz_frame_work_p99` | 69.057 | us |
| `control_100hz_frame_work_p999` | 69.432 | us |
| `control_100hz_frame_work_max` | 186.841 | us |
| `control_100hz_frame_work_mean` | 42.906 | us |
| `control_100hz_frame_total_p50` | 41.467 | us |
| `control_100hz_frame_total_p99` | 72.832 | us |
| `control_100hz_frame_total_p999` | 73.207 | us |
| `control_100hz_frame_total_max` | 190.611 | us |
| `control_100hz_frame_total_mean` | 46.575 | us |
| `control_100hz_between_work_p50` | 11.657 | us |
| `control_100hz_between_work_p99` | 19.752 | us |
| `control_100hz_between_work_p999` | 19.962 | us |
| `control_100hz_between_work_max` | 23.612 | us |
| `control_100hz_between_work_mean` | 12.475 | us |
| `control_100hz_between_total_p50` | 15.447 | us |
| `control_100hz_between_total_p99` | 23.557 | us |
| `control_100hz_between_total_p999` | 23.787 | us |
| `control_100hz_between_total_max` | 27.377 | us |
| `control_100hz_between_total_mean` | 16.248 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 3.735 | us |
| `control_400hz_wake_p99` | 3.805 | us |
| `control_400hz_wake_p999` | 3.835 | us |
| `control_400hz_wake_max` | 3.855 | us |
| `control_400hz_wake_mean` | 3.693 | us |
| `control_400hz_frame_work_p50` | 37.802 | us |
| `control_400hz_frame_work_p99` | 63.347 | us |
| `control_400hz_frame_work_p999` | 63.822 | us |
| `control_400hz_frame_work_max` | 79.527 | us |
| `control_400hz_frame_work_mean` | 41.704 | us |
| `control_400hz_frame_total_p50` | 41.382 | us |
| `control_400hz_frame_total_p99` | 67.037 | us |
| `control_400hz_frame_total_p999` | 67.587 | us |
| `control_400hz_frame_total_max` | 83.382 | us |
| `control_400hz_frame_total_mean` | 45.322 | us |
| `control_400hz_between_work_p50` | 11.707 | us |
| `control_400hz_between_work_p99` | 19.822 | us |
| `control_400hz_between_work_p999` | 19.957 | us |
| `control_400hz_between_work_max` | 21.207 | us |
| `control_400hz_between_work_mean` | 12.502 | us |
| `control_400hz_between_total_p50` | 15.482 | us |
| `control_400hz_between_total_p99` | 23.587 | us |
| `control_400hz_between_total_p999` | 23.742 | us |
| `control_400hz_between_total_max` | 24.992 | us |
| `control_400hz_between_total_mean` | 16.271 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 10.720 | us |
| `notify_round_trip_same_core_p99` | 15.182 | us |
| `notify_round_trip_same_core_p999` | 15.377 | us |
| `notify_round_trip_same_core_max` | 99.734 | us |
| `notify_round_trip_same_core_mean` | 10.791 | us |
| `notify_round_trip_cross_core_p50` | 11.792 | us |
| `notify_round_trip_cross_core_p99` | 15.197 | us |
| `notify_round_trip_cross_core_p999` | 16.382 | us |
| `notify_round_trip_cross_core_max` | 17.890 | us |
| `notify_round_trip_cross_core_mean` | 11.859 | us |
| `thread_yield` | 3812.659 | ns |
| `atomic_fetch_add` | 27.601 | ns |
| `mutex_lock_unlock` | 2244.535 | ns |
| `esp_timer_read` | 701.238 | ns |
| `cycle_read` | 17.567 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 32.200 | C |
| `die_end` | 32.200 | C |
<!-- coludo_bench: end of the generated part -->
