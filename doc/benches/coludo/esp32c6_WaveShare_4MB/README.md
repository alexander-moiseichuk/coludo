# coludo_bench: esp32c6_WaveShare_4MB

A **WaveShare ESP32-C6** (ESP32-C6FH4: 4 MB in-package flash, silicon v0.2, USB console DC:1E:D5:96:46:AC): one
RV32IMAC core at 160 MHz, no FPU, 512 KB SRAM, no PSRAM. Built `c6`.

- The probe finds `misa` `acimnux`: M and A run, while F, D, every Zb*, Zicond, Zcb and Zcmp trap. Every float is software.
- f32 add is 365 ns (the P4's 22 ns), mul-add throughput 3 MFLOPS (331), and the attitude filter's step 176 us (9).
  The whole control tick is 325 us mean, 0.74 ms p99.
- **The coludo control loop still holds 400 Hz**: ISR-to-done 161 us p50 and 0.95 ms p99, with 0 missed at both
  100 and 400 Hz. That is under 40% of a 2.5 ms period at p99, the sensors aside. It is a candidate for a defeatured
  coludo; the heap's low-water mark was 152 KB with the TMS-8 config loaded.
- Its flash erases and programs faster than the P4's GD part (64 KB 87 ms, 256 B 391 us) but reads at half the rate.
- Two fixes came from this board: the flight cases now share one parsed config (copies per case ran a 512 KB part out
  of heap), and the ring check regenerates its frames instead of keeping them.
- **Against the C5** (`esp32c5_Seeed_XIAO`, 240 MHz, the same code): the C5 core matches this one per clock in
  integer, SRAM and codec work, so it is 1.5x on those, 1.59x on cpu (software float gains a little more), 1.39x on
  the flight group (1.53x built with the Zcb this core lacks), with the 400 Hz loop at 0.66 ms p99 against 0.95. This
  board keeps 105 KB more SRAM (152 KB left at the lowest against 43). The side-by-side is in the
  [common README](../README.md#the-esp32-c5-against-the-esp32-c6).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T173237_9439d50c0a7e_c6.csv`](2026-11-08T173237_9439d50c0a7e_c6.csv) (console: [`2026-11-08T173237_9439d50c0a7e_c6.log`](2026-11-08T173237_9439d50c0a7e_c6.log)), board `waveshare_c6_dc1ed59646ac`, variant `c6`, commit `9439d50c0a7e`.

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
| `internal_ram` | 463 | KB heap |
| `dma_ram` | 447 | KB heap |
| `psram` | fail | not in this variant |
| `flash_id` | 0x464016 | JEDEC |
| `flash` | pass | 4 MB physical, 4 MB in the image |
| `temperature_sensor` | pass | on-die |
| `cycle_counter` | pass | 160.0 MHz |

| build and chip | |
|---|---|
| `board` | waveshare_c6_dc1ed59646ac  |
| `suite` | 3  |
| `platform` | c6  |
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
| `mac` | dc:1e:d5:ff:fe:96  |
| `cpu_clock_measured` | 160.000 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 150.934 | MOPS |
| `i32_mul_add` | 148.068 | MOPS |
| `i32_div` | 119.698 | ns |
| `i64_mul` | 126.099 | ns |
| `i64_div` | 302.993 | ns |
| `f32_add` | 365.157 | ns |
| `f32_mul` | 339.356 | ns |
| `f32_div` | 1070.652 | ns |
| `f32_mul_add` | 3.052 | MFLOPS |
| `f32_sqrt_libm` | 724.529 | ns |
| `f32_sin_libm` | 7399.497 | ns |
| `f32_atan2_libm` | 5995.740 | ns |
| `f32_sqrt_native` | 762.026 | ns |
| `f32_sin_native` | 5122.329 | ns |
| `f32_atan2_native` | 10158.647 | ns |
| `f32_fma_native` | 0.975 | MFLOPS |
| `f64_add` | 629.555 | ns |
| `f64_mul` | 554.000 | ns |
| `f64_div` | 2041.439 | ns |
| `f64_sqrt_libm` | 1158.143 | ns |
| `f64_sin_libm` | 9778.350 | ns |
| `f64_sin_native` | 8752.229 | ns |
| `crc32_16k` | 14.420 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 463.602 | KB |
| `internal_heap_free` | 411.594 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 501.739 | MB/s |
| `internal_write_4k` | 500.955 | MB/s |
| `internal_copy_4k` | 243.364 | MB/s |
| `internal_read_64k` | 508.008 | MB/s |
| `internal_write_64k` | 507.959 | MB/s |
| `internal_copy_64k` | 256.464 | MB/s |
| `internal_latency_16k` | 18.880 | ns |
| `internal_latency_256k` | 18.878 | ns |
| `internal_heap_free_end` | 258.730 | KB |
| `internal_heap_lowest` | 143.922 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 33244.662 | ns |
| `wrap_row` | 8984.260 | ns |
| `classify_wrapped_row` | 11857.155 | ns |
| `chunk_200b` | 15658.759 | ns |
| `chunk_200b_decode` | 14601.827 | ns |
| `block_header_encode` | 5128.188 | ns |
| `block_header_decode` | 8722.908 | ns |
| `cc_build_reply` | 126802.489 | ns |
| `cc_parse_command` | 86104.717 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 9838.815 | us |
| `boot_topology` | 1770.997 | us |
| `databoard_push` | 264.213 | ns |
| `databoard_read_2_sources` | 578.431 | ns |
| `pid_step` | 4364.988 | ns |
| `mixer_mix` | 14765.548 | ns |
| `attitude_step` | 176204.738 | ns |
| `sim_link_encode` | 9137.873 | ns |
| `sim_link_decode` | 10947.928 | ns |
| `boot_control_core` | 5557.952 | us |
| `tick_setting_frame_p50` | 411.593 | us |
| `tick_setting_frame_p99` | 572.911 | us |
| `tick_setting_frame_p999` | 583.280 | us |
| `tick_setting_frame_max` | 1235.498 | us |
| `tick_setting_frame_mean` | 432.222 | us |
| `tick_setting_between_p50` | 36.112 | us |
| `tick_setting_between_p99` | 188.837 | us |
| `tick_setting_between_p999` | 195.537 | us |
| `tick_setting_between_max` | 197.812 | us |
| `tick_setting_between_mean` | 63.825 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 542.630 | us |
| `tick_boosting_frame_p99` | 574.386 | us |
| `tick_boosting_frame_p999` | 583.405 | us |
| `tick_boosting_frame_max` | 878.161 | us |
| `tick_boosting_frame_mean` | 544.000 | us |
| `tick_boosting_between_p50` | 122.162 | us |
| `tick_boosting_between_p99` | 145.981 | us |
| `tick_boosting_between_p999` | 146.456 | us |
| `tick_boosting_between_max` | 295.987 | us |
| `tick_boosting_between_mean` | 126.782 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 508.149 | us |
| `tick_gliding_frame_p99` | 684.199 | us |
| `tick_gliding_frame_p999` | 712.967 | us |
| `tick_gliding_frame_max` | 1307.785 | us |
| `tick_gliding_frame_mean` | 525.374 | us |
| `tick_gliding_between_p50` | 64.812 | us |
| `tick_gliding_between_p99` | 103.500 | us |
| `tick_gliding_between_p999` | 110.262 | us |
| `tick_gliding_between_max` | 156.656 | us |
| `tick_gliding_between_mean` | 67.454 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 520.505 | us |
| `tick_landing_frame_p99` | 698.055 | us |
| `tick_landing_frame_p999` | 698.755 | us |
| `tick_landing_frame_max` | 1124.985 | us |
| `tick_landing_frame_mean` | 533.828 | us |
| `tick_landing_between_p50` | 63.575 | us |
| `tick_landing_between_p99` | 100.262 | us |
| `tick_landing_between_p999` | 101.612 | us |
| `tick_landing_between_max` | 102.287 | us |
| `tick_landing_between_mean` | 65.277 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 18.587 | us |
| `tick_done_frame_p99` | 56.200 | us |
| `tick_done_frame_p999` | 101.894 | us |
| `tick_done_frame_max` | 346.199 | us |
| `tick_done_frame_mean` | 24.628 | us |
| `tick_done_between_p50` | 18.475 | us |
| `tick_done_between_p99` | 29.281 | us |
| `tick_done_between_p999` | 31.356 | us |
| `tick_done_between_max` | 32.037 | us |
| `tick_done_between_mean` | 19.734 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 193.312 | us |
| `hitl_publish_p99` | 208.531 | us |
| `hitl_publish_p999` | 248.662 | us |
| `hitl_publish_max` | 284.893 | us |
| `hitl_publish_mean` | 190.705 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0xf0000 |
| `flash_erase_64k_p50` | 87817.000 | us |
| `flash_erase_64k_p99` | 93710.000 | us |
| `flash_erase_64k_p999` | 93710.000 | us |
| `flash_erase_64k_max` | 96803.000 | us |
| `flash_erase_64k_mean` | 87336.267 | us |
| `flash_erase_4k_p50` | 15639.000 | us |
| `flash_erase_4k_p99` | 17347.000 | us |
| `flash_erase_4k_p999` | 17347.000 | us |
| `flash_erase_4k_max` | 19516.000 | us |
| `flash_erase_4k_mean` | 15807.562 | us |
| `flash_erase_4k_blank_p50` | 2081.000 | us |
| `flash_erase_4k_blank_p99` | 2294.000 | us |
| `flash_erase_4k_blank_p999` | 2294.000 | us |
| `flash_erase_4k_blank_max` | 2389.000 | us |
| `flash_erase_4k_blank_mean` | 2108.250 | us |
| `flash_program_256_p50` | 390.000 | us |
| `flash_program_256_p99` | 516.000 | us |
| `flash_program_256_p999` | 1032.000 | us |
| `flash_program_256_max` | 1349.000 | us |
| `flash_program_256_mean` | 400.199 | us |
| `flash_program_rate` | 0.712 | MB/s |
| `flash_append_frame_p50` | 254.000 | us |
| `flash_append_frame_p99` | 975.000 | us |
| `flash_append_frame_p999` | 1230.000 | us |
| `flash_append_frame_max` | 1307.000 | us |
| `flash_append_frame_mean` | 252.117 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.144 | MB/s |
| `flash_read_64k` | 6.285 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 5.494 | us |
| `gptimer_1khz_lateness_p99` | 5.500 | us |
| `gptimer_1khz_lateness_p999` | 5.500 | us |
| `gptimer_1khz_lateness_max` | 5.500 | us |
| `gptimer_1khz_lateness_mean` | 5.496 | us |
| `gptimer_isr_to_task_p50` | 4.325 | us |
| `gptimer_isr_to_task_p99` | 4.325 | us |
| `gptimer_isr_to_task_p999` | 4.325 | us |
| `gptimer_isr_to_task_max` | 6.400 | us |
| `gptimer_isr_to_task_mean` | 4.325 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 6.394 | us |
| `control_100hz_wake_p99` | 6.394 | us |
| `control_100hz_wake_p999` | 6.394 | us |
| `control_100hz_wake_max` | 6.394 | us |
| `control_100hz_wake_mean` | 5.358 | us |
| `control_100hz_frame_work_p50` | 711.492 | us |
| `control_100hz_frame_work_p99` | 888.717 | us |
| `control_100hz_frame_work_p999` | 902.342 | us |
| `control_100hz_frame_work_max` | 1531.803 | us |
| `control_100hz_frame_work_mean` | 723.166 | us |
| `control_100hz_frame_total_p50` | 715.811 | us |
| `control_100hz_frame_total_p99` | 893.036 | us |
| `control_100hz_frame_total_p999` | 906.661 | us |
| `control_100hz_frame_total_max` | 1538.197 | us |
| `control_100hz_frame_total_mean` | 727.489 | us |
| `control_100hz_between_work_p50` | 78.356 | us |
| `control_100hz_between_work_p99` | 127.356 | us |
| `control_100hz_between_work_p999` | 131.418 | us |
| `control_100hz_between_work_max` | 161.631 | us |
| `control_100hz_between_work_mean` | 81.021 | us |
| `control_100hz_between_total_p50` | 84.750 | us |
| `control_100hz_between_total_p99` | 133.750 | us |
| `control_100hz_between_total_p999` | 137.812 | us |
| `control_100hz_between_total_max` | 168.025 | us |
| `control_100hz_between_total_mean` | 87.415 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 6.394 | us |
| `control_400hz_wake_p99` | 6.394 | us |
| `control_400hz_wake_p999` | 6.394 | us |
| `control_400hz_wake_max` | 6.394 | us |
| `control_400hz_wake_mean` | 5.357 | us |
| `control_400hz_frame_work_p50` | 708.330 | us |
| `control_400hz_frame_work_p99` | 888.692 | us |
| `control_400hz_frame_work_p999` | 901.842 | us |
| `control_400hz_frame_work_max` | 1526.191 | us |
| `control_400hz_frame_work_mean` | 719.664 | us |
| `control_400hz_frame_total_p50` | 712.649 | us |
| `control_400hz_frame_total_p99` | 893.011 | us |
| `control_400hz_frame_total_p999` | 906.161 | us |
| `control_400hz_frame_total_max` | 1532.585 | us |
| `control_400hz_frame_total_mean` | 723.985 | us |
| `control_400hz_between_work_p50` | 78.356 | us |
| `control_400hz_between_work_p99` | 120.419 | us |
| `control_400hz_between_work_p999` | 125.119 | us |
| `control_400hz_between_work_max` | 155.768 | us |
| `control_400hz_between_work_mean` | 80.538 | us |
| `control_400hz_between_total_p50` | 84.750 | us |
| `control_400hz_between_total_p99` | 126.812 | us |
| `control_400hz_between_total_p999` | 131.512 | us |
| `control_400hz_between_total_max` | 162.162 | us |
| `control_400hz_between_total_mean` | 86.932 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 14.269 | us |
| `notify_round_trip_same_core_p99` | 21.194 | us |
| `notify_round_trip_same_core_p999` | 21.225 | us |
| `notify_round_trip_same_core_max` | 219.093 | us |
| `notify_round_trip_same_core_mean` | 14.410 | us |
| `thread_yield` | 5116.177 | ns |
| `atomic_fetch_add` | 50.344 | ns |
| `mutex_lock_unlock` | 2555.427 | ns |
| `esp_timer_read` | 1057.163 | ns |
| `cycle_read` | 44.038 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 33.600 | C |
| `die_end` | 33.600 | C |
<!-- coludo_bench: end of the generated part -->
