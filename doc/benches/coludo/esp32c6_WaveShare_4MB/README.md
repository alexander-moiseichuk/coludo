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
The latest run: [`2026-11-08T162835_ae25e6b09d5b_c6.csv`](2026-11-08T162835_ae25e6b09d5b_c6.csv) (console: [`2026-11-08T162835_ae25e6b09d5b_c6.log`](2026-11-08T162835_ae25e6b09d5b_c6.log)), board `waveshare_c6_dc1ed5963c84`, variant `c6`, commit `ae25e6b09d5b`.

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
| `board` | waveshare_c6_dc1ed5963c84  |
| `suite` | 2  |
| `platform` | c6  |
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
| `mac` | dc:1e:d5:ff:fe:96  |
| `cpu_clock_measured` | 159.998 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 150.931 | MOPS |
| `i32_mul_add` | 148.064 | MOPS |
| `i32_div` | 119.700 | ns |
| `i64_mul` | 126.139 | ns |
| `i64_div` | 303.149 | ns |
| `f32_add` | 365.163 | ns |
| `f32_mul` | 339.459 | ns |
| `f32_div` | 1070.643 | ns |
| `f32_mul_add` | 3.048 | MFLOPS |
| `f32_sqrt_libm` | 730.788 | ns |
| `f32_sin_libm` | 7430.873 | ns |
| `f32_atan2_libm` | 5964.542 | ns |
| `f32_sqrt_native` | 749.495 | ns |
| `f32_sin_native` | 5120.999 | ns |
| `f32_atan2_native` | 10192.193 | ns |
| `f32_fma_native` | 0.972 | MFLOPS |
| `f64_add` | 629.235 | ns |
| `f64_mul` | 554.008 | ns |
| `f64_div` | 2041.467 | ns |
| `f64_sqrt_libm` | 1164.406 | ns |
| `f64_sin_libm` | 9782.910 | ns |
| `f64_sin_native` | 8715.023 | ns |
| `crc32_16k` | 14.420 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 463.602 | KB |
| `internal_heap_free` | 411.594 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 264.052 | MB/s |
| `internal_write_4k` | 500.949 | MB/s |
| `internal_copy_4k` | 243.364 | MB/s |
| `internal_read_64k` | 267.385 | MB/s |
| `internal_write_64k` | 507.950 | MB/s |
| `internal_copy_64k` | 256.466 | MB/s |
| `internal_latency_16k` | 18.881 | ns |
| `internal_latency_256k` | 18.879 | ns |
| `internal_heap_free_end` | 258.730 | KB |
| `internal_heap_lowest` | 143.922 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 33560.658 | ns |
| `wrap_row` | 8612.629 | ns |
| `classify_wrapped_row` | 12469.815 | ns |
| `chunk_200b` | 16906.014 | ns |
| `chunk_200b_decode` | 14601.878 | ns |
| `block_header_encode` | 5125.589 | ns |
| `block_header_decode` | 8379.276 | ns |
| `cc_build_reply` | 126365.169 | ns |
| `cc_parse_command` | 86049.137 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 9865.574 | us |
| `boot_topology` | 1752.318 | us |
| `databoard_push` | 264.216 | ns |
| `databoard_read_2_sources` | 578.436 | ns |
| `pid_step` | 4384.276 | ns |
| `mixer_mix` | 14790.846 | ns |
| `attitude_step` | 176074.896 | ns |
| `sim_link_encode` | 9739.501 | ns |
| `sim_link_decode` | 10316.853 | ns |
| `boot_control_core` | 5621.509 | us |
| `tick_setting_frame_p50` | 394.125 | us |
| `tick_setting_frame_p99` | 545.046 | us |
| `tick_setting_frame_p999` | 563.296 | us |
| `tick_setting_frame_max` | 1242.644 | us |
| `tick_setting_frame_mean` | 416.133 | us |
| `tick_setting_between_p50` | 38.244 | us |
| `tick_setting_between_p99` | 180.578 | us |
| `tick_setting_between_p999` | 185.690 | us |
| `tick_setting_between_max` | 188.078 | us |
| `tick_setting_between_mean` | 62.544 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 537.177 | us |
| `tick_boosting_frame_p99` | 564.671 | us |
| `tick_boosting_frame_p999` | 573.796 | us |
| `tick_boosting_frame_max` | 874.401 | us |
| `tick_boosting_frame_mean` | 537.561 | us |
| `tick_boosting_between_p50` | 136.177 | us |
| `tick_boosting_between_p99` | 155.602 | us |
| `tick_boosting_between_p999` | 155.702 | us |
| `tick_boosting_between_max` | 310.267 | us |
| `tick_boosting_between_mean` | 138.805 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 514.539 | us |
| `tick_gliding_frame_p99` | 691.417 | us |
| `tick_gliding_frame_p999` | 718.042 | us |
| `tick_gliding_frame_max` | 1290.563 | us |
| `tick_gliding_frame_mean` | 531.877 | us |
| `tick_gliding_between_p50` | 59.938 | us |
| `tick_gliding_between_p99` | 102.045 | us |
| `tick_gliding_between_p999` | 108.345 | us |
| `tick_gliding_between_max` | 161.709 | us |
| `tick_gliding_between_mean` | 63.295 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 517.389 | us |
| `tick_landing_frame_p99` | 699.023 | us |
| `tick_landing_frame_p999` | 703.117 | us |
| `tick_landing_frame_max` | 1110.892 | us |
| `tick_landing_frame_mean` | 537.921 | us |
| `tick_landing_between_p50` | 64.388 | us |
| `tick_landing_between_p99` | 104.208 | us |
| `tick_landing_between_p999` | 104.233 | us |
| `tick_landing_between_max` | 104.783 | us |
| `tick_landing_between_mean` | 67.020 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 18.732 | us |
| `tick_done_frame_p99` | 62.457 | us |
| `tick_done_frame_p999` | 105.695 | us |
| `tick_done_frame_max` | 342.399 | us |
| `tick_done_frame_mean` | 24.649 | us |
| `tick_done_between_p50` | 18.625 | us |
| `tick_done_between_p99` | 28.269 | us |
| `tick_done_between_p999` | 32.957 | us |
| `tick_done_between_max` | 38.407 | us |
| `tick_done_between_mean` | 19.944 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 192.922 | us |
| `hitl_publish_p99` | 208.622 | us |
| `hitl_publish_p999` | 238.560 | us |
| `hitl_publish_max` | 272.604 | us |
| `hitl_publish_mean` | 189.834 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0xf0000 |
| `flash_erase_64k_p50` | 85297.000 | us |
| `flash_erase_64k_p99` | 95869.000 | us |
| `flash_erase_64k_p999` | 95869.000 | us |
| `flash_erase_64k_max` | 98602.000 | us |
| `flash_erase_64k_mean` | 86908.267 | us |
| `flash_erase_4k_p50` | 13725.000 | us |
| `flash_erase_4k_p99` | 16801.000 | us |
| `flash_erase_4k_p999` | 16801.000 | us |
| `flash_erase_4k_max` | 17307.000 | us |
| `flash_erase_4k_mean` | 14352.875 | us |
| `flash_erase_4k_blank_p50` | 2097.000 | us |
| `flash_erase_4k_blank_p99` | 2218.000 | us |
| `flash_erase_4k_blank_p999` | 2218.000 | us |
| `flash_erase_4k_blank_max` | 2763.000 | us |
| `flash_erase_4k_blank_mean` | 2138.688 | us |
| `flash_program_256_p50` | 389.000 | us |
| `flash_program_256_p99` | 522.000 | us |
| `flash_program_256_p999` | 1081.000 | us |
| `flash_program_256_max` | 1100.000 | us |
| `flash_program_256_mean` | 398.105 | us |
| `flash_program_rate` | 0.713 | MB/s |
| `flash_append_frame_p50` | 253.000 | us |
| `flash_append_frame_p99` | 960.000 | us |
| `flash_append_frame_p999` | 1300.000 | us |
| `flash_append_frame_max` | 1311.000 | us |
| `flash_append_frame_mean` | 251.117 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.144 | MB/s |
| `flash_read_64k` | 6.284 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 3.419 | us |
| `gptimer_1khz_lateness_p99` | 6.769 | us |
| `gptimer_1khz_lateness_p999` | 6.831 | us |
| `gptimer_1khz_lateness_max` | 6.838 | us |
| `gptimer_1khz_lateness_mean` | 3.417 | us |
| `gptimer_isr_to_task_p50` | 4.319 | us |
| `gptimer_isr_to_task_p99` | 4.319 | us |
| `gptimer_isr_to_task_p999` | 4.319 | us |
| `gptimer_isr_to_task_max` | 7.131 | us |
| `gptimer_isr_to_task_mean` | 4.319 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 5.438 | us |
| `control_100hz_wake_p99` | 7.138 | us |
| `control_100hz_wake_p999` | 7.138 | us |
| `control_100hz_wake_max` | 7.138 | us |
| `control_100hz_wake_mean` | 5.731 | us |
| `control_100hz_frame_work_p50` | 745.786 | us |
| `control_100hz_frame_work_p99` | 928.883 | us |
| `control_100hz_frame_work_p999` | 934.439 | us |
| `control_100hz_frame_work_max` | 1528.398 | us |
| `control_100hz_frame_work_mean` | 759.252 | us |
| `control_100hz_frame_total_p50` | 750.111 | us |
| `control_100hz_frame_total_p99` | 933.208 | us |
| `control_100hz_frame_total_p999` | 938.764 | us |
| `control_100hz_frame_total_max` | 1535.535 | us |
| `control_100hz_frame_total_mean` | 763.583 | us |
| `control_100hz_between_work_p50` | 67.164 | us |
| `control_100hz_between_work_p99` | 107.520 | us |
| `control_100hz_between_work_p999` | 109.683 | us |
| `control_100hz_between_work_max` | 150.471 | us |
| `control_100hz_between_work_mean` | 70.756 | us |
| `control_100hz_between_total_p50` | 74.301 | us |
| `control_100hz_between_total_p99` | 114.658 | us |
| `control_100hz_between_total_p999` | 116.820 | us |
| `control_100hz_between_total_max` | 157.609 | us |
| `control_100hz_between_total_mean` | 77.887 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 5.438 | us |
| `control_400hz_wake_p99` | 7.138 | us |
| `control_400hz_wake_p999` | 7.138 | us |
| `control_400hz_wake_max` | 7.138 | us |
| `control_400hz_wake_mean` | 5.731 | us |
| `control_400hz_frame_work_p50` | 742.967 | us |
| `control_400hz_frame_work_p99` | 921.920 | us |
| `control_400hz_frame_work_p999` | 927.595 | us |
| `control_400hz_frame_work_max` | 1524.285 | us |
| `control_400hz_frame_work_mean` | 754.583 | us |
| `control_400hz_frame_total_p50` | 747.292 | us |
| `control_400hz_frame_total_p99` | 926.245 | us |
| `control_400hz_frame_total_p999` | 931.920 | us |
| `control_400hz_frame_total_max` | 1531.423 | us |
| `control_400hz_frame_total_mean` | 758.911 | us |
| `control_400hz_between_work_p50` | 67.151 | us |
| `control_400hz_between_work_p99` | 106.770 | us |
| `control_400hz_between_work_p999` | 109.683 | us |
| `control_400hz_between_work_max` | 152.459 | us |
| `control_400hz_between_work_mean` | 70.687 | us |
| `control_400hz_between_total_p50` | 74.289 | us |
| `control_400hz_between_total_p99` | 113.908 | us |
| `control_400hz_between_total_p999` | 116.820 | us |
| `control_400hz_between_total_max` | 159.596 | us |
| `control_400hz_between_total_mean` | 77.822 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 14.275 | us |
| `notify_round_trip_same_core_p99` | 21.200 | us |
| `notify_round_trip_same_core_p999` | 21.225 | us |
| `notify_round_trip_same_core_max` | 225.703 | us |
| `notify_round_trip_same_core_mean` | 14.416 | us |
| `thread_yield` | 5103.751 | ns |
| `atomic_fetch_add` | 50.345 | ns |
| `mutex_lock_unlock` | 2562.972 | ns |
| `esp_timer_read` | 1057.200 | ns |
| `cycle_read` | 44.108 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 33.700 | C |
| `die_end` | 33.700 | C |
<!-- coludo_bench: end of the generated part -->
