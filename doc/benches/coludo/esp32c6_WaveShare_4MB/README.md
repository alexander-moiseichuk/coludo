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
  integer, SRAM and codec work, so it is 1.5x on those, 1.58x on cpu (software float gains a little more), 1.39x on
  the flight group (1.53x built with the Zcb this core lacks), with the 400 Hz loop at 0.66 ms p99 against 0.95. This
  board keeps 105 KB more SRAM (152 KB left at the lowest against 43). The side-by-side is in the
  [common README](../README.md#the-esp32-c5-against-the-esp32-c6).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T1341_4070fa5724a6.csv`](2026-11-08T1341_4070fa5724a6.csv) (console: [`2026-11-08T1341_4070fa5724a6.log`](2026-11-08T1341_4070fa5724a6.log)), board `waveshare_c6_dc1ed59646ac`, variant `c6`, commit `4070fa5724a6`.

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
| `suite` | 1  |
| `platform` | c6  |
| `mcu` | esp32c6  |
| `commit` | 4070fa5724a6  |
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
| `i32_add_xor_shift` | 148.067 | MOPS |
| `i32_mul_add` | 150.932 | MOPS |
| `i32_div` | 119.700 | ns |
| `i64_mul` | 126.091 | ns |
| `i64_div` | 302.994 | ns |
| `f32_add` | 365.182 | ns |
| `f32_mul` | 339.465 | ns |
| `f32_div` | 1427.577 | ns |
| `f32_mul_add` | 3.048 | MFLOPS |
| `f32_sqrt_libm` | 951.288 | ns |
| `f32_sin_libm` | 7399.859 | ns |
| `f32_atan2_libm` | 5993.363 | ns |
| `f32_sqrt_native` | 976.514 | ns |
| `f32_sin_native` | 5121.390 | ns |
| `f32_atan2_native` | 10188.288 | ns |
| `f32_fma_native` | 0.975 | MFLOPS |
| `f64_add` | 629.227 | ns |
| `f64_mul` | 554.053 | ns |
| `f64_div` | 2686.623 | ns |
| `f64_sqrt_libm` | 1386.952 | ns |
| `f64_sin_libm` | 9762.458 | ns |
| `f64_sin_native` | 8734.820 | ns |
| `crc32_16k` | 14.420 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 463.602 | KB |
| `internal_heap_free` | 411.594 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 158.220 | MB/s |
| `internal_write_4k` | 158.222 | MB/s |
| `internal_copy_4k` | 243.362 | MB/s |
| `internal_read_64k` | 158.859 | MB/s |
| `internal_write_64k` | 158.858 | MB/s |
| `internal_copy_64k` | 256.470 | MB/s |
| `internal_latency_16k` | 44.581 | ns |
| `internal_latency_256k` | 44.581 | ns |
| `internal_heap_free_end` | 267.406 | KB |
| `internal_heap_lowest` | 151.734 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 33238.890 | ns |
| `wrap_row` | 8990.436 | ns |
| `classify_wrapped_row` | 11856.405 | ns |
| `chunk_200b` | 15661.730 | ns |
| `chunk_200b_decode` | 14497.691 | ns |
| `block_header_encode` | 5131.754 | ns |
| `block_header_decode` | 8723.712 | ns |
| `cc_build_reply` | 126825.868 | ns |
| `cc_parse_command` | 86346.934 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 9840.032 | us |
| `boot_topology` | 1762.866 | us |
| `databoard_push` | 245.460 | ns |
| `databoard_read_2_sources` | 565.924 | ns |
| `pid_step` | 4373.611 | ns |
| `mixer_mix` | 14727.232 | ns |
| `attitude_step` | 176119.652 | ns |
| `sim_link_encode` | 9141.022 | ns |
| `sim_link_decode` | 10954.109 | ns |
| `boot_control_core` | 5603.729 | us |
| `tick_setting_p50` | 195.056 | us |
| `tick_setting_p99` | 544.857 | us |
| `tick_setting_p999` | 559.619 | us |
| `tick_setting_max` | 1263.151 | us |
| `tick_setting_mean` | 238.824 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_p50` | 300.119 | us |
| `tick_boosting_p99` | 568.600 | us |
| `tick_boosting_p999` | 611.544 | us |
| `tick_boosting_max` | 779.932 | us |
| `tick_boosting_mean` | 339.235 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_p50` | 165.031 | us |
| `tick_gliding_p99` | 738.326 | us |
| `tick_gliding_p999` | 764.507 | us |
| `tick_gliding_max` | 1231.082 | us |
| `tick_gliding_mean` | 325.474 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_p50` | 127.450 | us |
| `tick_landing_p99` | 741.719 | us |
| `tick_landing_p999` | 746.894 | us |
| `tick_landing_max` | 1128.670 | us |
| `tick_landing_mean` | 324.707 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_p50` | 18.600 | us |
| `tick_done_p99` | 56.275 | us |
| `tick_done_p999` | 93.469 | us |
| `tick_done_max` | 322.319 | us |
| `tick_done_mean` | 21.966 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 196.588 | us |
| `hitl_publish_p99` | 212.519 | us |
| `hitl_publish_p999` | 236.381 | us |
| `hitl_publish_max` | 267.106 | us |
| `hitl_publish_mean` | 192.407 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0xf0000 |
| `flash_erase_64k_p50` | 86977.000 | us |
| `flash_erase_64k_p99` | 94889.000 | us |
| `flash_erase_64k_p999` | 94889.000 | us |
| `flash_erase_64k_max` | 95718.000 | us |
| `flash_erase_64k_mean` | 87669.867 | us |
| `flash_erase_4k_p50` | 15618.000 | us |
| `flash_erase_4k_p99` | 17366.000 | us |
| `flash_erase_4k_p999` | 17366.000 | us |
| `flash_erase_4k_max` | 20324.000 | us |
| `flash_erase_4k_mean` | 15856.562 | us |
| `flash_erase_4k_blank_p50` | 2080.000 | us |
| `flash_erase_4k_blank_p99` | 2239.000 | us |
| `flash_erase_4k_blank_p999` | 2239.000 | us |
| `flash_erase_4k_blank_max` | 2650.000 | us |
| `flash_erase_4k_blank_mean` | 2127.250 | us |
| `flash_program_256_p50` | 391.000 | us |
| `flash_program_256_p99` | 1337.000 | us |
| `flash_program_256_p999` | 1375.000 | us |
| `flash_program_256_max` | 1391.000 | us |
| `flash_program_256_mean` | 410.035 | us |
| `flash_program_rate` | 0.713 | MB/s |
| `flash_append_frame_p50` | 254.000 | us |
| `flash_append_frame_p99` | 1004.000 | us |
| `flash_append_frame_p999` | 1278.000 | us |
| `flash_append_frame_max` | 1329.000 | us |
| `flash_append_frame_mean` | 253.047 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.144 | MB/s |
| `flash_read_64k` | 6.284 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.000 | us |
| `gptimer_1khz_lateness_p99` | 0.000 | us |
| `gptimer_1khz_lateness_p999` | 0.000 | us |
| `gptimer_1khz_lateness_max` | 0.000 | us |
| `gptimer_1khz_lateness_mean` | 0.000 | us |
| `gptimer_isr_to_task_p50` | 4.325 | us |
| `gptimer_isr_to_task_p99` | 4.325 | us |
| `gptimer_isr_to_task_p999` | 4.325 | us |
| `gptimer_isr_to_task_max` | 6.413 | us |
| `gptimer_isr_to_task_mean` | 4.325 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 5.419 | us |
| `control_100hz_wake_p99` | 5.419 | us |
| `control_100hz_wake_p999` | 5.419 | us |
| `control_100hz_wake_max` | 6.406 | us |
| `control_100hz_wake_mean` | 4.871 | us |
| `control_100hz_work_p50` | 156.063 | us |
| `control_100hz_work_p99` | 942.163 | us |
| `control_100hz_work_p999` | 957.013 | us |
| `control_100hz_work_max` | 1545.245 | us |
| `control_100hz_work_mean` | 424.581 | us |
| `control_100hz_total_p50` | 161.481 | us |
| `control_100hz_total_p99` | 946.482 | us |
| `control_100hz_total_p999` | 961.332 | us |
| `control_100hz_total_max` | 1551.651 | us |
| `control_100hz_total_mean` | 429.452 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 5.419 | us |
| `control_400hz_wake_p99` | 5.419 | us |
| `control_400hz_wake_p999` | 5.419 | us |
| `control_400hz_wake_max` | 6.406 | us |
| `control_400hz_wake_mean` | 4.870 | us |
| `control_400hz_work_p50` | 156.063 | us |
| `control_400hz_work_p99` | 941.338 | us |
| `control_400hz_work_p999` | 957.613 | us |
| `control_400hz_work_max` | 1551.282 | us |
| `control_400hz_work_mean` | 427.508 | us |
| `control_400hz_total_p50` | 161.481 | us |
| `control_400hz_total_p99` | 945.657 | us |
| `control_400hz_total_p999` | 961.932 | us |
| `control_400hz_total_max` | 1557.689 | us |
| `control_400hz_total_mean` | 432.377 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 14.269 | us |
| `notify_round_trip_same_core_p99` | 21.194 | us |
| `notify_round_trip_same_core_p999` | 21.219 | us |
| `notify_round_trip_same_core_max` | 229.894 | us |
| `notify_round_trip_same_core_mean` | 14.412 | us |
| `thread_yield` | 5103.702 | ns |
| `atomic_fetch_add` | 50.450 | ns |
| `mutex_lock_unlock` | 2556.557 | ns |
| `esp_timer_read` | 1056.782 | ns |
| `cycle_read` | 44.023 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 36.600 | C |
| `die_end` | 36.600 | C |
<!-- coludo_bench: end of the generated part -->
