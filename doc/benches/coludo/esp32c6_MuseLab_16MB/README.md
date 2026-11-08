# coludo_bench: esp32c6_MuseLab_16MB

A **MuseLab ESP32-C6 dev kit with 16 MB of external flash** (ESP32-C6, QFN40, silicon v0.2, a CH343 on UART0:
5B14061790). Built `c6-16mb`, its console on UART0 with the native USB as the secondary output.

- The same chip as the 4 MB WaveShare: the probe and every compute, memory and timing figure agree to the third digit
  (f32 add 365 ns, the control tick ~315 us mean, the 400 Hz loop's ISR-to-done 0.93 ms p99, 0 missed).
- **The flash part is the difference.** Its external JEDEC 0x684018 against the 4 MB board's in-package 0x464016:
  a programmed 64 KB block erases in 218 ms (87), a 4 KB sector in 28 ms (16), a 256 B page programs in 876 us (391),
  the sustained program rate is 0.30 MB/s (0.71), and the ring's append is 502 us p50 (254). Reads are the same (6.2
  MB/s). For the telemetry ring, the flash part matters more than the chip.
- Against the C5 (`esp32c5_Seeed_XIAO`, 240 MHz) it stands as the 4 MB board does: the C5 is 1.5x on integer, SRAM
  and codec work (the clock exactly), 1.58x on cpu, 1.39x on flight (1.53x with Zcb). The side-by-side is in the
  [common README](../README.md#the-esp32-c5-against-the-esp32-c6).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T1349_1de413e28b47.csv`](2026-11-08T1349_1de413e28b47.csv) (console: [`2026-11-08T1349_1de413e28b47.log`](2026-11-08T1349_1de413e28b47.log)), board `c6_5B14061790`, variant `c6-16mb`, commit `1de413e28b47`.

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
| `suite` | 1  |
| `platform` | c6-16mb  |
| `mcu` | esp32c6  |
| `commit` | 1de413e28b47  |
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
| `i32_add_xor_shift` | 148.071 | MOPS |
| `i32_mul_add` | 150.936 | MOPS |
| `i32_div` | 119.503 | ns |
| `i64_mul` | 126.087 | ns |
| `i64_div` | 302.985 | ns |
| `f32_add` | 365.173 | ns |
| `f32_mul` | 339.457 | ns |
| `f32_div` | 1427.541 | ns |
| `f32_mul_add` | 3.048 | MFLOPS |
| `f32_sqrt_libm` | 951.269 | ns |
| `f32_sin_libm` | 7399.652 | ns |
| `f32_atan2_libm` | 5993.229 | ns |
| `f32_sqrt_native` | 976.488 | ns |
| `f32_sin_native` | 5134.874 | ns |
| `f32_atan2_native` | 10168.333 | ns |
| `f32_fma_native` | 0.975 | MFLOPS |
| `f64_add` | 629.216 | ns |
| `f64_mul` | 554.149 | ns |
| `f64_div` | 2680.327 | ns |
| `f64_sqrt_libm` | 1386.910 | ns |
| `f64_sin_libm` | 9762.232 | ns |
| `f64_sin_native` | 8734.603 | ns |
| `crc32_16k` | 14.421 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 461.945 | KB |
| `internal_heap_free` | 409.902 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 158.225 | MB/s |
| `internal_write_4k` | 158.228 | MB/s |
| `internal_copy_4k` | 230.845 | MB/s |
| `internal_read_64k` | 158.864 | MB/s |
| `internal_write_64k` | 158.864 | MB/s |
| `internal_copy_64k` | 245.648 | MB/s |
| `internal_latency_16k` | 44.580 | ns |
| `internal_latency_256k` | 44.580 | ns |
| `internal_heap_free_end` | 265.719 | KB |
| `internal_heap_lowest` | 150.043 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 33050.926 | ns |
| `wrap_row` | 8967.365 | ns |
| `classify_wrapped_row` | 11856.015 | ns |
| `chunk_200b` | 15698.418 | ns |
| `chunk_200b_decode` | 14474.111 | ns |
| `block_header_encode` | 5171.751 | ns |
| `block_header_decode` | 8704.769 | ns |
| `cc_build_reply` | 125527.192 | ns |
| `cc_parse_command` | 85576.708 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 9754.406 | us |
| `boot_topology` | 1737.043 | us |
| `databoard_push` | 245.454 | ns |
| `databoard_read_2_sources` | 565.917 | ns |
| `pid_step` | 4373.527 | ns |
| `mixer_mix` | 14723.182 | ns |
| `attitude_step` | 176115.488 | ns |
| `sim_link_encode` | 9165.703 | ns |
| `sim_link_decode` | 10953.776 | ns |
| `boot_control_core` | 5572.209 | us |
| `tick_setting_p50` | 196.011 | us |
| `tick_setting_p99` | 569.202 | us |
| `tick_setting_p999` | 578.271 | us |
| `tick_setting_max` | 1252.841 | us |
| `tick_setting_mean` | 248.527 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_p50` | 284.454 | us |
| `tick_boosting_p99` | 563.283 | us |
| `tick_boosting_p999` | 602.583 | us |
| `tick_boosting_max` | 795.575 | us |
| `tick_boosting_mean` | 331.870 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_p50` | 142.074 | us |
| `tick_gliding_p99` | 726.070 | us |
| `tick_gliding_p999` | 749.557 | us |
| `tick_gliding_max` | 1288.134 | us |
| `tick_gliding_mean` | 313.345 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_p50` | 101.287 | us |
| `tick_landing_p99` | 743.094 | us |
| `tick_landing_p999` | 752.519 | us |
| `tick_landing_max` | 1158.435 | us |
| `tick_landing_mean` | 317.029 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_p50` | 18.581 | us |
| `tick_done_p99` | 48.900 | us |
| `tick_done_p999` | 97.893 | us |
| `tick_done_max` | 289.929 | us |
| `tick_done_mean` | 21.846 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 200.199 | us |
| `hitl_publish_p99` | 217.555 | us |
| `hitl_publish_p999` | 244.486 | us |
| `hitl_publish_max` | 259.448 | us |
| `hitl_publish_mean` | 195.024 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x400000 + 0x200000 |
| `flash_erase_64k_p50` | 217737.000 | us |
| `flash_erase_64k_p99` | 222360.000 | us |
| `flash_erase_64k_p999` | 222360.000 | us |
| `flash_erase_64k_max` | 222631.000 | us |
| `flash_erase_64k_mean` | 216172.250 | us |
| `flash_erase_4k_p50` | 28086.000 | us |
| `flash_erase_4k_p99` | 29622.000 | us |
| `flash_erase_4k_p999` | 29622.000 | us |
| `flash_erase_4k_max` | 30123.000 | us |
| `flash_erase_4k_mean` | 28082.625 | us |
| `flash_erase_4k_blank_p50` | 712.000 | us |
| `flash_erase_4k_blank_p99` | 712.000 | us |
| `flash_erase_4k_blank_p999` | 712.000 | us |
| `flash_erase_4k_blank_max` | 712.000 | us |
| `flash_erase_4k_blank_mean` | 711.938 | us |
| `flash_program_256_p50` | 876.000 | us |
| `flash_program_256_p99` | 1577.000 | us |
| `flash_program_256_p999` | 1813.000 | us |
| `flash_program_256_max` | 1834.000 | us |
| `flash_program_256_mean` | 889.984 | us |
| `flash_program_rate` | 0.304 | MB/s |
| `flash_append_frame_p50` | 502.000 | us |
| `flash_append_frame_p99` | 1344.000 | us |
| `flash_append_frame_p999` | 1601.000 | us |
| `flash_append_frame_max` | 1649.000 | us |
| `flash_append_frame_mean` | 518.529 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.092 | MB/s |
| `flash_read_64k` | 6.234 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.000 | us |
| `gptimer_1khz_lateness_p99` | 0.000 | us |
| `gptimer_1khz_lateness_p999` | 0.000 | us |
| `gptimer_1khz_lateness_max` | 0.000 | us |
| `gptimer_1khz_lateness_mean` | 0.000 | us |
| `gptimer_isr_to_task_p50` | 4.350 | us |
| `gptimer_isr_to_task_p99` | 4.350 | us |
| `gptimer_isr_to_task_p999` | 4.350 | us |
| `gptimer_isr_to_task_max` | 6.437 | us |
| `gptimer_isr_to_task_mean` | 4.350 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 6.431 | us |
| `control_100hz_wake_p99` | 6.431 | us |
| `control_100hz_wake_p999` | 6.431 | us |
| `control_100hz_wake_max` | 6.431 | us |
| `control_100hz_wake_mean` | 5.390 | us |
| `control_100hz_work_p50` | 140.280 | us |
| `control_100hz_work_p99` | 930.299 | us |
| `control_100hz_work_p999` | 951.605 | us |
| `control_100hz_work_max` | 1544.395 | us |
| `control_100hz_work_mean` | 413.036 | us |
| `control_100hz_total_p50` | 146.711 | us |
| `control_100hz_total_p99` | 934.643 | us |
| `control_100hz_total_p999` | 955.949 | us |
| `control_100hz_total_max` | 1550.826 | us |
| `control_100hz_total_mean` | 418.426 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 6.431 | us |
| `control_400hz_wake_p99` | 6.431 | us |
| `control_400hz_wake_p999` | 6.431 | us |
| `control_400hz_wake_max` | 6.431 | us |
| `control_400hz_wake_mean` | 5.389 | us |
| `control_400hz_work_p50` | 140.280 | us |
| `control_400hz_work_p99` | 929.774 | us |
| `control_400hz_work_p999` | 955.649 | us |
| `control_400hz_work_max` | 1545.632 | us |
| `control_400hz_work_mean` | 413.731 | us |
| `control_400hz_total_p50` | 146.711 | us |
| `control_400hz_total_p99` | 934.118 | us |
| `control_400hz_total_p999` | 959.993 | us |
| `control_400hz_total_max` | 1552.063 | us |
| `control_400hz_total_mean` | 419.120 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 14.194 | us |
| `notify_round_trip_same_core_p99` | 21.119 | us |
| `notify_round_trip_same_core_p999` | 21.131 | us |
| `notify_round_trip_same_core_max` | 238.842 | us |
| `notify_round_trip_same_core_mean` | 14.338 | us |
| `thread_yield` | 5153.123 | ns |
| `atomic_fetch_add` | 50.343 | ns |
| `mutex_lock_unlock` | 2536.962 | ns |
| `esp_timer_read` | 1032.106 | ns |
| `cycle_read` | 44.106 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 30.700 | C |
| `die_end` | 30.700 | C |
<!-- coludo_bench: end of the generated part -->
