# coludo_bench: esp32c5_Seeed_XIAO

A **Seeed Studio XIAO ESP32-C5** (silicon v1.0, USB console 38:44:BE:BE:0C:74): one RV32IMAC core at 240 MHz beside
the LP core, no FPU, 384 KB SRAM (358 KB of heap), 8 MB quad PSRAM (run at 80 MHz), 8 MB flash (JEDEC 0x852017).
Built `c5`. The comparisons below are against the C6 (`esp32c6_WaveShare_4MB`, 160 MHz, the same code).

- The probe finds `misa` `acimnu`: M, A, Zcb and Zcmp run, while F, D, every Zb* and Zicond trap. Its core ids are
  the P4's (marchid 0x80000003, mimpid 1): the P4 v1.3's integer side without the FPU. The C6 is the older core
  (marchid 2), without Zcb and Zcmp, with misa's X (its own counter CSRs; the C5 reads the standard cycle CSR).
- The clock is 1.5x the C6's, and integer, SRAM and codec work scale by exactly that. Software float gains a little
  more (f32 divide 1.9x, f64 add 1.8x, f64 divide 2.0x), so the cpu group is 1.58x. Portable score 48: the C6 33,
  the RP2350B 57, the P4 v1.3 100.
- The flight parts run 1.4-1.8x faster, the whole control tick less: means 228 us SETTING (the C6's 239), 268 us
  BOOSTING (339), 214 us GLIDING (325), 210 us LANDING (325); p99 0.48-0.52 ms in every stage (0.54-0.74), max up to
  1.3 ms on both. The tick runs much more code than the parts, from the same 80 MHz DIO flash through the cache on
  both chips, which likely holds it back.
- **The paced control loop holds 400 Hz**: ISR-to-done 133 us p50 and 0.66 ms p99 (the C6's 161 us and 0.95 ms), 0
  missed at 100 and 400 Hz. The timer ISR wakes its task in 2.9 us (4.3), a notify round trip takes 8.7 us (14.3).
- PSRAM beyond the cache reads 25 MB/s, writes 13.8 MB/s, with 1.27 us of latency: between the RP2350B (28 and 9.6
  MB/s, 489 ns) and the P4 (104 and 85 MB/s, 466 ns), with the slowest latency of the three.
- The internal heap's low-water mark was 43 KB with the TMS-8 config loaded (the C6's 152 KB): 105 KB less SRAM, and
  IDF keeps allocations under 16 KB internal even with the PSRAM in malloc.
- Its flash erases and programs about half as fast as the C6's (64 KB in 161 ms against 87, 4 KB in 54 ms against
  16, 0.39 MB/s against 0.71) and reads at the same 6.5 MB/s: the part, not the chip.
- esptool 5.3.0's flasher stub did not start in a flash's second session, and the chip then answered nothing until
  replugged (twice): the variant flashes through the ROM loader alone (`stub=no`).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T153606_ef95944a34f7_c5.csv`](2026-11-08T153606_ef95944a34f7_c5.csv) (console: [`2026-11-08T153606_ef95944a34f7_c5.log`](2026-11-08T153606_ef95944a34f7_c5.log)), board `xiao_c5_3844bebe0c74`, variant `c5`, commit `ef95944a34f7`.

| probe | result | detail |
|---|---|---|
| `misa` | 0x40103105 | acimnu |
| `mvendorid` | 0x00000612 |  |
| `marchid` | 0x80000003 |  |
| `mimpid` | 0x00000001 |  |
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
| `rv_zcb_c_zext_b` | pass | supported |
| `rv_zcmp_push_pop` | pass | supported |
| `internal_ram` | 358 | KB heap |
| `dma_ram` | 342 | KB heap |
| `psram` | pass | 8 MB |
| `flash_id` | 0x852017 | JEDEC |
| `flash` | pass | 8 MB physical, 8 MB in the image |
| `temperature_sensor` | pass | on-die |
| `cycle_counter` | pass | 240.0 MHz |

| build and chip | |
|---|---|
| `board` | xiao_c5_3844bebe0c74  |
| `suite` | 1  |
| `platform` | c5  |
| `mcu` | esp32c5  |
| `commit` | ef95944a34f7  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,m,zaamo,zalrsc,zca,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 23  |
| `chip_revision` | v1.0  |
| `cores` | 1  |
| `chip_features` | 0x00000052  |
| `cpu_mhz_configured` | 240  |
| `mac` | 38:44:be:fe:ff:be  |
| `cpu_clock_measured` | 240.000 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 226.668 | MOPS |
| `i32_mul_add` | 226.660 | MOPS |
| `i32_div` | 79.559 | ns |
| `i64_mul` | 88.089 | ns |
| `i64_div` | 201.533 | ns |
| `f32_add` | 225.991 | ns |
| `f32_mul` | 226.055 | ns |
| `f32_div` | 746.101 | ns |
| `f32_mul_add` | 4.897 | MFLOPS |
| `f32_sqrt_libm` | 590.538 | ns |
| `f32_sin_libm` | 4769.492 | ns |
| `f32_atan2_libm` | 4139.031 | ns |
| `f32_sqrt_native` | 615.862 | ns |
| `f32_sin_native` | 3426.832 | ns |
| `f32_atan2_native` | 6833.889 | ns |
| `f32_fma_native` | 1.588 | MFLOPS |
| `f64_add` | 348.052 | ns |
| `f64_mul` | 348.032 | ns |
| `f64_div` | 1330.433 | ns |
| `f64_sqrt_libm` | 854.431 | ns |
| `f64_sin_libm` | 6243.386 | ns |
| `f64_sin_native` | 5681.081 | ns |
| `crc32_16k` | 21.675 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 358.464 | KB |
| `internal_heap_free` | 276.452 | KB |
| `internal_offered` | 160.000 | KB |
| `internal_read_4k` | 237.541 | MB/s |
| `internal_write_4k` | 237.783 | MB/s |
| `internal_copy_4k` | 365.836 | MB/s |
| `internal_read_64k` | 238.760 | MB/s |
| `internal_write_64k` | 238.783 | MB/s |
| `internal_copy_64k` | 373.358 | MB/s |
| `internal_latency_16k` | 29.654 | ns |
| `psram_offered` | 7040.000 | KB |
| `psram_read_4k` | 237.708 | MB/s |
| `psram_write_4k` | 190.413 | MB/s |
| `psram_copy_4k` | 365.607 | MB/s |
| `psram_read_64k` | 25.168 | MB/s |
| `psram_write_64k` | 13.771 | MB/s |
| `psram_copy_64k` | 8.940 | MB/s |
| `psram_read_512k` | 25.187 | MB/s |
| `psram_write_512k` | 13.777 | MB/s |
| `psram_copy_512k` | 8.945 | MB/s |
| `psram_read_4m` | 25.197 | MB/s |
| `psram_write_4m` | 13.778 | MB/s |
| `psram_latency_16k` | 29.654 | ns |
| `psram_latency_256k` | 1269.777 | ns |
| `psram_latency_4m` | 1269.303 | ns |
| `internal_heap_free_end` | 131.620 | KB |
| `internal_heap_lowest` | 42.594 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 22528.295 | ns |
| `wrap_row` | 5451.727 | ns |
| `classify_wrapped_row` | 7756.293 | ns |
| `chunk_200b` | 10437.959 | ns |
| `chunk_200b_decode` | 9668.216 | ns |
| `block_header_encode` | 3432.370 | ns |
| `block_header_decode` | 5427.370 | ns |
| `cc_build_reply` | 93356.932 | ns |
| `cc_parse_command` | 63805.490 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 7078.884 | us |
| `boot_topology` | 1231.029 | us |
| `databoard_push` | 163.098 | ns |
| `databoard_read_2_sources` | 322.050 | ns |
| `pid_step` | 3101.169 | ns |
| `mixer_mix` | 10340.482 | ns |
| `attitude_step` | 123058.244 | ns |
| `sim_link_encode` | 5972.829 | ns |
| `sim_link_decode` | 6700.971 | ns |
| `boot_control_core` | 5063.039 | us |
| `tick_setting_p50` | 177.813 | us |
| `tick_setting_p99` | 512.225 | us |
| `tick_setting_p999` | 525.771 | us |
| `tick_setting_max` | 1276.988 | us |
| `tick_setting_mean` | 228.356 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_p50` | 272.125 | us |
| `tick_boosting_p99` | 481.825 | us |
| `tick_boosting_p999` | 486.371 | us |
| `tick_boosting_max` | 881.559 | us |
| `tick_boosting_mean` | 268.202 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_p50` | 129.942 | us |
| `tick_gliding_p99` | 524.367 | us |
| `tick_gliding_p999` | 549.634 | us |
| `tick_gliding_max` | 1259.325 | us |
| `tick_gliding_mean` | 214.448 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_p50` | 74.554 | us |
| `tick_landing_p99` | 508.517 | us |
| `tick_landing_p999` | 522.125 | us |
| `tick_landing_max` | 1184.542 | us |
| `tick_landing_mean` | 210.175 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_p50` | 12.242 | us |
| `tick_done_p99` | 44.579 | us |
| `tick_done_p999` | 89.475 | us |
| `tick_done_max` | 339.704 | us |
| `tick_done_mean` | 15.199 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 139.421 | us |
| `hitl_publish_p99` | 158.700 | us |
| `hitl_publish_p999` | 200.433 | us |
| `hitl_publish_max` | 227.321 | us |
| `hitl_publish_mean` | 137.603 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0x100000 |
| `flash_erase_64k_p50` | 161438.000 | us |
| `flash_erase_64k_p99` | 173406.000 | us |
| `flash_erase_64k_p999` | 173406.000 | us |
| `flash_erase_64k_max` | 178668.000 | us |
| `flash_erase_64k_mean` | 160999.562 | us |
| `flash_erase_4k_p50` | 53589.000 | us |
| `flash_erase_4k_p99` | 56993.000 | us |
| `flash_erase_4k_p999` | 56993.000 | us |
| `flash_erase_4k_max` | 58377.000 | us |
| `flash_erase_4k_mean` | 53973.625 | us |
| `flash_erase_4k_blank_p50` | 1445.000 | us |
| `flash_erase_4k_blank_p99` | 1865.000 | us |
| `flash_erase_4k_blank_p999` | 1865.000 | us |
| `flash_erase_4k_blank_max` | 1952.000 | us |
| `flash_erase_4k_blank_mean` | 1531.312 | us |
| `flash_program_256_p50` | 664.000 | us |
| `flash_program_256_p99` | 1242.000 | us |
| `flash_program_256_p999` | 1636.000 | us |
| `flash_program_256_max` | 1641.000 | us |
| `flash_program_256_mean` | 684.152 | us |
| `flash_program_rate` | 0.391 | MB/s |
| `flash_append_frame_p50` | 388.000 | us |
| `flash_append_frame_p99` | 1139.000 | us |
| `flash_append_frame_p999` | 1488.000 | us |
| `flash_append_frame_max` | 1568.000 | us |
| `flash_append_frame_mean` | 398.087 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.451 | MB/s |
| `flash_read_64k` | 6.588 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.000 | us |
| `gptimer_1khz_lateness_p99` | 0.000 | us |
| `gptimer_1khz_lateness_p999` | 0.000 | us |
| `gptimer_1khz_lateness_max` | 0.000 | us |
| `gptimer_1khz_lateness_mean` | 0.000 | us |
| `gptimer_isr_to_task_p50` | 2.892 | us |
| `gptimer_isr_to_task_p99` | 2.892 | us |
| `gptimer_isr_to_task_p999` | 2.892 | us |
| `gptimer_isr_to_task_max` | 6.217 | us |
| `gptimer_isr_to_task_mean` | 2.847 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 3.771 | us |
| `control_100hz_wake_p99` | 3.963 | us |
| `control_100hz_wake_p999` | 3.975 | us |
| `control_100hz_wake_max` | 6.254 | us |
| `control_100hz_wake_mean` | 3.431 | us |
| `control_100hz_work_p50` | 128.729 | us |
| `control_100hz_work_p99` | 658.879 | us |
| `control_100hz_work_p999` | 710.292 | us |
| `control_100hz_work_max` | 1527.121 | us |
| `control_100hz_work_mean` | 291.253 | us |
| `control_100hz_total_p50` | 132.629 | us |
| `control_100hz_total_p99` | 661.792 | us |
| `control_100hz_total_p999` | 713.279 | us |
| `control_100hz_total_max` | 1533.376 | us |
| `control_100hz_total_mean` | 294.684 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 3.717 | us |
| `control_400hz_wake_p99` | 3.958 | us |
| `control_400hz_wake_p999` | 3.983 | us |
| `control_400hz_wake_max` | 6.292 | us |
| `control_400hz_wake_mean` | 3.419 | us |
| `control_400hz_work_p50` | 128.788 | us |
| `control_400hz_work_p99` | 653.146 | us |
| `control_400hz_work_p999` | 704.679 | us |
| `control_400hz_work_max` | 1525.809 | us |
| `control_400hz_work_mean` | 289.327 | us |
| `control_400hz_total_p50` | 132.688 | us |
| `control_400hz_total_p99` | 656.092 | us |
| `control_400hz_total_p999` | 707.642 | us |
| `control_400hz_total_max` | 1532.101 | us |
| `control_400hz_total_mean` | 292.747 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 8.696 | us |
| `notify_round_trip_same_core_p99` | 8.754 | us |
| `notify_round_trip_same_core_p999` | 13.542 | us |
| `notify_round_trip_same_core_max` | 253.525 | us |
| `notify_round_trip_same_core_mean` | 8.777 | us |
| `thread_yield` | 3472.340 | ns |
| `atomic_fetch_add` | 46.077 | ns |
| `mutex_lock_unlock` | 1455.990 | ns |
| `esp_timer_read` | 879.747 | ns |
| `cycle_read` | 33.494 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 29.200 | C |
| `die_end` | 30.200 | C |
<!-- coludo_bench: end of the generated part -->
