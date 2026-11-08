# coludo_bench: esp32c5_Seeed_XIAO

A **Seeed Studio XIAO ESP32-C5** (silicon v1.0, USB console 38:44:BE:BE:0C:74): one RV32IMAC core at 240 MHz beside
the LP core, no FPU, 384 KB SRAM (358 KB of heap), 8 MB quad PSRAM (run at 80 MHz), 8 MB flash (JEDEC 0x852017).
Built `c5`, then `c5-zcb` (stage 2, the last bullet; the generated part below is its run). The comparisons are against
the C6 (`esp32c6_WaveShare_4MB`, 160 MHz, the same code); the side-by-side metric table is in the
[common README](../README.md#the-esp32-c5-against-the-esp32-c6).

| group against the C6 (metrics) | `c5` faster | per clock | `c5-zcb` faster | per clock |
|---|---:|---:|---:|---:|
| cpu (18) | 1.59x | 1.06x | 1.59x | 1.06x |
| memory, internal SRAM (7) | 1.50x | 1.00x | 1.50x | 1.00x |
| codec (9) | 1.49x | 1.00x | 1.50x | 1.00x |
| flight (22) | 1.39x | 0.93x | 1.53x | 1.02x |
| timing (21) | 1.40x | 0.93x | 1.48x | 0.99x |
| storage (13), this board's flash part | 0.66x | -- | 0.66x | -- |

- The probe finds `misa` `acimnu`: M, A, Zcb and Zcmp run, while F, D, every Zb* and Zicond trap. Its core ids are
  the P4's (marchid 0x80000003, mimpid 1): the P4 v1.3's integer side without the FPU. The C6 is the older core
  (marchid 2), without Zcb and Zcmp, with misa's X (its own counter CSRs; the C5 reads the standard cycle CSR).
- The clock is 1.5x the C6's, and integer, SRAM and codec work scale by exactly that. Software float gains a little
  more (f32 divide 1.9x, f64 add 1.8x, f64 divide 2.0x), so the cpu group is 1.59x. Portable score 55: the C6 37,
  the RP2350B 57, the P4 v1.3 100.
- The flight parts run 1.4-1.8x faster, the whole control tick less: means 228 us SETTING (the C6's 239), 268 us
  BOOSTING (339), 214 us GLIDING (325), 210 us LANDING (325); p99 0.48-0.52 ms in every stage (0.54-0.74), max up to
  1.3 ms on both. The tick runs much more code than the parts, from the same 80 MHz DIO flash through the cache on
  both chips, and stage 2 shows that is what holds it back.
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
- **Stage 2, `c5-zcb`** (Zcb compiled in, as the P4 v1.3's flight build has it; Zcmp left out, as there): every
  kernel, the memory, the codec and the flash stay at 1.00x, and the whole control tick moves: means 143 us SETTING
  (228 in `c5`), 175 us BOOSTING (268), 169 us GLIDING (214), 171 us LANDING (210); p99 0.30-0.43 ms (0.48-0.52).
  The app is only 4.3 KB smaller (963 056 bytes against 967 376), so where the code landed in the flash cache likely
  counts for more than Zcb's few bytes: the tick is bound by fetching its code, and a rebuild can move it either way.
  The paced loop gains less (work 1.07x; ISR-to-done 122 us p50, 0.63 ms p99 at 400 Hz, 0 missed).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T162344_ae25e6b09d5b_c5-zcb.csv`](2026-11-08T162344_ae25e6b09d5b_c5-zcb.csv) (console: [`2026-11-08T162344_ae25e6b09d5b_c5-zcb.log`](2026-11-08T162344_ae25e6b09d5b_c5-zcb.log)), board `xiao_c5_3844bebe0c74`, variant `c5-zcb`, commit `ae25e6b09d5b`.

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
| `suite` | 2  |
| `platform` | c5-zcb  |
| `mcu` | esp32c5  |
| `commit` | ae25e6b09d5b  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,m,zaamo,zalrsc,zca,zcb,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 23  |
| `chip_revision` | v1.0  |
| `cores` | 1  |
| `chip_features` | 0x00000052  |
| `cpu_mhz_configured` | 240  |
| `mac` | 38:44:be:fe:ff:be  |
| `cpu_clock_measured` | 240.002 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 226.662 | MOPS |
| `i32_mul_add` | 226.664 | MOPS |
| `i32_div` | 79.580 | ns |
| `i64_mul` | 87.894 | ns |
| `i64_div` | 201.575 | ns |
| `f32_add` | 226.068 | ns |
| `f32_mul` | 226.003 | ns |
| `f32_div` | 592.734 | ns |
| `f32_mul_add` | 4.889 | MFLOPS |
| `f32_sqrt_libm` | 452.022 | ns |
| `f32_sin_libm` | 4758.775 | ns |
| `f32_atan2_libm` | 4134.942 | ns |
| `f32_sqrt_native` | 477.196 | ns |
| `f32_sin_native` | 3412.401 | ns |
| `f32_atan2_native` | 6832.223 | ns |
| `f32_fma_native` | 1.599 | MFLOPS |
| `f64_add` | 348.191 | ns |
| `f64_mul` | 348.018 | ns |
| `f64_div` | 1094.420 | ns |
| `f64_sqrt_libm` | 704.504 | ns |
| `f64_sin_libm` | 6229.916 | ns |
| `f64_sin_native` | 5678.072 | ns |
| `crc32_16k` | 21.674 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 358.464 | KB |
| `internal_heap_free` | 276.452 | KB |
| `internal_offered` | 160.000 | KB |
| `internal_read_4k` | 418.439 | MB/s |
| `internal_write_4k` | 752.396 | MB/s |
| `internal_copy_4k` | 365.778 | MB/s |
| `internal_read_64k` | 424.248 | MB/s |
| `internal_write_64k` | 763.543 | MB/s |
| `internal_copy_64k` | 373.407 | MB/s |
| `internal_latency_16k` | 8.722 | ns |
| `psram_offered` | 7040.000 | KB |
| `psram_read_4k` | 328.540 | MB/s |
| `psram_write_4k` | 421.439 | MB/s |
| `psram_copy_4k` | 365.624 | MB/s |
| `psram_read_64k` | 24.606 | MB/s |
| `psram_write_64k` | 13.758 | MB/s |
| `psram_copy_64k` | 8.940 | MB/s |
| `psram_read_512k` | 24.658 | MB/s |
| `psram_write_512k` | 13.763 | MB/s |
| `psram_copy_512k` | 8.945 | MB/s |
| `psram_read_4m` | 24.663 | MB/s |
| `psram_write_4m` | 13.765 | MB/s |
| `psram_latency_16k` | 10.120 | ns |
| `psram_latency_256k` | 1259.351 | ns |
| `psram_latency_4m` | 1259.166 | ns |
| `internal_heap_free_end` | 122.937 | KB |
| `internal_heap_lowest` | 39.125 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 22319.582 | ns |
| `wrap_row` | 5445.823 | ns |
| `classify_wrapped_row` | 7710.131 | ns |
| `chunk_200b` | 10433.494 | ns |
| `chunk_200b_decode` | 9651.842 | ns |
| `block_header_encode` | 3434.711 | ns |
| `block_header_decode` | 5446.075 | ns |
| `cc_build_reply` | 93572.443 | ns |
| `cc_parse_command` | 63835.004 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 7045.293 | us |
| `boot_topology` | 1250.813 | us |
| `databoard_push` | 163.393 | ns |
| `databoard_read_2_sources` | 322.034 | ns |
| `pid_step` | 3132.377 | ns |
| `mixer_mix` | 10203.645 | ns |
| `attitude_step` | 122851.420 | ns |
| `sim_link_encode` | 5973.041 | ns |
| `sim_link_decode` | 6708.876 | ns |
| `boot_control_core` | 5135.229 | us |
| `tick_setting_frame_p50` | 271.052 | us |
| `tick_setting_frame_p99` | 410.860 | us |
| `tick_setting_frame_p999` | 423.735 | us |
| `tick_setting_frame_max` | 1289.329 | us |
| `tick_setting_frame_mean` | 281.970 | us |
| `tick_setting_between_p50` | 23.646 | us |
| `tick_setting_between_p99` | 176.395 | us |
| `tick_setting_between_p999` | 178.286 | us |
| `tick_setting_between_max` | 180.532 | us |
| `tick_setting_between_mean` | 52.244 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 310.740 | us |
| `tick_boosting_frame_p99` | 376.885 | us |
| `tick_boosting_frame_p999` | 380.193 | us |
| `tick_boosting_frame_max` | 827.282 | us |
| `tick_boosting_frame_mean` | 313.864 | us |
| `tick_boosting_between_p50` | 89.616 | us |
| `tick_boosting_between_p99` | 101.404 | us |
| `tick_boosting_between_p999` | 103.266 | us |
| `tick_boosting_between_max` | 263.740 | us |
| `tick_boosting_between_mean` | 92.823 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 341.227 | us |
| `tick_gliding_frame_p99` | 491.455 | us |
| `tick_gliding_frame_p999` | 508.347 | us |
| `tick_gliding_frame_max` | 1185.251 | us |
| `tick_gliding_frame_mean` | 359.396 | us |
| `tick_gliding_between_p50` | 52.520 | us |
| `tick_gliding_between_p99` | 74.883 | us |
| `tick_gliding_between_p999` | 79.820 | us |
| `tick_gliding_between_max` | 160.170 | us |
| `tick_gliding_between_mean` | 56.199 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 346.064 | us |
| `tick_landing_frame_p99` | 484.880 | us |
| `tick_landing_frame_p999` | 504.497 | us |
| `tick_landing_frame_max` | 1086.647 | us |
| `tick_landing_frame_mean` | 355.369 | us |
| `tick_landing_between_p50` | 52.708 | us |
| `tick_landing_between_p99` | 74.741 | us |
| `tick_landing_between_p999` | 75.462 | us |
| `tick_landing_between_max` | 79.137 | us |
| `tick_landing_between_mean` | 55.030 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 12.504 | us |
| `tick_done_frame_p99` | 56.841 | us |
| `tick_done_frame_p999` | 96.970 | us |
| `tick_done_frame_max` | 256.773 | us |
| `tick_done_frame_mean` | 16.890 | us |
| `tick_done_between_p50` | 12.329 | us |
| `tick_done_between_p99` | 17.650 | us |
| `tick_done_between_p999` | 22.612 | us |
| `tick_done_between_max` | 23.104 | us |
| `tick_done_between_mean` | 13.019 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 114.862 | us |
| `hitl_publish_p99` | 140.695 | us |
| `hitl_publish_p999` | 166.932 | us |
| `hitl_publish_max` | 203.357 | us |
| `hitl_publish_mean` | 116.404 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0x100000 |
| `flash_erase_64k_p50` | 160603.000 | us |
| `flash_erase_64k_p99` | 174651.000 | us |
| `flash_erase_64k_p999` | 174651.000 | us |
| `flash_erase_64k_max` | 180883.000 | us |
| `flash_erase_64k_mean` | 161607.062 | us |
| `flash_erase_4k_p50` | 53667.000 | us |
| `flash_erase_4k_p99` | 58735.000 | us |
| `flash_erase_4k_p999` | 58735.000 | us |
| `flash_erase_4k_max` | 59241.000 | us |
| `flash_erase_4k_mean` | 54208.500 | us |
| `flash_erase_4k_blank_p50` | 1370.000 | us |
| `flash_erase_4k_blank_p99` | 1592.000 | us |
| `flash_erase_4k_blank_p999` | 1592.000 | us |
| `flash_erase_4k_blank_max` | 1763.000 | us |
| `flash_erase_4k_blank_mean` | 1426.562 | us |
| `flash_program_256_p50` | 693.000 | us |
| `flash_program_256_p99` | 1635.000 | us |
| `flash_program_256_p999` | 1656.000 | us |
| `flash_program_256_max` | 1671.000 | us |
| `flash_program_256_mean` | 717.570 | us |
| `flash_program_rate` | 0.373 | MB/s |
| `flash_append_frame_p50` | 397.000 | us |
| `flash_append_frame_p99` | 1236.000 | us |
| `flash_append_frame_p999` | 1472.000 | us |
| `flash_append_frame_max` | 1560.000 | us |
| `flash_append_frame_mean` | 411.690 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.451 | MB/s |
| `flash_read_64k` | 6.586 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.875 | us |
| `gptimer_1khz_lateness_p99` | 1.733 | us |
| `gptimer_1khz_lateness_p999` | 1.750 | us |
| `gptimer_1khz_lateness_max` | 2.550 | us |
| `gptimer_1khz_lateness_mean` | 0.875 | us |
| `gptimer_isr_to_task_p50` | 2.854 | us |
| `gptimer_isr_to_task_p99` | 2.854 | us |
| `gptimer_isr_to_task_p999` | 3.242 | us |
| `gptimer_isr_to_task_max` | 5.258 | us |
| `gptimer_isr_to_task_mean` | 2.856 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 3.900 | us |
| `control_100hz_wake_p99` | 5.304 | us |
| `control_100hz_wake_p999` | 5.333 | us |
| `control_100hz_wake_max` | 5.337 | us |
| `control_100hz_wake_mean` | 3.861 | us |
| `control_100hz_frame_work_p50` | 470.714 | us |
| `control_100hz_frame_work_p99` | 614.721 | us |
| `control_100hz_frame_work_p999` | 623.533 | us |
| `control_100hz_frame_work_max` | 1544.478 | us |
| `control_100hz_frame_work_mean` | 480.358 | us |
| `control_100hz_frame_total_p50` | 473.872 | us |
| `control_100hz_frame_total_p99` | 617.659 | us |
| `control_100hz_frame_total_p999` | 628.383 | us |
| `control_100hz_frame_total_max` | 1549.777 | us |
| `control_100hz_frame_total_mean` | 483.621 | us |
| `control_100hz_between_work_p50` | 51.600 | us |
| `control_100hz_between_work_p99` | 76.037 | us |
| `control_100hz_between_work_p999` | 78.474 | us |
| `control_100hz_between_work_max` | 127.049 | us |
| `control_100hz_between_work_mean` | 52.979 | us |
| `control_100hz_between_total_p50` | 55.950 | us |
| `control_100hz_between_total_p99` | 80.320 | us |
| `control_100hz_between_total_p999` | 83.741 | us |
| `control_100hz_between_total_max` | 131.362 | us |
| `control_100hz_between_total_mean` | 57.438 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 3.904 | us |
| `control_400hz_wake_p99` | 5.304 | us |
| `control_400hz_wake_p999` | 5.333 | us |
| `control_400hz_wake_max` | 5.337 | us |
| `control_400hz_wake_mean` | 3.855 | us |
| `control_400hz_frame_work_p50` | 477.497 | us |
| `control_400hz_frame_work_p99` | 622.179 | us |
| `control_400hz_frame_work_p999` | 632.396 | us |
| `control_400hz_frame_work_max` | 1546.773 | us |
| `control_400hz_frame_work_mean` | 486.684 | us |
| `control_400hz_frame_total_p50` | 480.609 | us |
| `control_400hz_frame_total_p99` | 625.096 | us |
| `control_400hz_frame_total_p999` | 635.346 | us |
| `control_400hz_frame_total_max` | 1552.065 | us |
| `control_400hz_frame_total_mean` | 489.928 | us |
| `control_400hz_between_work_p50` | 50.346 | us |
| `control_400hz_between_work_p99` | 76.087 | us |
| `control_400hz_between_work_p999` | 77.520 | us |
| `control_400hz_between_work_max` | 125.549 | us |
| `control_400hz_between_work_mean` | 52.893 | us |
| `control_400hz_between_total_p50` | 55.445 | us |
| `control_400hz_between_total_p99` | 80.666 | us |
| `control_400hz_between_total_p999` | 82.766 | us |
| `control_400hz_between_total_max` | 129.862 | us |
| `control_400hz_between_total_mean` | 57.358 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 8.696 | us |
| `notify_round_trip_same_core_p99` | 8.783 | us |
| `notify_round_trip_same_core_p999` | 13.596 | us |
| `notify_round_trip_same_core_max` | 256.357 | us |
| `notify_round_trip_same_core_mean` | 8.790 | us |
| `thread_yield` | 3435.944 | ns |
| `atomic_fetch_add` | 46.094 | ns |
| `mutex_lock_unlock` | 1477.495 | ns |
| `esp_timer_read` | 878.775 | ns |
| `cycle_read` | 33.508 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 28.200 | C |
| `die_end` | 28.200 | C |
<!-- coludo_bench: end of the generated part -->
