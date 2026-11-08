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
The latest run: [`2026-11-08T154432_884517ee3e16_c5-zcb.csv`](2026-11-08T154432_884517ee3e16_c5-zcb.csv) (console: [`2026-11-08T154432_884517ee3e16_c5-zcb.log`](2026-11-08T154432_884517ee3e16_c5-zcb.log)), board `xiao_c5_3844bebe0c74`, variant `c5-zcb`, commit `884517ee3e16`.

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
| `platform` | c5-zcb  |
| `mcu` | esp32c5  |
| `commit` | 884517ee3e16  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,m,zaamo,zalrsc,zca,zcb,zmmul  |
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
| `i32_add_xor_shift` | 226.664 | MOPS |
| `i32_mul_add` | 226.667 | MOPS |
| `i32_div` | 79.551 | ns |
| `i64_mul` | 88.036 | ns |
| `i64_div` | 201.597 | ns |
| `f32_add` | 226.084 | ns |
| `f32_mul` | 226.292 | ns |
| `f32_div` | 746.175 | ns |
| `f32_mul_add` | 4.897 | MFLOPS |
| `f32_sqrt_libm` | 590.521 | ns |
| `f32_sin_libm` | 4769.711 | ns |
| `f32_atan2_libm` | 4164.794 | ns |
| `f32_sqrt_native` | 615.905 | ns |
| `f32_sin_native` | 3432.900 | ns |
| `f32_atan2_native` | 6825.476 | ns |
| `f32_fma_native` | 1.595 | MFLOPS |
| `f64_add` | 348.081 | ns |
| `f64_mul` | 347.982 | ns |
| `f64_div` | 1330.898 | ns |
| `f64_sqrt_libm` | 854.738 | ns |
| `f64_sin_libm` | 6270.348 | ns |
| `f64_sin_native` | 5679.690 | ns |
| `crc32_16k` | 21.672 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 358.464 | KB |
| `internal_heap_free` | 276.452 | KB |
| `internal_offered` | 160.000 | KB |
| `internal_read_4k` | 237.538 | MB/s |
| `internal_write_4k` | 237.775 | MB/s |
| `internal_copy_4k` | 365.771 | MB/s |
| `internal_read_64k` | 238.759 | MB/s |
| `internal_write_64k` | 238.783 | MB/s |
| `internal_copy_64k` | 373.412 | MB/s |
| `internal_latency_16k` | 29.653 | ns |
| `psram_offered` | 7040.000 | KB |
| `psram_read_4k` | 237.710 | MB/s |
| `psram_write_4k` | 190.426 | MB/s |
| `psram_copy_4k` | 365.637 | MB/s |
| `psram_read_64k` | 25.168 | MB/s |
| `psram_write_64k` | 13.771 | MB/s |
| `psram_copy_64k` | 8.940 | MB/s |
| `psram_read_512k` | 25.192 | MB/s |
| `psram_write_512k` | 13.777 | MB/s |
| `psram_copy_512k` | 8.945 | MB/s |
| `psram_read_4m` | 25.197 | MB/s |
| `psram_write_4m` | 13.778 | MB/s |
| `psram_latency_16k` | 29.653 | ns |
| `psram_latency_256k` | 1274.097 | ns |
| `psram_latency_4m` | 1273.200 | ns |
| `internal_heap_free_end` | 131.620 | KB |
| `internal_heap_lowest` | 42.594 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 22076.993 | ns |
| `wrap_row` | 5446.698 | ns |
| `classify_wrapped_row` | 7674.591 | ns |
| `chunk_200b` | 10415.351 | ns |
| `chunk_200b_decode` | 9647.136 | ns |
| `block_header_encode` | 3435.675 | ns |
| `block_header_decode` | 5446.779 | ns |
| `cc_build_reply` | 93447.042 | ns |
| `cc_parse_command` | 63782.797 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 7022.705 | us |
| `boot_topology` | 1243.875 | us |
| `databoard_push` | 163.098 | ns |
| `databoard_read_2_sources` | 322.071 | ns |
| `pid_step` | 3102.231 | ns |
| `mixer_mix` | 10393.313 | ns |
| `attitude_step` | 122875.481 | ns |
| `sim_link_encode` | 5978.453 | ns |
| `sim_link_decode` | 6694.592 | ns |
| `boot_control_core` | 5208.072 | us |
| `tick_setting_p50` | 170.829 | us |
| `tick_setting_p99` | 350.938 | us |
| `tick_setting_p999` | 358.846 | us |
| `tick_setting_max` | 1276.311 | us |
| `tick_setting_mean` | 142.609 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_p50` | 244.588 | us |
| `tick_boosting_p99` | 294.901 | us |
| `tick_boosting_p999` | 346.092 | us |
| `tick_boosting_max` | 843.860 | us |
| `tick_boosting_mean` | 175.357 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_p50` | 129.171 | us |
| `tick_gliding_p99` | 409.401 | us |
| `tick_gliding_p999` | 428.963 | us |
| `tick_gliding_max` | 1184.110 | us |
| `tick_gliding_mean` | 168.528 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_p50` | 61.517 | us |
| `tick_landing_p99` | 427.101 | us |
| `tick_landing_p999` | 439.238 | us |
| `tick_landing_max` | 1062.423 | us |
| `tick_landing_mean` | 170.848 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_p50` | 12.238 | us |
| `tick_done_p99` | 33.196 | us |
| `tick_done_p999` | 92.658 | us |
| `tick_done_max` | 267.509 | us |
| `tick_done_mean` | 14.663 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 113.659 | us |
| `hitl_publish_p99` | 132.792 | us |
| `hitl_publish_p999` | 176.609 | us |
| `hitl_publish_max` | 204.209 | us |
| `hitl_publish_mean` | 113.692 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0x100000 |
| `flash_erase_64k_p50` | 163242.000 | us |
| `flash_erase_64k_p99` | 182097.000 | us |
| `flash_erase_64k_p999` | 182097.000 | us |
| `flash_erase_64k_max` | 186305.000 | us |
| `flash_erase_64k_mean` | 166243.438 | us |
| `flash_erase_4k_p50` | 54128.000 | us |
| `flash_erase_4k_p99` | 59604.000 | us |
| `flash_erase_4k_p999` | 59604.000 | us |
| `flash_erase_4k_max` | 62207.000 | us |
| `flash_erase_4k_mean` | 54865.312 | us |
| `flash_erase_4k_blank_p50` | 1401.000 | us |
| `flash_erase_4k_blank_p99` | 1571.000 | us |
| `flash_erase_4k_blank_p999` | 1571.000 | us |
| `flash_erase_4k_blank_max` | 1939.000 | us |
| `flash_erase_4k_blank_mean` | 1444.188 | us |
| `flash_program_256_p50` | 678.000 | us |
| `flash_program_256_p99` | 1494.000 | us |
| `flash_program_256_p999` | 1593.000 | us |
| `flash_program_256_max` | 1613.000 | us |
| `flash_program_256_mean` | 695.547 | us |
| `flash_program_rate` | 0.390 | MB/s |
| `flash_append_frame_p50` | 392.000 | us |
| `flash_append_frame_p99` | 1201.000 | us |
| `flash_append_frame_p999` | 1433.000 | us |
| `flash_append_frame_max` | 1496.000 | us |
| `flash_append_frame_mean` | 401.797 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.451 | MB/s |
| `flash_read_64k` | 6.585 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.000 | us |
| `gptimer_1khz_lateness_p99` | 0.000 | us |
| `gptimer_1khz_lateness_p999` | 0.000 | us |
| `gptimer_1khz_lateness_max` | 0.000 | us |
| `gptimer_1khz_lateness_mean` | 0.000 | us |
| `gptimer_isr_to_task_p50` | 2.854 | us |
| `gptimer_isr_to_task_p99` | 2.854 | us |
| `gptimer_isr_to_task_p999` | 2.892 | us |
| `gptimer_isr_to_task_max` | 5.304 | us |
| `gptimer_isr_to_task_mean` | 2.855 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 2.950 | us |
| `control_100hz_wake_p99` | 3.021 | us |
| `control_100hz_wake_p999` | 3.029 | us |
| `control_100hz_wake_max` | 5.258 | us |
| `control_100hz_wake_mean` | 2.950 | us |
| `control_100hz_work_p50` | 129.096 | us |
| `control_100hz_work_p99` | 616.072 | us |
| `control_100hz_work_p999` | 638.980 | us |
| `control_100hz_work_max` | 1552.844 | us |
| `control_100hz_work_mean` | 268.977 | us |
| `control_100hz_total_p50` | 132.046 | us |
| `control_100hz_total_p99` | 619.055 | us |
| `control_100hz_total_p999` | 641.905 | us |
| `control_100hz_total_max` | 1558.103 | us |
| `control_100hz_total_mean` | 271.927 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 2.950 | us |
| `control_400hz_wake_p99` | 3.021 | us |
| `control_400hz_wake_p999` | 3.046 | us |
| `control_400hz_wake_max` | 5.333 | us |
| `control_400hz_wake_mean` | 2.949 | us |
| `control_400hz_work_p50` | 118.859 | us |
| `control_400hz_work_p99` | 622.530 | us |
| `control_400hz_work_p999` | 637.080 | us |
| `control_400hz_work_max` | 1552.582 | us |
| `control_400hz_work_mean` | 270.352 | us |
| `control_400hz_total_p50` | 121.809 | us |
| `control_400hz_total_p99` | 625.555 | us |
| `control_400hz_total_p999` | 640.055 | us |
| `control_400hz_total_max` | 1557.915 | us |
| `control_400hz_total_mean` | 273.301 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 8.721 | us |
| `notify_round_trip_same_core_p99` | 8.833 | us |
| `notify_round_trip_same_core_p999` | 13.571 | us |
| `notify_round_trip_same_core_max` | 261.350 | us |
| `notify_round_trip_same_core_mean` | 8.802 | us |
| `thread_yield` | 3465.253 | ns |
| `atomic_fetch_add` | 46.082 | ns |
| `mutex_lock_unlock` | 1488.461 | ns |
| `esp_timer_read` | 879.739 | ns |
| `cycle_read` | 33.504 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 30.200 | C |
| `die_end` | 31.200 | C |
<!-- coludo_bench: end of the generated part -->
