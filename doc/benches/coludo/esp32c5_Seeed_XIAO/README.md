# coludo_bench: esp32c5_Seeed_XIAO

A **Seeed Studio XIAO ESP32-C5** (silicon v1.0, USB console 38:44:BE:BE:0C:74): one RV32IMAC core at 240 MHz beside
the LP core, no FPU, 384 KB SRAM (358 KB of heap), 8 MB quad PSRAM (run at 80 MHz), 8 MB flash (JEDEC 0x852017).
Built `c5`, then `c5-zcb` (stage 2, the last bullet; the generated part below is its run), both on suites 1, 2 and 3,
this one unit throughout. The figures are suite 3's (`c5` 17:28, `c5-zcb` 17:30) against the C6's suite-3 run
(`esp32c6_WaveShare_4MB`, unit DC:1E:D5:96:46:AC, 160 MHz, the same code); the side-by-side metric table is in the
[common README](../README.md#the-esp32-c5-against-the-esp32-c6).

| group against the C6 (metrics) | `c5` faster | per clock | `c5-zcb` faster | per clock |
|---|---:|---:|---:|---:|
| cpu (18) | 1.58x | 1.06x | 1.58x | 1.06x |
| memory, internal SRAM (5) | 1.62x | 1.08x | 1.62x | 1.08x |
| codec (9) | 1.49x | 0.99x | 1.50x | 1.00x |
| flight (32) | 1.34x | 0.89x | 1.45x | 0.97x |
| timing (29) | 1.53x | 1.02x | 1.51x | 1.00x |
| storage (13), this board's flash part | 0.63x | -- | 0.65x | -- |

- The probe finds `misa` `acimnu`: M, A, Zcb and Zcmp run, while F, D, every Zb* and Zicond trap. Its core ids are
  the P4's (marchid 0x80000003, mimpid 1): the P4 v1.3's integer side without the FPU. The C6 is the older core
  (marchid 2), without Zcb and Zcmp, with misa's X (its own counter CSRs; the C5 reads the standard cycle CSR).
- The clock is 1.5x the C6's, and integer and codec work scale by about that (0.95-1.02x per clock in integer, 0.99x
  over the codec). Software float gains a little more (f32 divide 1.81x, f64 add 1.81x, f64 divide 1.87x; suite 1's
  divides, 1.9x and 2.0x, had an add on the chain), so the cpu group is 1.58x. Portable score 54 in `c5`, 55 in
  `c5-zcb`: the C6s 38, the RP2350Bs 56-58, the P4 v1.3 100.
- SRAM read and write scale by exactly the clock (764 MB/s against 508, read equal to write on both), but a dependent
  load takes 2.1 cycles against the C6's 3.0 (8.7 ns against 18.9), so the memory group is 1.08x per clock. Suite 1
  had them equal per clock only through its cases: 4 cycles a word and 7.1 a hop on its index chase, on both chips.
- The flight parts run 1.4-1.8x faster, the whole control tick less in `c5`: its steps with a frame average 416 us
  SETTING (the C6's 432), 496 us BOOSTING (544), 411 us GLIDING (525), 406 us LANDING (534), p99 0.53-0.54 ms in each
  (0.57-0.70), max up to 1.3 ms on both; the steps between 47-89 us (64-127). Suite 1's one series mixed the two. The
  tick runs much more code than the parts, from the same 80 MHz DIO flash through the cache on both chips, and stage
  2 shows that is what holds it back.
- **The paced control loop holds 400 Hz**: in `c5` a step with a frame is done 542 us p50 and 0.67 ms p99 after its
  ISR (the C6's 713 us and 0.89 ms), a step between 48 us p50 (85); 0 missed at 100 and 400 Hz. Suite 1's 133 us p50
  was one series over both. The timer ISR wakes its task in 2.7-2.9 us (4.3), a notify round trip takes 8.7 us (14.3).
- PSRAM beyond the cache reads 25 MB/s, writes 13.8 MB/s, with 1.26 us of latency: slower than the RP2350B (30 and
  9.7 MB/s, 463 ns) and the P4 v1.3 (126 and 88 MB/s, 458 ns) in read and latency, between them in write.
- The internal heap's low-water mark was 39 KB with the TMS-8 config loaded (the C6's 144 KB): 105 KB less SRAM, and
  IDF keeps allocations under 16 KB internal even with the PSRAM in malloc.
- Its flash erases a programmed 64 KB block and programs at about half the C6's speed (163 ms against 88, 0.37 MB/s
  against 0.71), a programmed 4 KB at 0.29x (55 ms against 16), a blank 4 KB 1.5x faster (1.4 ms against 2.1), and
  reads at about the same rate (6.6 MB/s against 6.3): the part, not the chip.
- esptool 5.3.0's flasher stub did not start in a flash's second session, and the chip then answered nothing until
  replugged (twice): the variant flashes through the ROM loader alone (`stub=no`). Without the stub its USB-Serial/JTAG
  still wedged when the second session reset it while the app was booting, so `flash.sh` holds a `stub=no` chip in its
  ROM loader from the first session to the last and leaves with a watchdog reset: a plain RTS reset put it straight
  back into download mode, silent.
- **Stage 2, `c5-zcb`** (Zcb compiled in, as the P4 v1.3's flight build has it; Zcmp left out, as there): every
  kernel, the memory and the codec stay at 1.00x (the flash 1.03x), and the steps with a frame move: means 276 us
  SETTING (416 in `c5`), 318 us BOOSTING (496), 361 us GLIDING (411), 360 us LANDING (406); p99 0.38-0.49 ms
  (0.53-0.54). The steps between do not (0.85-1.00x: 55-92 us against 47-89), and the app is only a few KB
  smaller, so where the code landed in the flash cache likely counts for more than Zcb's bytes: the tick is bound by
  fetching its code, and a rebuild can move it either way. The paced loop follows (frame work 1.14-1.19x, between
  0.88-0.92x; ISR-to-done 456 us p50, 0.60 ms p99 at 400 Hz, 0 missed).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T173056_9439d50c0a7e_c5-zcb.csv`](2026-11-08T173056_9439d50c0a7e_c5-zcb.csv) (console: [`2026-11-08T173056_9439d50c0a7e_c5-zcb.log`](2026-11-08T173056_9439d50c0a7e_c5-zcb.log)), board `xiao_c5_3844bebe0c74`, variant `c5-zcb`, commit `9439d50c0a7e`.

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
| `suite` | 3  |
| `platform` | c5-zcb  |
| `mcu` | esp32c5  |
| `commit` | 9439d50c0a7e  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,m,zaamo,zalrsc,zca,zcb,zmmul  |
| `idf` | v5.5.5  |
| `chip_model` | 23  |
| `chip_revision` | v1.0  |
| `cores` | 1  |
| `chip_features` | 0x00000052  |
| `cpu_mhz_configured` | 240  |
| `mac` | 38:44:be:fe:ff:be  |
| `cpu_clock_measured` | 239.998 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 226.664 | MOPS |
| `i32_mul_add` | 226.671 | MOPS |
| `i32_div` | 79.564 | ns |
| `i64_mul` | 88.034 | ns |
| `i64_div` | 201.529 | ns |
| `f32_add` | 225.979 | ns |
| `f32_mul` | 226.072 | ns |
| `f32_div` | 592.718 | ns |
| `f32_mul_add` | 4.897 | MFLOPS |
| `f32_sqrt_libm` | 452.057 | ns |
| `f32_sin_libm` | 4755.117 | ns |
| `f32_atan2_libm` | 4163.666 | ns |
| `f32_sqrt_native` | 473.495 | ns |
| `f32_sin_native` | 3375.457 | ns |
| `f32_atan2_native` | 6818.533 | ns |
| `f32_fma_native` | 1.593 | MFLOPS |
| `f64_add` | 347.670 | ns |
| `f64_mul` | 348.017 | ns |
| `f64_div` | 1093.132 | ns |
| `f64_sqrt_libm` | 704.446 | ns |
| `f64_sin_libm` | 6268.570 | ns |
| `f64_sin_native` | 5652.413 | ns |
| `crc32_16k` | 21.674 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 358.464 | KB |
| `internal_heap_free` | 276.452 | KB |
| `internal_offered` | 160.000 | KB |
| `internal_read_4k` | 753.548 | MB/s |
| `internal_write_4k` | 752.358 | MB/s |
| `internal_copy_4k` | 365.227 | MB/s |
| `internal_read_64k` | 763.623 | MB/s |
| `internal_write_64k` | 763.549 | MB/s |
| `internal_copy_64k` | 373.356 | MB/s |
| `internal_latency_16k` | 8.722 | ns |
| `psram_offered` | 7040.000 | KB |
| `psram_read_4k` | 421.811 | MB/s |
| `psram_write_4k` | 421.437 | MB/s |
| `psram_copy_4k` | 365.094 | MB/s |
| `psram_read_64k` | 25.123 | MB/s |
| `psram_write_64k` | 13.758 | MB/s |
| `psram_copy_64k` | 8.940 | MB/s |
| `psram_read_512k` | 25.138 | MB/s |
| `psram_write_512k` | 13.762 | MB/s |
| `psram_copy_512k` | 8.945 | MB/s |
| `psram_read_4m` | 25.148 | MB/s |
| `psram_write_4m` | 13.765 | MB/s |
| `psram_latency_16k` | 10.119 | ns |
| `psram_latency_256k` | 1259.254 | ns |
| `psram_latency_4m` | 1259.343 | ns |
| `internal_heap_free_end` | 122.937 | KB |
| `internal_heap_lowest` | 39.125 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 22176.249 | ns |
| `wrap_row` | 5458.124 | ns |
| `classify_wrapped_row` | 7682.691 | ns |
| `chunk_200b` | 10417.157 | ns |
| `chunk_200b_decode` | 9663.734 | ns |
| `block_header_encode` | 3436.139 | ns |
| `block_header_decode` | 5425.458 | ns |
| `cc_build_reply` | 93648.518 | ns |
| `cc_parse_command` | 63715.513 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 7027.901 | us |
| `boot_topology` | 1229.658 | us |
| `databoard_push` | 163.096 | ns |
| `databoard_read_2_sources` | 322.034 | ns |
| `pid_step` | 3101.859 | ns |
| `mixer_mix` | 10425.669 | ns |
| `attitude_step` | 122857.559 | ns |
| `sim_link_encode` | 5977.236 | ns |
| `sim_link_decode` | 6705.243 | ns |
| `boot_control_core` | 5127.308 | us |
| `tick_setting_frame_p50` | 258.860 | us |
| `tick_setting_frame_p99` | 415.553 | us |
| `tick_setting_frame_p999` | 423.944 | us |
| `tick_setting_frame_max` | 1280.283 | us |
| `tick_setting_frame_mean` | 275.725 | us |
| `tick_setting_between_p50` | 22.600 | us |
| `tick_setting_between_p99` | 194.660 | us |
| `tick_setting_between_p999` | 196.489 | us |
| `tick_setting_between_max` | 197.635 | us |
| `tick_setting_between_mean` | 55.322 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 313.327 | us |
| `tick_boosting_frame_p99` | 376.590 | us |
| `tick_boosting_frame_p999` | 378.052 | us |
| `tick_boosting_frame_max` | 854.580 | us |
| `tick_boosting_frame_mean` | 317.938 | us |
| `tick_boosting_between_p50` | 89.555 | us |
| `tick_boosting_between_p99` | 101.805 | us |
| `tick_boosting_between_p999` | 102.121 | us |
| `tick_boosting_between_max` | 268.248 | us |
| `tick_boosting_between_mean` | 92.375 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 348.002 | us |
| `tick_gliding_frame_p99` | 492.399 | us |
| `tick_gliding_frame_p999` | 519.512 | us |
| `tick_gliding_frame_max` | 1212.241 | us |
| `tick_gliding_frame_mean` | 360.737 | us |
| `tick_gliding_between_p50` | 54.717 | us |
| `tick_gliding_between_p99` | 80.376 | us |
| `tick_gliding_between_p999` | 83.863 | us |
| `tick_gliding_between_max` | 161.451 | us |
| `tick_gliding_between_mean` | 56.931 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 344.173 | us |
| `tick_landing_frame_p99` | 491.957 | us |
| `tick_landing_frame_p999` | 505.066 | us |
| `tick_landing_frame_max` | 1104.145 | us |
| `tick_landing_frame_mean` | 359.536 | us |
| `tick_landing_between_p50` | 53.080 | us |
| `tick_landing_between_p99` | 81.938 | us |
| `tick_landing_between_p999` | 83.130 | us |
| `tick_landing_between_max` | 83.176 | us |
| `tick_landing_between_mean` | 56.659 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 12.300 | us |
| `tick_done_frame_p99` | 55.521 | us |
| `tick_done_frame_p999` | 93.696 | us |
| `tick_done_frame_max` | 249.177 | us |
| `tick_done_frame_mean` | 16.492 | us |
| `tick_done_between_p50` | 12.042 | us |
| `tick_done_between_p99` | 17.513 | us |
| `tick_done_between_p999` | 20.675 | us |
| `tick_done_between_max` | 22.283 | us |
| `tick_done_between_mean` | 12.704 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 114.213 | us |
| `hitl_publish_p99` | 140.318 | us |
| `hitl_publish_p999` | 182.514 | us |
| `hitl_publish_max` | 203.855 | us |
| `hitl_publish_mean` | 116.000 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0x100000 |
| `flash_erase_64k_p50` | 162742.000 | us |
| `flash_erase_64k_p99` | 186224.000 | us |
| `flash_erase_64k_p999` | 186224.000 | us |
| `flash_erase_64k_max` | 189955.000 | us |
| `flash_erase_64k_mean` | 167787.812 | us |
| `flash_erase_4k_p50` | 54800.000 | us |
| `flash_erase_4k_p99` | 58512.000 | us |
| `flash_erase_4k_p999` | 58512.000 | us |
| `flash_erase_4k_max` | 61607.000 | us |
| `flash_erase_4k_mean` | 54774.375 | us |
| `flash_erase_4k_blank_p50` | 1356.000 | us |
| `flash_erase_4k_blank_p99` | 1582.000 | us |
| `flash_erase_4k_blank_p999` | 1582.000 | us |
| `flash_erase_4k_blank_max` | 2251.000 | us |
| `flash_erase_4k_blank_mean` | 1450.812 | us |
| `flash_program_256_p50` | 700.000 | us |
| `flash_program_256_p99` | 1457.000 | us |
| `flash_program_256_p999` | 1492.000 | us |
| `flash_program_256_max` | 1654.000 | us |
| `flash_program_256_mean` | 722.484 | us |
| `flash_program_rate` | 0.373 | MB/s |
| `flash_append_frame_p50` | 410.000 | us |
| `flash_append_frame_p99` | 1112.000 | us |
| `flash_append_frame_p999` | 1461.000 | us |
| `flash_append_frame_max` | 1565.000 | us |
| `flash_append_frame_mean` | 415.692 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 6.451 | MB/s |
| `flash_read_64k` | 6.588 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.092 | us |
| `gptimer_1khz_lateness_p99` | 0.092 | us |
| `gptimer_1khz_lateness_p999` | 0.092 | us |
| `gptimer_1khz_lateness_max` | 1.425 | us |
| `gptimer_1khz_lateness_mean` | 0.092 | us |
| `gptimer_isr_to_task_p50` | 2.742 | us |
| `gptimer_isr_to_task_p99` | 2.900 | us |
| `gptimer_isr_to_task_p999` | 3.533 | us |
| `gptimer_isr_to_task_max` | 5.217 | us |
| `gptimer_isr_to_task_mean` | 2.752 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 3.746 | us |
| `control_100hz_wake_p99` | 5.308 | us |
| `control_100hz_wake_p999` | 5.333 | us |
| `control_100hz_wake_max` | 5.346 | us |
| `control_100hz_wake_mean` | 4.150 | us |
| `control_100hz_frame_work_p50` | 457.657 | us |
| `control_100hz_frame_work_p99` | 601.004 | us |
| `control_100hz_frame_work_p999` | 613.933 | us |
| `control_100hz_frame_work_max` | 1546.677 | us |
| `control_100hz_frame_work_mean` | 468.578 | us |
| `control_100hz_frame_total_p50` | 460.736 | us |
| `control_100hz_frame_total_p99` | 604.716 | us |
| `control_100hz_frame_total_p999` | 617.654 | us |
| `control_100hz_frame_total_max` | 1552.022 | us |
| `control_100hz_frame_total_mean` | 472.167 | us |
| `control_100hz_between_work_p50` | 50.259 | us |
| `control_100hz_between_work_p99` | 76.417 | us |
| `control_100hz_between_work_p999` | 77.688 | us |
| `control_100hz_between_work_max` | 127.288 | us |
| `control_100hz_between_work_mean` | 52.797 | us |
| `control_100hz_between_total_p50` | 55.384 | us |
| `control_100hz_between_total_p99` | 80.826 | us |
| `control_100hz_between_total_p999` | 82.134 | us |
| `control_100hz_between_total_max` | 132.547 | us |
| `control_100hz_between_total_mean` | 57.508 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 3.767 | us |
| `control_400hz_wake_p99` | 5.308 | us |
| `control_400hz_wake_p999` | 5.321 | us |
| `control_400hz_wake_max` | 5.333 | us |
| `control_400hz_wake_mean` | 4.164 | us |
| `control_400hz_frame_work_p50` | 452.532 | us |
| `control_400hz_frame_work_p99` | 592.233 | us |
| `control_400hz_frame_work_p999` | 612.246 | us |
| `control_400hz_frame_work_max` | 1540.606 | us |
| `control_400hz_frame_work_mean` | 463.774 | us |
| `control_400hz_frame_total_p50` | 456.024 | us |
| `control_400hz_frame_total_p99` | 595.966 | us |
| `control_400hz_frame_total_p999` | 615.966 | us |
| `control_400hz_frame_total_max` | 1545.822 | us |
| `control_400hz_frame_total_mean` | 467.385 | us |
| `control_400hz_between_work_p50` | 50.459 | us |
| `control_400hz_between_work_p99` | 76.355 | us |
| `control_400hz_between_work_p999` | 80.517 | us |
| `control_400hz_between_work_max` | 129.267 | us |
| `control_400hz_between_work_mean` | 52.910 | us |
| `control_400hz_between_total_p50` | 55.596 | us |
| `control_400hz_between_total_p99` | 80.688 | us |
| `control_400hz_between_total_p999` | 85.742 | us |
| `control_400hz_between_total_max` | 134.526 | us |
| `control_400hz_between_total_mean` | 57.628 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 8.746 | us |
| `notify_round_trip_same_core_p99` | 8.900 | us |
| `notify_round_trip_same_core_p999` | 13.688 | us |
| `notify_round_trip_same_core_max` | 259.272 | us |
| `notify_round_trip_same_core_mean` | 8.832 | us |
| `thread_yield` | 3452.525 | ns |
| `atomic_fetch_add` | 46.080 | ns |
| `mutex_lock_unlock` | 1492.276 | ns |
| `esp_timer_read` | 879.014 | ns |
| `cycle_read` | 33.496 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 30.200 | C |
| `die_end` | 30.200 | C |
<!-- coludo_bench: end of the generated part -->
