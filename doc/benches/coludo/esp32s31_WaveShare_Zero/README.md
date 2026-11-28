# coludo_bench: esp32s31_WaveShare_Zero

A **WaveShare ESP32-S31-Zero** (one of five alike), silicon v0.0 with ROM esp32s31-20251218, USB console
1C:29:04:D0:AC:78: two of Espressif's HP RISC-V cores at 320 MHz (measured 320.0) beside the LP core -- the P4's core
ids (marchid 0x80000003, mimpid 1), single-precision FPU -- with a 16 KB L1 instruction cache, a 64 KB L1 data cache and
no L2, 483-493 KB of internal heap, 16 MB octal PSRAM (AP Memory, 128 Mbit, 4th generation) at 200 MHz, and 32 MB flash
(GigaDevice GD25Q256, JEDEC 0xc84019) in DIO at 80 MHz under a 16 MB table. A preview target of ESP-IDF master alone:
built against v6.1-dev-9359-g4109c8923a51 from `src/avionics/bench_s31`, a workspace of its own (esp-idf-sys 0.38.1 with
the chip patched in; the five esp-idf-hal items the runner uses written over ESP-IDF's C API). Three variants on suite
3, this unit throughout: `s31` (code from the flash, 18:17), `s31-xip` (code and read-only data from the PSRAM, as the
P4 rows run theirs, 18:22) and `s31-xip-zb` (stage 2: Zcb, Zba, Zbb, Zbs and Zbc compiled in, 18:23; the generated part
below is its run), against the P4 v1.3's suite-3 run (`esp32p4v1.3_WaveShare`, 360 MHz).

| group against the P4 v1.3 (metrics) | `s31` | per clock | `s31-xip` | per clock | `s31-xip-zb` | per clock |
|---|---:|---:|---:|---:|---:|---:|
| cpu (18) | 0.89x | 1.00x | 0.89x | 1.00x | 0.89x | 1.00x |
| memory, internal SRAM (6) | 1.18x | 1.32x | 1.18x | 1.32x | 1.18x | 1.32x |
| psram (11) | 0.98x | 1.10x | 0.98x | 1.10x | 0.98x | 1.10x |
| codec (9) | 0.88x | 1.00x | 0.88x | 0.99x | 0.92x | 1.03x |
| flight (32) | 0.42x | 0.47x | 0.65x | 0.73x | 0.68x | 0.77x |
| storage (13), this board's flash part | 1.08x | -- | 1.12x | -- | 1.13x | -- |
| timing (31; 2 of them the notify round trip across the two cores) | 0.54x | 0.61x | 0.84x | 0.95x | 0.90x | 1.01x |

- The probe finds `misa` `abcfimnsux`: M, A, F, Zba, Zbb, Zbs, Zbc, Zcb and Zcmp run, while D, Zbkb and Zicond trap --
  the P4 v3.2's instruction set, plus misa's S, supervisor mode, which neither P4 reports. ESP-IDF's soc caps give it
  the P4's PMP and PMA (128-byte granules, the IRAM/DRAM split by PMP), its access-permission manager a control filter
  besides, and WFE. **Portable score 97 (`s31`), 99 (`s31-xip-zb`)**: third, after the P4 v3.2 (115) and the P4 v1.3
  (100), at 320 MHz against their 400 and 360; per clock the P4's in integer, float and codec work (1.00x,
  1.00-1.03x): the P4 v3.2's core at 320 MHz, beside a memory system of its own (below).
- Internal SRAM reads and writes about 1 GB/s (1017 MB/s on 64 KB, 3.2 bytes a cycle; the P4 v1.3's 1138), but a
  dependent load takes 6.5 ns, 2.1 cycles, where the P4's takes 30.9 ns: the memory group's 1.18x. PSRAM beyond the
  cache reads 121 MB/s and writes 103 MB/s with 428 ns of latency (the P4 v1.3's hex PSRAM at 200 MHz: 126, 88 MB/s,
  458 ns).
- **Code placement decides the control tick.** From the DIO flash (`s31`) its steps with a frame average 234 us
  SETTING, 247 BOOSTING, 238 GLIDING, 242 LANDING, about 7x the P4 v1.3's (33, 38, 38, 38 us), while its parts run at
  the clock ratio (PID step 220-228 ns against 196, attitude step 11.1 us against 9.3): the tick's code misses the 16
  KB instruction cache, and the S31 has no L2 behind it. From the PSRAM (`s31-xip`) the same steps run 2.1-3.8x faster
  (61, 117, 96, 96 us); with Zb and Zcb compiled in (`s31-xip-zb`) 1.06-1.27x faster again, 49, 110, 78 and 79 us, p99
  66-121 us, where the P4 v3.2's tick gained 2% from Zb: here the denser code misses the cache less.
- **The paced control loop holds 400 Hz**, in one thread on core 1 with core 0 idle, so its spare is one core's: in
  `s31-xip-zb` a step with a frame is done 128 us p99 after its ISR at 100 and at 400 Hz, 0 missed, the longest step
  205 us: **19.5x spare over coludo's 200 Hz floor** (the P4s' 33-34x; from the flash, `s31`: 334 us p99, 1.2 ms
  longest, 7.5x). The timer ISR wakes its task in 4.3-4.4 us (the P4 v1.3's 4.9), a notify round trip takes 13.6 us
  on one core and 15.1 us across (16.7, 17.5), a std Mutex lock and unlock 2.8 us (4.2).
- The flash part in DIO at 80 MHz reads 7.4-7.8 MB/s (the P4 v1.3's QIO part 11.7), erases 4 KB in 19 ms (26) and
  programs 256 B in 477-507 us (551); the ring's frame append takes 313-342 us p50 (368). The slower ends are `s31`,
  whose code in the flash makes ESP-IDF park core 1 for each call.
- The internal heap's low-water mark was 98-109 KB with the TMS-8 config loaded (the P4 v1.3's 227 KB, the C5's 39 KB).
  The die read 36-38 °C at the start and the end of the performance stage.
- **Running it**: the S31's ROM loader with esptool 5.3.0 writes and verifies without the stub at 115200, but its
  read-flash returns one and the same stream at every address (esptool 5.6.0 too, stub or ROM; raw SPI reads and the
  ROM's MD5 are right), so flash.sh checks the table by MD5; after a baud change the next command failed, and esptool
  5.6.0 could not attach the flash at all. A plain reset after an esptool session falls back into download mode, as
  the C5's does: flash.sh leaves with a watchdog reset. The unit's factory self-test (`board_test`, ESP-IDF 08e0d30a)
  was erased (the operator: no backup, four more units alike).
- **Rust on the S31, the gaps (2026-11-14)**, for a firmware port as much as for the bench:
  - **std on ESP-IDF, coludo's way, is not supported yet.** esp-idf-sys 0.38.1, the newest, has no ESP32-S31 in its
    chip table; `bench_s31/vendor.sh` adds it (three hunks). esp-idf-hal 0.47.0 and esp-idf-svc 0.53.0, the newest,
    have no pins or peripherals for it, so nothing built on them compiles: their GPIO, I2C, SPI, UART, LEDC (the
    servos), SD and Wi-Fi drivers. The bench uses five hal items, written over ESP-IDF's C API in `bench_s31/svc`; a
    firmware port needs its drivers' hal parts the same way (esp-idf-sys's bindings of the C drivers work) or a patched
    esp-idf-hal. esp-idf-sys builds against ESP-IDF master with a warning, master not being a release.
  - **ESP-IDF itself has the S31 as a preview target, on master only** (v6.1-dev; no release yet): the factory test
    was built on master of 2026-08-03, this bench on master of 2026-11-12. ESP-IDF v6 adds `esp_psram` to a build only
    when a component requires it (esp-idf-sys builds every component, so the PSRAM is there).
  - **The Rust target is the P4's** (`riscv32imafc-esp-espidf`, Tier 3, build-std), with Zba, Zbb, Zbs, Zbc, Zcb,
    Zcmp, Zcmt and Zicond as target features. Espressif's PIE SIMD (`xespv`) and hardware loops (`xesploop`) are not in
    Rust's LLVM: SIMD only from C or assembly in an ESP-IDF component, called over FFI, or esp-dsp. Measured here in C,
    PIE adds 20x (int8 lanes), 9x (int16), 4.6x (int32) and copies 3.9x (about 2 GB/s) faster than plain C in
    internal SRAM, 1-1.9x in PSRAM.
  - **Bare metal (no_std) knows the chip**: esp-hal 1.2.2 has an `esp32s31` feature, esp-rom-sys 0.1.5 too, and
    esp-radio 1.0.0-beta.1 a driver for its radio. That is a path for a no_std runner like the RP2350's; not tried
    here.
  - **Tools**: esptool 5.3.0 flashes it (no stub, at 115200); 5.6.0 cannot attach its flash, and read-flash returns
    wrong data in both. espflash 4.6.0 takes `--chip esp32s31` (not tried on the board).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-14T182345_b66329449100_s31-xip-zb.csv`](2026-11-14T182345_b66329449100_s31-xip-zb.csv) (console: [`2026-11-14T182345_b66329449100_s31-xip-zb.log`](2026-11-14T182345_b66329449100_s31-xip-zb.log)), board `s31_zero_1c2904d0ac78`, variant `s31-xip-zb`, commit `b66329449100`.

| probe | result | detail |
|---|---|---|
| `misa` | 0x40943127 | abcfimnsux |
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
| `internal_ram` | 482 | KB heap |
| `dma_ram` | 450 | KB heap |
| `psram` | pass | 16 MB |
| `flash_id` | 0xc84019 | JEDEC |
| `flash` | pass | 32 MB physical, 16 MB in the image |
| `temperature_sensor` | pass | on-die |
| `cycle_counter` | pass | 320.0 MHz |

| build and chip | |
|---|---|
| `board` | s31_zero_1c2904d0ac78  |
| `suite` | 3  |
| `platform` | s31-xip-zb  |
| `mcu` | esp32s31  |
| `commit` | b66329449100  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | a,c,f,m,zaamo,zalrsc,zba,zbb,zbc,zbkc,zbs,zca,zcb,zicsr,zmmul  |
| `idf` | v6.1-dev-9359-g4109c8923a51  |
| `chip_model` | 32  |
| `chip_revision` | v0.0  |
| `cores` | 2  |
| `chip_features` | 0x000000f2  |
| `cpu_mhz_configured` | 320  |
| `mac` | 1c:29:04:d0:ac:78  |
| `cpu_clock_measured` | 320.000 MHz |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 302.149 | MOPS |
| `i32_mul_add` | 302.150 | MOPS |
| `i32_div` | 59.738 | ns |
| `i64_mul` | 65.989 | ns |
| `i64_div` | 150.783 | ns |
| `f32_add` | 25.149 | ns |
| `f32_mul` | 25.149 | ns |
| `f32_div` | 94.346 | ns |
| `f32_mul_add` | 294.105 | MFLOPS |
| `f32_sqrt_libm` | 238.852 | ns |
| `f32_sin_libm` | 3857.358 | ns |
| `f32_atan2_libm` | 345.395 | ns |
| `f32_sqrt_native` | 91.226 | ns |
| `f32_sin_native` | 276.649 | ns |
| `f32_atan2_native` | 625.228 | ns |
| `f32_fma_native` | 547.198 | MFLOPS |
| `f64_add` | 260.906 | ns |
| `f64_mul` | 257.735 | ns |
| `f64_div` | 868.019 | ns |
| `f64_sqrt_libm` | 534.198 | ns |
| `f64_sin_libm` | 4696.806 | ns |
| `f64_sin_native` | 4185.062 | ns |
| `crc32_16k` | 31.810 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 482.925 | KB |
| `internal_heap_free` | 394.569 | KB |
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 1003.994 | MB/s |
| `internal_write_4k` | 1003.106 | MB/s |
| `internal_copy_4k` | 504.456 | MB/s |
| `internal_read_64k` | 1017.214 | MB/s |
| `internal_write_64k` | 1017.144 | MB/s |
| `internal_copy_64k` | 518.235 | MB/s |
| `internal_latency_16k` | 6.547 | ns |
| `internal_latency_256k` | 6.547 | ns |
| `psram_offered` | 14336.000 | KB |
| `psram_read_4k` | 1004.050 | MB/s |
| `psram_write_4k` | 1003.126 | MB/s |
| `psram_copy_4k` | 502.921 | MB/s |
| `psram_read_64k` | 1017.206 | MB/s |
| `psram_write_64k` | 1017.157 | MB/s |
| `psram_copy_64k` | 56.551 | MB/s |
| `psram_read_512k` | 121.227 | MB/s |
| `psram_write_512k` | 102.672 | MB/s |
| `psram_copy_512k` | 56.565 | MB/s |
| `psram_read_4m` | 121.228 | MB/s |
| `psram_write_4m` | 102.670 | MB/s |
| `psram_copy_4m` | 56.566 | MB/s |
| `psram_latency_16k` | 6.547 | ns |
| `psram_latency_256k` | 429.451 | ns |
| `psram_latency_4m` | 427.954 | ns |
| `internal_heap_free_end` | 240.386 | KB |
| `internal_heap_lowest` | 98.047 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 16778.995 | ns |
| `wrap_row` | 4026.871 | ns |
| `classify_wrapped_row` | 5473.919 | ns |
| `chunk_200b` | 7222.583 | ns |
| `chunk_200b_decode` | 6533.801 | ns |
| `block_header_encode` | 2543.401 | ns |
| `block_header_decode` | 4055.747 | ns |
| `cc_build_reply` | 85416.777 | ns |
| `cc_parse_command` | 54811.866 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 5968.168 | us |
| `boot_topology` | 1025.749 | us |
| `databoard_push` | 122.585 | ns |
| `databoard_read_2_sources` | 232.322 | ns |
| `pid_step` | 220.102 | ns |
| `mixer_mix` | 535.047 | ns |
| `attitude_step` | 11149.693 | ns |
| `sim_link_encode` | 4239.359 | ns |
| `sim_link_decode` | 4880.107 | ns |
| `boot_control_core` | 1952.383 | us |
| `tick_setting_frame_p50` | 46.831 | us |
| `tick_setting_frame_p99` | 65.784 | us |
| `tick_setting_frame_p999` | 71.084 | us |
| `tick_setting_frame_max` | 156.763 | us |
| `tick_setting_frame_mean` | 48.524 | us |
| `tick_setting_between_p50` | 15.053 | us |
| `tick_setting_between_p99` | 33.813 | us |
| `tick_setting_between_p999` | 41.234 | us |
| `tick_setting_between_max` | 41.388 | us |
| `tick_setting_between_mean` | 18.916 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 108.922 | us |
| `tick_boosting_frame_p99` | 120.938 | us |
| `tick_boosting_frame_p999` | 121.566 | us |
| `tick_boosting_frame_max` | 121.656 | us |
| `tick_boosting_frame_mean` | 110.033 | us |
| `tick_boosting_between_p50` | 51.256 | us |
| `tick_boosting_between_p99` | 60.828 | us |
| `tick_boosting_between_p999` | 64.506 | us |
| `tick_boosting_between_max` | 68.700 | us |
| `tick_boosting_between_mean` | 52.581 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 74.103 | us |
| `tick_gliding_frame_p99` | 112.688 | us |
| `tick_gliding_frame_p999` | 120.641 | us |
| `tick_gliding_frame_max` | 175.006 | us |
| `tick_gliding_frame_mean` | 78.394 | us |
| `tick_gliding_between_p50` | 17.128 | us |
| `tick_gliding_between_p99` | 34.716 | us |
| `tick_gliding_between_p999` | 42.413 | us |
| `tick_gliding_between_max` | 43.078 | us |
| `tick_gliding_between_mean` | 19.244 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 74.972 | us |
| `tick_landing_frame_p99` | 109.288 | us |
| `tick_landing_frame_p999` | 112.997 | us |
| `tick_landing_frame_max` | 170.835 | us |
| `tick_landing_frame_mean` | 79.245 | us |
| `tick_landing_between_p50` | 17.119 | us |
| `tick_landing_between_p99` | 34.913 | us |
| `tick_landing_between_p999` | 34.997 | us |
| `tick_landing_between_max` | 35.063 | us |
| `tick_landing_between_mean` | 19.199 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 8.294 | us |
| `tick_done_frame_p99` | 20.053 | us |
| `tick_done_frame_p999` | 21.394 | us |
| `tick_done_frame_max` | 42.688 | us |
| `tick_done_frame_mean` | 10.137 | us |
| `tick_done_between_p50` | 8.284 | us |
| `tick_done_between_p99` | 12.241 | us |
| `tick_done_between_p999` | 12.353 | us |
| `tick_done_between_max` | 15.334 | us |
| `tick_done_between_mean` | 9.087 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 6.981 | us |
| `hitl_publish_p99` | 11.897 | us |
| `hitl_publish_p999` | 16.013 | us |
| `hitl_publish_max` | 19.613 | us |
| `hitl_publish_mean` | 7.417 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0x100000 |
| `flash_erase_64k_p50` | 98376.000 | us |
| `flash_erase_64k_p99` | 103074.000 | us |
| `flash_erase_64k_p999` | 103074.000 | us |
| `flash_erase_64k_max` | 103270.000 | us |
| `flash_erase_64k_mean` | 99113.688 | us |
| `flash_erase_4k_p50` | 19215.000 | us |
| `flash_erase_4k_p99` | 19947.000 | us |
| `flash_erase_4k_p999` | 19947.000 | us |
| `flash_erase_4k_max` | 19960.000 | us |
| `flash_erase_4k_mean` | 19410.750 | us |
| `flash_erase_4k_blank_p50` | 12730.000 | us |
| `flash_erase_4k_blank_p99` | 13338.000 | us |
| `flash_erase_4k_blank_p999` | 13338.000 | us |
| `flash_erase_4k_blank_max` | 13561.000 | us |
| `flash_erase_4k_blank_mean` | 12998.312 | us |
| `flash_program_256_p50` | 477.000 | us |
| `flash_program_256_p99` | 1254.000 | us |
| `flash_program_256_p999` | 1284.000 | us |
| `flash_program_256_max` | 1382.000 | us |
| `flash_program_256_mean` | 499.508 | us |
| `flash_program_rate` | 0.559 | MB/s |
| `flash_append_frame_p50` | 314.000 | us |
| `flash_append_frame_p99` | 1109.000 | us |
| `flash_append_frame_p999` | 1348.000 | us |
| `flash_append_frame_max` | 1440.000 | us |
| `flash_append_frame_mean` | 310.555 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 7.597 | MB/s |
| `flash_read_64k` | 7.760 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.013 | us |
| `gptimer_1khz_lateness_p99` | 0.025 | us |
| `gptimer_1khz_lateness_p999` | 0.025 | us |
| `gptimer_1khz_lateness_max` | 0.456 | us |
| `gptimer_1khz_lateness_mean` | 0.013 | us |
| `gptimer_isr_to_task_p50` | 4.338 | us |
| `gptimer_isr_to_task_p99` | 4.363 | us |
| `gptimer_isr_to_task_p999` | 4.363 | us |
| `gptimer_isr_to_task_max` | 4.775 | us |
| `gptimer_isr_to_task_mean` | 4.320 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 4.638 | us |
| `control_100hz_wake_p99` | 4.809 | us |
| `control_100hz_wake_p999` | 4.809 | us |
| `control_100hz_wake_max` | 4.809 | us |
| `control_100hz_wake_mean` | 4.556 | us |
| `control_100hz_frame_work_p50` | 79.513 | us |
| `control_100hz_frame_work_p99` | 123.716 | us |
| `control_100hz_frame_work_p999` | 124.206 | us |
| `control_100hz_frame_work_max` | 200.422 | us |
| `control_100hz_frame_work_mean` | 85.307 | us |
| `control_100hz_frame_total_p50` | 84.038 | us |
| `control_100hz_frame_total_p99` | 128.213 | us |
| `control_100hz_frame_total_p999` | 128.703 | us |
| `control_100hz_frame_total_max` | 205.060 | us |
| `control_100hz_frame_total_mean` | 89.743 | us |
| `control_100hz_between_work_p50` | 13.544 | us |
| `control_100hz_between_work_p99` | 31.950 | us |
| `control_100hz_between_work_p999` | 32.116 | us |
| `control_100hz_between_work_max` | 33.734 | us |
| `control_100hz_between_work_mean` | 15.822 | us |
| `control_100hz_between_total_p50` | 18.291 | us |
| `control_100hz_between_total_p99` | 36.706 | us |
| `control_100hz_between_total_p999` | 36.859 | us |
| `control_100hz_between_total_max` | 38.519 | us |
| `control_100hz_between_total_mean` | 20.497 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 4.641 | us |
| `control_400hz_wake_p99` | 4.819 | us |
| `control_400hz_wake_p999` | 4.831 | us |
| `control_400hz_wake_max` | 4.838 | us |
| `control_400hz_wake_mean` | 4.559 | us |
| `control_400hz_frame_work_p50` | 79.534 | us |
| `control_400hz_frame_work_p99` | 123.403 | us |
| `control_400hz_frame_work_p999` | 124.253 | us |
| `control_400hz_frame_work_max` | 196.913 | us |
| `control_400hz_frame_work_mean` | 85.242 | us |
| `control_400hz_frame_total_p50` | 83.881 | us |
| `control_400hz_frame_total_p99` | 127.781 | us |
| `control_400hz_frame_total_p999` | 128.647 | us |
| `control_400hz_frame_total_max` | 201.553 | us |
| `control_400hz_frame_total_mean` | 89.684 | us |
| `control_400hz_between_work_p50` | 13.775 | us |
| `control_400hz_between_work_p99` | 32.000 | us |
| `control_400hz_between_work_p999` | 32.263 | us |
| `control_400hz_between_work_max` | 32.894 | us |
| `control_400hz_between_work_mean` | 15.934 | us |
| `control_400hz_between_total_p50` | 18.488 | us |
| `control_400hz_between_total_p99` | 36.763 | us |
| `control_400hz_between_total_p999` | 36.988 | us |
| `control_400hz_between_total_max` | 37.675 | us |
| `control_400hz_between_total_mean` | 20.610 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 13.638 | us |
| `notify_round_trip_same_core_p99` | 19.488 | us |
| `notify_round_trip_same_core_p999` | 19.556 | us |
| `notify_round_trip_same_core_max` | 137.422 | us |
| `notify_round_trip_same_core_mean` | 13.765 | us |
| `notify_round_trip_cross_core_p50` | 15.088 | us |
| `notify_round_trip_cross_core_p99` | 19.741 | us |
| `notify_round_trip_cross_core_p999` | 22.703 | us |
| `notify_round_trip_cross_core_max` | 22.778 | us |
| `notify_round_trip_cross_core_mean` | 15.170 | us |
| `thread_yield` | 4745.909 | ns |
| `atomic_fetch_add` | 34.555 | ns |
| `mutex_lock_unlock` | 2835.266 | ns |
| `esp_timer_read` | 900.358 | ns |
| `cycle_read` | 21.962 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 37.000 | C |
| `die_end` | 38.000 | C |
<!-- coludo_bench: end of the generated part -->
