# coludo_bench: esp32s3_HW678

A board marked **HW678** with no maker's name, sold as **YD-ESP32-S3-WROOM-1-N16R8** at about a third of the P4-WIFI6's
price; this unit, the dearer IPEX-antenna version, is $8.69 under the P4-WIFI6 ($8.51 in the 11.11 sale; the operator,
2026-11-16). It has the layout of VCC-GND Studio's YD-ESP32-S3 (源地, "source" and "ground": VCC-GND), which that studio
says is widely copied, so this is likely a copy: 44 header pins (2 x 22, the ESP32-S3-DevKitC-1's), two USB-OTG pads on
the bottom, and an RGB LED its factory image drove (`led_strip`, ESP-IDF v4.4-dev, 2021-08-17). The unit, USB console
A4:CB:8F:EE:6F:C0, is an ESP32-S3R8 (QFN56, silicon v0.2) on an N16R8 ESP32-S3-WROOM-1 module in its IPEX-connector
version:
- two Xtensa LX7 cores at 240 MHz (measured 240.0): single-precision FPU, MAC16, Espressif's PIE (128-bit SIMD);
- 512 KB SRAM: 422 KB of internal heap with ESP-IDF's caches, 374 KB with the largest;
- 8 MB octal PSRAM in the package (AP Memory, 3.3 V) at 80 MHz; it takes GPIO35-37 off the header;
- 16 MB quad flash (JEDEC 0x684018) in DIO at 80 MHz under an 8 MB table.

Built with Espressif's Xtensa toolchain (`esp`, rustc 1.95.0.0) on ESP-IDF v5.5.5, from the same sources as every
ESP32 row, so these are Rust's figures; on this core GCC runs some of the kernels faster and some slower
(**With GCC**, below). Three variants ran on suite 3 at commit 8bee7a3, this unit throughout, against the P4 v1.3's
suite-3 run (`esp32p4v1.3_WaveShare`, 360 MHz):
- `s3` (13:42): ESP-IDF's caches, 16 KB instruction and 32 KB data, with the code fetched from the flash;
- `s3-cache` (13:43): the largest caches, 32 KB instruction and 64 KB data, 8 ways each;
- `s3-xip` (13:44): those caches, with the code and read-only data run from the PSRAM, as the P4 rows run theirs. The
  generated part below is this run.

| group against the P4 v1.3 (metrics) | `s3` | per clock | `s3-cache` | per clock | `s3-xip` | per clock |
|---|---:|---:|---:|---:|---:|---:|
| cpu (18) | 0.44x | 0.66x | 0.44x | 0.66x | 0.44x | 0.66x |
| memory, internal SRAM (5) | 0.46x | 0.70x | 0.46x | 0.70x | 0.46x | 0.70x |
| psram (11) | 0.33x | 0.50x | 0.55x | 0.82x | 0.55x | 0.82x |
| codec (9) | 0.59x | 0.89x | 0.60x | 0.89x | 0.59x | 0.89x |
| flight (32) | 0.17x | 0.26x | 0.39x | 0.58x | 0.52x | 0.79x |
| storage (13), this board's flash part | 2.14x | -- | 2.10x | -- | 2.23x | -- |
| timing (31; 2 of them the notify round trip across the two cores) | 0.24x | 0.35x | 0.50x | 0.74x | 0.66x | 0.98x |

- **The probe passes all 15 Xtensa probes.** It runs one instruction of each option the S3's core-isa.h lists: MUL32,
  MUL32_HIGH, DIV32, MUL16, MAC16, FP with RECIP0, NSA, MINMAX, CLAMPS, SEXT, LOOPS, S32C1I and BOOLEANS. It also runs
  Espressif's PIE, through coprocessor 3, which ESP-IDF enables for a task at its first use. PRID reads 0xcdcd (core
  0); CONFIGID0 and CONFIGID1 read 0xc2f0fffe and 0x23090f1f. Nothing here is optional to compile: the Rust target
  already builds every option in (`esp32s3ops` too, PIE's), though Espressif's LLVM emits no zero-overhead `loop` in
  the bench's code (**With GCC**). So the S3's stage 2 tunes the caches and where the code runs, not its instructions.
- **Portable score 49**: seventh, after the RP2350Bs (58, 56) and the C5 (55), before the C6s (38).
  - Per clock, the LX7 runs 0.66x the P4 in the cpu group and 0.89x in the codec's integer work.
  - Integer: 155 MOPS against 340.
  - f32 add or multiply: 54.5 ns, 13 cycles a step of the chain with the bench's barrier (`black_box`, which sends
    each step's value through a stack slot), 10-11 in GCC's build, against 8 cycles on the P4.
  - f32 divide: 268 ns, a ROM routine (the FPU has no single divide instruction). `sqrt` is a library call: 482 ns
    against 81, compiler-builtins' software root (newlib's, in GCC's build: 318).
  - f64 is in software, as on the P4: divide 2.4 us against 0.8.
  - The 16-lane f32 throughput (76 MFLOPS; 90 fused with `madd.s`; the P4 331 and 615) is bound by Rust's code. 16
    lanes, 2 constants and a temporary need 19 FP registers of the 16 there are: three lanes spill to the stack, and 14
    of the 16 go through the one temporary, which serializes their chains. GCC spills too, but batches the
    multiplies and the adds: 157 MFLOPS (**With GCC**). The fused kernel runs 90-93 with both.
  - An atomic add takes 88 ns: a compare-and-swap loop on S32C1I, against the P4's 31 ns `amoadd`.
- Internal SRAM reads 381 MB/s and writes 636 MB/s on 64 KB: 1.6 and 2.6 bytes a cycle, against the P4's 3.2 both
  ways. The read kernel's loads are volatile, and Xtensa's compilers put a `memw` before each; a 64 KB `memcpy` (the
  ROM's) moves 381 MB/s, 1.54x the P4's per clock. The PSRAM beyond the cache reads 59 MB/s and writes 35 with
  ESP-IDF's 32 KB data cache; on the largest (64 KB, 64-byte lines) it reads 86 and writes 49, and a dependent load
  takes 716 ns instead of 515 (the P4 v1.3's hex PSRAM: 126, 88 MB/s, 458 ns).
- **Code placement decides the control tick**, as on the S31.
  - With ESP-IDF's caches and the code in the DIO flash (`s3`), a step with a frame averages 697 us in SETTING, 925 in
    BOOSTING, 954 in GLIDING and 959 in LANDING. That is about 25x the P4 v1.3's 33-38 us, while its parts run 2.2-2.5x
    slower (PID step 481 ns against 196, attitude step 20.9 us against 9.3): the tick's code misses the 16 KB
    instruction cache, and no L2 stands behind it.
  - The largest caches (`s3-cache`) make it 6x faster: 106, 145, 157, 157 us.
  - Running from the PSRAM (`s3-xip`) makes it 1.8-1.9x faster again: 61, 82, 80, 81 us, p99 94-110 us. That is
    1.8-2.2x the P4's, its parts' ratio, so the tick is no longer bound by fetching its code.
- **The paced control loop holds 400 Hz in every variant**, with 0 missed, in one thread on core 1 with core 0 idle,
  so each spare is one core's.
  - `s3-xip`: a step with a frame is done 130-135 us p99 after its ISR, the longest 381 us. That is **18.6x spare over
    coludo's 200 Hz floor**, beside the S31's 19.5x (the P4s' 33-34x).
  - `s3-cache`: 257-266 us, the longest 1.38 ms, 9.4x.
  - `s3`: 1.31 ms, the longest 1.44 ms, 1.9x.
  - The timer ISR wakes its task in 6.7 us (the P4 v1.3's 4.9). A notify round trip takes 20.7 us on one core and
    23.1-23.3 us across (16.7, 17.5); a std Mutex lock and unlock 4.3 us (4.2).
- **The larger caches cost SRAM**: 48 KB of it, so the internal heap's low-water mark with the TMS-8 config loaded falls
  from 100 KB (`s3`) to 51-52 KB. That is more than the C5's 39 KB, a quarter of the P4 v1.3's 227 KB, and before any
  Wi-Fi.
- **The flash part** reads 9.5-9.7 MB/s in DIO at 80 MHz (the P4 v1.3's QIO part: 11.7). It programs 256 B in
  373-401 us (551) and appends the ring's frames in 252-280 us p50 (368); the slower ends are `s3` and `s3-cache`,
  whose code in the flash makes ESP-IDF park core 1 for each call. It erases 4 KB in 20-21 ms (26) and 64 KB in
  139-141 ms (110).
  - The storage score's 2.1-2.2x comes mostly from one case: a blank 4 KB sector erases in 213-241 us p50 (the P4's
    part: 19.4 ms), as if the part returns at once on a blank sector. That case alone counts 83-91x in two metrics; the rest
    run 0.8-1.5x.
- The die read 32-34 °C at the start and the end of the performance stage.
- **With GCC** ([gcc](../gcc/README.md), 2026-11-16): **CoreMark 607.9, 2.53/MHz** on one core, matching Espressif's
  published figure, and 0.84x the P4 v1.3 per MHz. The same kernels in C run 1.04x Rust's in integer work, 1.35x in
  f32 and 1.25x in SRAM, kernel by kernel from 0.57x to 2.07x:
  - GCC runs Xtensa's zero-overhead `loop` where Espressif's LLVM counts and branches: the CRC-32 1.63x, the SRAM
    read and write 1.18x and 1.33x, with the same loads and stores;
  - it schedules the 16-lane f32 multiply-add 2.07x faster, but spills more on the 16-lane integer kernels:
    0.57-0.60x;
  - newlib's `sqrtf`, on the FPU's `sqrt0.s`, runs 1.52x the software root Rust links from compiler-builtins;
  - the f32 add, multiply and divide latencies and the 32-bit divide differ mostly in how each compiler builds the
    bench's barrier, not in their arithmetic; the 64-bit multiply also in its carry, a branch under LLVM.
  - coludo's own code has been built only in Rust, so a C stack's gain on it is not measured. On this core its float
    steps lean on library calls (the ROM's f32 divide, `sqrtf`, `fmodf`, `rintf`) and run 0.41-0.67x the P4 per clock
    under Rust (`s3-xip`: the mixer, the PID step, the attitude step), against the f32 kernels' 0.50x.
- **Running it.**
  - The factory image ran ESP-IDF's TinyUSB console (`example: log -> USB`) on the native USB, which takes the port
    from the USB-Serial/JTAG. esptool cannot reset that into download mode, so the first flash needed BOOT held over a
    RESET.
  - That first flash held the ROM loader for the whole session (`stub=no` from the environment), because a reset in
    between boots the factory image and the port goes away.
  - The factory image (an ESP-IDF default table: nvs, phy_init, a 1 MB factory app) was erased, with no backup (the
    operator's rule for test boards).
  - From then on, flash.sh runs as on the other USB-Serial/JTAG boards: the bench keeps the port.
- **Rust on the S3**:
  - std on ESP-IDF works as on the other ESP32s: esp-idf-sys 0.38.1, esp-idf-hal and esp-idf-svc all know the chip.
  - It takes Espressif's toolchain, since Rust's own LLVM has no Xtensa backend: espup's `esp`, rustc 1.95.0.0 of
    2026-04-15 on Espressif's LLVM 21.1.3 fork, older than the P4's nightly-2026-10-05 (rustc 1.101 on LLVM 23.1.3).
    The workspace built with it unchanged.
  - esp-idf-sys's bindings need that toolchain's libclang (bench/build.sh points LIBCLANG_PATH at it).
  - Inline assembly is still an unstable architecture there (`asm_experimental_arch`).
  - possu holds the toolchain; panda does not.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-16T134427_8bee7a3fb08d_s3-xip.csv`](2026-11-16T134427_8bee7a3fb08d_s3-xip.csv) (console: [`2026-11-16T134427_8bee7a3fb08d_s3-xip.log`](2026-11-16T134427_8bee7a3fb08d_s3-xip.log)), board `s3_a4cb8fee6fc0`, variant `s3-xip`, commit `8bee7a3fb08d`.

| probe | result | detail |
|---|---|---|
| `prid` | 0x0000cdcd | this core's |
| `configid0` | 0xc2f0fffe |  |
| `configid1` | 0x23090f1f |  |
| `xt_mul32_mull` | pass | supported |
| `xt_mul32_high_mulsh` | pass | supported |
| `xt_div32_quos` | pass | supported |
| `xt_mul16_mul16s` | pass | supported |
| `xt_mac16_mul_aa_ll` | pass | supported |
| `xt_fp_add_s` | pass | supported |
| `xt_fp_recip0_s` | pass | supported |
| `xt_nsa_nsau` | pass | supported |
| `xt_minmax_min` | pass | supported |
| `xt_clamps` | pass | supported |
| `xt_sext` | pass | supported |
| `xt_loops_loop` | pass | supported |
| `xt_s32c1i` | pass | supported |
| `xt_booleans_orb` | pass | supported |
| `xt_pie_ee_vadds_s32` | pass | supported |
| `internal_ram` | 372 | KB heap |
| `dma_ram` | 364 | KB heap |
| `psram` | pass | 8 MB |
| `flash_id` | 0x684018 | JEDEC |
| `flash` | pass | 16 MB physical, 8 MB in the image |
| `temperature_sensor` | pass | on-die |
| `cycle_counter` | pass | 240.0 MHz |

| build and chip | |
|---|---|
| `board` | s3_a4cb8fee6fc0  |
| `suite` | 3  |
| `platform` | s3-xip  |
| `mcu` | esp32s3  |
| `commit` | 8bee7a3fb08d  |
| `rustc` | rustc 1.95.0-nightly (95e5bda86 2026-04-15) (1.95.0.0)  |
| `target_features` | bool,clamps,coprocessor,dcache,debug,density,div32,esp32s3ops,exception,fp,highpriinterrupts,highpriinterrupts-level7,interrupt,loop,mac16,minmax,miscsr,mul16,mul32,mul32high,nsa,prid,regprotect,rvector,s32c1i,sext,threadptr,timers3,windowed  |
| `idf` | v5.5.5  |
| `chip_model` | 9  |
| `chip_revision` | v0.2  |
| `cores` | 2  |
| `chip_features` | 0x00000012  |
| `cpu_mhz_configured` | 240  |
| `mac` | a4:cb:8f:ee:6f:c0  |
| `cpu_clock_measured` | 240.001 MHz |
| `flight_config` | src/avionics/crates/coludo_bench/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 155.152 | MOPS |
| `i32_mul_add` | 153.091 | MOPS |
| `i32_div` | 100.564 | ns |
| `i64_mul` | 151.165 | ns |
| `i64_div` | 700.478 | ns |
| `f32_add` | 54.438 | ns |
| `f32_mul` | 54.528 | ns |
| `f32_div` | 268.201 | ns |
| `f32_mul_add` | 75.890 | MFLOPS |
| `f32_sqrt_libm` | 444.595 | ns |
| `f32_sin_libm` | 4838.866 | ns |
| `f32_atan2_libm` | 754.567 | ns |
| `f32_sqrt_native` | 482.169 | ns |
| `f32_sin_native` | 448.862 | ns |
| `f32_atan2_native` | 1035.737 | ns |
| `f32_fma_native` | 90.855 | MFLOPS |
| `f64_add` | 255.734 | ns |
| `f64_mul` | 452.260 | ns |
| `f64_div` | 2387.446 | ns |
| `f64_sqrt_libm` | 1001.893 | ns |
| `f64_sin_libm` | 6092.806 | ns |
| `f64_sin_native` | 5126.909 | ns |
| `crc32_16k` | 18.334 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_heap_total` | 372.729 | KB |
| `internal_heap_free` | 288.546 | KB |
| `internal_offered` | 168.000 | KB |
| `internal_read_4k` | 379.080 | MB/s |
| `internal_write_4k` | 627.617 | MB/s |
| `internal_copy_4k` | 373.723 | MB/s |
| `internal_read_64k` | 381.602 | MB/s |
| `internal_write_64k` | 635.802 | MB/s |
| `internal_copy_64k` | 381.222 | MB/s |
| `internal_latency_16k` | 9.428 | ns |
| `psram_offered` | 6144.000 | KB |
| `psram_read_4k` | 379.119 | MB/s |
| `psram_write_4k` | 627.674 | MB/s |
| `psram_copy_4k` | 373.751 | MB/s |
| `psram_read_64k` | 381.605 | MB/s |
| `psram_write_64k` | 635.804 | MB/s |
| `psram_copy_64k` | 31.458 | MB/s |
| `psram_read_512k` | 86.308 | MB/s |
| `psram_write_512k` | 48.519 | MB/s |
| `psram_copy_512k` | 31.458 | MB/s |
| `psram_read_4m` | 86.310 | MB/s |
| `psram_write_4m` | 48.514 | MB/s |
| `psram_latency_16k` | 9.428 | ns |
| `psram_latency_256k` | 716.305 | ns |
| `psram_latency_4m` | 716.305 | ns |
| `internal_heap_free_end` | 134.022 | KB |
| `internal_heap_lowest` | 51.195 | KB |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 21716.387 | ns |
| `wrap_row` | 6920.096 | ns |
| `classify_wrapped_row` | 9004.021 | ns |
| `chunk_200b` | 12906.522 | ns |
| `chunk_200b_decode` | 11411.234 | ns |
| `block_header_encode` | 4497.665 | ns |
| `block_header_decode` | 5677.435 | ns |
| `cc_build_reply` | 106606.849 | ns |
| `cc_parse_command` | 80520.401 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 7930.330 | us |
| `boot_topology` | 1581.594 | us |
| `databoard_push` | 247.257 | ns |
| `databoard_read_2_sources` | 607.055 | ns |
| `pid_step` | 475.186 | ns |
| `mixer_mix` | 1673.302 | ns |
| `attitude_step` | 20854.250 | ns |
| `sim_link_encode` | 7194.834 | ns |
| `sim_link_decode` | 12586.749 | ns |
| `boot_control_core` | 3022.300 | us |
| `tick_setting_frame_p50` | 58.950 | us |
| `tick_setting_frame_p99` | 84.666 | us |
| `tick_setting_frame_p999` | 85.020 | us |
| `tick_setting_frame_max` | 324.402 | us |
| `tick_setting_frame_mean` | 60.697 | us |
| `tick_setting_between_p50` | 14.625 | us |
| `tick_setting_between_p99` | 42.816 | us |
| `tick_setting_between_p999` | 45.966 | us |
| `tick_setting_between_max` | 48.466 | us |
| `tick_setting_between_mean` | 19.582 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 80.716 | us |
| `tick_boosting_frame_p99` | 94.424 | us |
| `tick_boosting_frame_p999` | 94.983 | us |
| `tick_boosting_frame_max` | 208.857 | us |
| `tick_boosting_frame_mean` | 82.065 | us |
| `tick_boosting_between_p50` | 25.254 | us |
| `tick_boosting_between_p99` | 32.571 | us |
| `tick_boosting_between_p999` | 38.371 | us |
| `tick_boosting_between_max` | 65.050 | us |
| `tick_boosting_between_mean` | 27.236 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 79.312 | us |
| `tick_gliding_frame_p99` | 110.312 | us |
| `tick_gliding_frame_p999` | 116.445 | us |
| `tick_gliding_frame_max` | 283.261 | us |
| `tick_gliding_frame_mean` | 80.404 | us |
| `tick_gliding_between_p50` | 18.887 | us |
| `tick_gliding_between_p99` | 34.546 | us |
| `tick_gliding_between_p999` | 37.437 | us |
| `tick_gliding_between_max` | 39.912 | us |
| `tick_gliding_between_mean` | 21.182 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 79.441 | us |
| `tick_landing_frame_p99` | 110.612 | us |
| `tick_landing_frame_p999` | 112.741 | us |
| `tick_landing_frame_max` | 271.474 | us |
| `tick_landing_frame_mean` | 80.850 | us |
| `tick_landing_between_p50` | 18.467 | us |
| `tick_landing_between_p99` | 31.787 | us |
| `tick_landing_between_p999` | 35.033 | us |
| `tick_landing_between_max` | 36.508 | us |
| `tick_landing_between_mean` | 20.488 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 11.479 | us |
| `tick_done_frame_p99` | 21.979 | us |
| `tick_done_frame_p999` | 26.812 | us |
| `tick_done_frame_max` | 83.037 | us |
| `tick_done_frame_mean` | 13.222 | us |
| `tick_done_between_p50` | 11.429 | us |
| `tick_done_between_p99` | 15.942 | us |
| `tick_done_between_p999` | 17.629 | us |
| `tick_done_between_max` | 18.592 | us |
| `tick_done_between_mean` | 12.371 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 13.387 | us |
| `hitl_publish_p99` | 19.021 | us |
| `hitl_publish_p999` | 30.042 | us |
| `hitl_publish_max` | 34.254 | us |
| `hitl_publish_mean` | 13.350 | us |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | bench | 0x310000 + 0x100000 |
| `flash_erase_64k_p50` | 138949.000 | us |
| `flash_erase_64k_p99` | 145902.000 | us |
| `flash_erase_64k_p999` | 145902.000 | us |
| `flash_erase_64k_max` | 147784.000 | us |
| `flash_erase_64k_mean` | 140223.375 | us |
| `flash_erase_4k_p50` | 20462.000 | us |
| `flash_erase_4k_p99` | 25417.000 | us |
| `flash_erase_4k_p999` | 25417.000 | us |
| `flash_erase_4k_max` | 28763.000 | us |
| `flash_erase_4k_mean` | 21389.062 | us |
| `flash_erase_4k_blank_p50` | 213.000 | us |
| `flash_erase_4k_blank_p99` | 219.000 | us |
| `flash_erase_4k_blank_p999` | 219.000 | us |
| `flash_erase_4k_blank_max` | 548.000 | us |
| `flash_erase_4k_blank_mean` | 234.188 | us |
| `flash_program_256_p50` | 373.000 | us |
| `flash_program_256_p99` | 1049.000 | us |
| `flash_program_256_p999` | 1121.000 | us |
| `flash_program_256_max` | 1355.000 | us |
| `flash_program_256_mean` | 387.102 | us |
| `flash_program_rate` | 0.736 | MB/s |
| `flash_append_frame_p50` | 252.000 | us |
| `flash_append_frame_p99` | 973.000 | us |
| `flash_append_frame_p999` | 1227.000 | us |
| `flash_append_frame_max` | 1314.000 | us |
| `flash_append_frame_mean` | 253.254 | us |
| `flash_frames_intact` | 1.000 | bool |
| `flash_read_4k` | 9.433 | MB/s |
| `flash_read_64k` | 9.660 | MB/s |
| `flash_call_failures` | 0.000 | calls |

**timing**

| metric | value | unit |
|---|---:|---|
| `gptimer_1khz_lateness_p50` | 0.000 | us |
| `gptimer_1khz_lateness_p99` | 0.000 | us |
| `gptimer_1khz_lateness_p999` | 0.000 | us |
| `gptimer_1khz_lateness_max` | 0.392 | us |
| `gptimer_1khz_lateness_mean` | 0.000 | us |
| `gptimer_isr_to_task_p50` | 6.704 | us |
| `gptimer_isr_to_task_p99` | 6.704 | us |
| `gptimer_isr_to_task_p999` | 6.704 | us |
| `gptimer_isr_to_task_max` | 7.996 | us |
| `gptimer_isr_to_task_mean` | 6.704 | us |
| `gptimer_1khz_missed` | 0.000 | wakes |
| `control_100hz_wake_p50` | 6.708 | us |
| `control_100hz_wake_p99` | 7.050 | us |
| `control_100hz_wake_p999` | 7.221 | us |
| `control_100hz_wake_max` | 7.983 | us |
| `control_100hz_wake_mean` | 6.744 | us |
| `control_100hz_frame_work_p50` | 92.837 | us |
| `control_100hz_frame_work_p99` | 127.853 | us |
| `control_100hz_frame_work_p999` | 133.091 | us |
| `control_100hz_frame_work_max` | 373.515 | us |
| `control_100hz_frame_work_mean` | 95.137 | us |
| `control_100hz_frame_total_p50` | 99.545 | us |
| `control_100hz_frame_total_p99` | 134.562 | us |
| `control_100hz_frame_total_p999` | 139.799 | us |
| `control_100hz_frame_total_max` | 381.498 | us |
| `control_100hz_frame_total_mean` | 101.847 | us |
| `control_100hz_between_work_p50` | 18.854 | us |
| `control_100hz_between_work_p99` | 33.237 | us |
| `control_100hz_between_work_p999` | 34.850 | us |
| `control_100hz_between_work_max` | 41.221 | us |
| `control_100hz_between_work_mean` | 21.099 | us |
| `control_100hz_between_total_p50` | 25.867 | us |
| `control_100hz_between_total_p99` | 39.946 | us |
| `control_100hz_between_total_p999` | 41.558 | us |
| `control_100hz_between_total_max` | 47.929 | us |
| `control_100hz_between_total_mean` | 27.877 | us |
| `control_100hz_missed` | 0.000 | wakes |
| `control_400hz_wake_p50` | 6.708 | us |
| `control_400hz_wake_p99` | 7.050 | us |
| `control_400hz_wake_p999` | 7.050 | us |
| `control_400hz_wake_max` | 7.983 | us |
| `control_400hz_wake_mean` | 6.743 | us |
| `control_400hz_frame_work_p50` | 93.087 | us |
| `control_400hz_frame_work_p99` | 123.037 | us |
| `control_400hz_frame_work_p999` | 128.570 | us |
| `control_400hz_frame_work_max` | 363.990 | us |
| `control_400hz_frame_work_mean` | 94.703 | us |
| `control_400hz_frame_total_p50` | 99.795 | us |
| `control_400hz_frame_total_p99` | 129.745 | us |
| `control_400hz_frame_total_p999` | 135.278 | us |
| `control_400hz_frame_total_max` | 371.973 | us |
| `control_400hz_frame_total_mean` | 101.412 | us |
| `control_400hz_between_work_p50` | 18.850 | us |
| `control_400hz_between_work_p99` | 33.237 | us |
| `control_400hz_between_work_p999` | 35.562 | us |
| `control_400hz_between_work_max` | 39.908 | us |
| `control_400hz_between_work_mean` | 21.003 | us |
| `control_400hz_between_total_p50` | 25.804 | us |
| `control_400hz_between_total_p99` | 39.946 | us |
| `control_400hz_between_total_p999` | 42.271 | us |
| `control_400hz_between_total_max` | 46.616 | us |
| `control_400hz_between_total_mean` | 27.780 | us |
| `control_400hz_missed` | 0.000 | wakes |
| `notify_round_trip_same_core_p50` | 20.654 | us |
| `notify_round_trip_same_core_p99` | 26.404 | us |
| `notify_round_trip_same_core_p999` | 26.842 | us |
| `notify_round_trip_same_core_max` | 173.578 | us |
| `notify_round_trip_same_core_mean` | 20.851 | us |
| `notify_round_trip_cross_core_p50` | 23.150 | us |
| `notify_round_trip_cross_core_p99` | 27.108 | us |
| `notify_round_trip_cross_core_p999` | 27.108 | us |
| `notify_round_trip_cross_core_max` | 27.121 | us |
| `notify_round_trip_cross_core_mean` | 23.182 | us |
| `thread_yield` | 6914.278 | ns |
| `atomic_fetch_add` | 88.062 | ns |
| `mutex_lock_unlock` | 4333.668 | ns |
| `esp_timer_read` | 829.747 | ns |
| `cycle_read` | 37.770 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 34.200 | C |
| `die_end` | 34.200 | C |
<!-- coludo_bench: end of the generated part -->
