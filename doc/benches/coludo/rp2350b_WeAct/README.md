# coludo_bench: rp2350b_WeAct

A **WeAct RP2350B** core board (QFN80, chip revision 3, chip id 2bfd2834ad523fb5 from OTP, 12 MHz crystal): two
Cortex-M33 at 150 MHz, 520 KB SRAM, **8 MB PSRAM** (an ESP-PSRAM64H on its footprint, chip select GPIO0) and **16 MB
flash** (JEDEC 0x204018). It runs no OS and no std, so the suite runs without its flight group (the flight crates
need std; making them no_std is the defeaturing step a cheaper board needs).

- The probe reads the ID registers (on Arm nothing has to trap): the DSP extension's SIMD, a single-precision FPU with
  divide, sqrt and FMA, and no double precision. f64 is software unless the DCP coprocessor does it. The bootrom left
  flash XIP in EBh quad mode at clkdiv 3.
- **Stage 2's tuned build is `rp2350b-dcp`** (`--features dcp-fast-f64`: f64 add and multiply on the DCP), the newest
  run. f64 add 1041 -> 213 ns, mul 921 -> 327 ns, libm's f64 sin 15.6 -> 4.5 us, and its f32 sin (f64 inside) 11.8 -> 3.6
  us. f32 is unchanged (add 47 ns, mul-add 143 MFLOPS).
- **Bare-metal timing is its strength:** interrupt entry 0.13 us, timer ISR to the WFI loop 0.31 us, the cross-core FIFO
  round trip 0.27 us, and the 1 kHz loop's lateness at most 5 us, with 0 missed. FreeRTOS on the P4 takes 3.4-5 us
  from ISR to task.
- Flash through the QMI: XIP reads at 22 MB/s (30 MB/s warm in the 16 KB cache). A 64 KB erase takes 72 ms, a 256 B
  program 411 us, and the ring's append 382 us p50, with the frames intact. The bootrom's erase and program run from a
  RAM routine with XIP off, and the QMI's read setup is written back after.
- **The PSRAM** is found by its id on XIP_CS1's pins (GPIO0 here), set up as the WeAct guide's MicroPython does (QPI,
  EBh reads, 38h writes, 75 MHz at 150 MHz), and checked by a pattern across all 8 MB. It reads at 28 MB/s past the
  16 KB XIP cache (which it shares with the flash), writes at 9.6 MB/s and copies at 4.7 MB/s, with a miss latency of
  489 ns: the P4's PSRAM misses take as long (467 ns), but stream 3.7x faster (104 MB/s).
- Found on the way: the first run wedged in the ring appends, its USB dead; the run under the watchdog crumb did not
  repeat it, and the guard now survives a hang or a fault anyway. Also rp235x-hal's TempSense reads ADC input 4, a
  floating pin on the QFN80 (406 C): the sensor is input 8 there.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T163142_ae25e6b09d5b_rp2350b-dcp.csv`](2026-11-08T163142_ae25e6b09d5b_rp2350b-dcp.csv) (console: [`2026-11-08T163142_ae25e6b09d5b_rp2350b-dcp.log`](2026-11-08T163142_ae25e6b09d5b_rp2350b-dcp.log)), board `weact`, variant `rp2350b-dcp`, commit `ae25e6b09d5b`.

| probe | result | detail |
|---|---|---|
| `chip_id` | 0x30004927 | part 0x0004, revision 3 |
| `package` | QFN80 | PACKAGE_SEL 0 (QFN80: RP2350B, 48 GPIO) |
| `cpuid` | 0x411fd210 | part 0xd21 (0xd21 = Cortex-M33), r1p0 |
| `cores` | 2 | Cortex-M33 (and 2 Hazard3 RISC-V, not this build) |
| `arm_dsp_simd` | pass | ID_ISAR3.SIMD 3 |
| `fpu_single` | pass | MVFR0.SP 2 |
| `fpu_double` | fail | MVFR0.DP 0 (the DCP coprocessor is apart) |
| `fpu_divide` | pass | MVFR0.Divide 1 |
| `fpu_sqrt` | pass | MVFR0.Sqrt 1 |
| `fpu_fma` | pass | MVFR1.FMAC 1 |
| `dcp_f64_in_code` | pass | dcp-fast-f64 (f64 add/mul via the DCP) |
| `internal_ram` | 520 | KB SRAM (512 striped + 2 x 4 direct) |
| `flash_xip_read` | ebh | clkdiv 3, M0_TIMING 0x60007203 |
| `flash_id` | 0x204018 | JEDEC |
| `flash` | pass | 16 MB from the JEDEC capacity 0x18 |
| `psram` | pass | 8 MB on GPIO0 (id 0x5d 0x46) |
| `temperature_sensor` | pass | ADC input, on-die |
| `cycle_counter` | pass | 150.0 MHz |

| build and chip | |
|---|---|
| `board` | weact  |
| `suite` | 2  |
| `platform` | rp2350b-dcp  |
| `mcu` | rp2350  |
| `commit` | ae25e6b09d5b  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | acquire-release,dsp,fpregs,mclass,thumb-mode,thumb2,v5te,v6,v6k,v6m,v6t2,v7,v8m,v8m.main,vfp2sp  |
| `cores` | 2  |
| `cpu_mhz_configured` | 150  |
| `cpu_clock_measured` | 150.000 MHz |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 151.078 | MOPS |
| `i32_mul_add` | 118.699 | MOPS |
| `i32_div` | 93.373 | ns |
| `i64_mul` | 106.726 | ns |
| `i64_div` | 220.220 | ns |
| `f32_add` | 46.682 | ns |
| `f32_mul` | 46.682 | ns |
| `f32_div` | 146.743 | ns |
| `f32_mul_add` | 142.907 | MFLOPS |
| `f32_sqrt_libm` | 520.213 | ns |
| `f32_sin_libm` | 3614.667 | ns |
| `f32_atan2_libm` | 593.758 | ns |
| `f64_add` | 213.433 | ns |
| `f64_mul` | 326.868 | ns |
| `f64_div` | 1274.488 | ns |
| `f64_sqrt_libm` | 1020.418 | ns |
| `f64_sin_libm` | 4489.998 | ns |
| `crc32_16k` | 19.300 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 261.095 | MB/s |
| `internal_write_4k` | 535.993 | MB/s |
| `internal_copy_4k` | 167.672 | MB/s |
| `internal_read_64k` | 266.271 | MB/s |
| `internal_write_64k` | 547.700 | MB/s |
| `internal_copy_64k` | 171.176 | MB/s |
| `internal_latency_16k` | 13.476 | ns |
| `internal_latency_256k` | 13.474 | ns |
| `psram_offered` | 8192.000 | KB |
| `psram_read_4k` | 235.205 | MB/s |
| `psram_write_4k` | 363.142 | MB/s |
| `psram_copy_4k` | 131.066 | MB/s |
| `psram_read_64k` | 28.101 | MB/s |
| `psram_write_64k` | 9.725 | MB/s |
| `psram_copy_64k` | 4.669 | MB/s |
| `psram_read_512k` | 28.125 | MB/s |
| `psram_write_512k` | 9.663 | MB/s |
| `psram_copy_512k` | 4.677 | MB/s |
| `psram_read_4m` | 28.127 | MB/s |
| `psram_write_4m` | 9.664 | MB/s |
| `psram_copy_4m` | 4.673 | MB/s |
| `psram_latency_16k` | 18.659 | ns |
| `psram_latency_256k` | 463.087 | ns |
| `psram_latency_4m` | 463.096 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 35558.007 | ns |
| `wrap_row` | 8227.965 | ns |
| `classify_wrapped_row` | 14949.864 | ns |
| `chunk_200b` | 12996.036 | ns |
| `chunk_200b_decode` | 10378.876 | ns |
| `block_header_encode` | 4396.561 | ns |
| `block_header_decode` | 7933.434 | ns |
| `cc_build_reply` | 80949.343 | ns |
| `cc_parse_command` | 121315.368 | ns |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | 0x200000 | 256 KB |
| `flash_read_xip_cold` | 22.240 | MB/s |
| `flash_read_xip_warm_4k` | 328.556 | MB/s |
| `flash_read_uncached` | 21.805 | MB/s |
| `flash_erase_64k_p50` | 72145.000 | us |
| `flash_erase_64k_p99` | 72854.000 | us |
| `flash_erase_64k_p999` | 72854.000 | us |
| `flash_erase_64k_max` | 76614.000 | us |
| `flash_erase_64k_mean` | 73129.000 | us |
| `flash_erase_4k_p50` | 10542.000 | us |
| `flash_erase_4k_p99` | 12026.000 | us |
| `flash_erase_4k_p999` | 12026.000 | us |
| `flash_erase_4k_max` | 12137.000 | us |
| `flash_erase_4k_mean` | 10884.688 | us |
| `flash_erase_4k_blank_p50` | 2084.000 | us |
| `flash_erase_4k_blank_p99` | 2123.000 | us |
| `flash_erase_4k_blank_p999` | 2123.000 | us |
| `flash_erase_4k_blank_max` | 2211.000 | us |
| `flash_erase_4k_blank_mean` | 2099.250 | us |
| `flash_program_256_p50` | 413.000 | us |
| `flash_program_256_p99` | 424.000 | us |
| `flash_program_256_p999` | 431.000 | us |
| `flash_program_256_max` | 511.000 | us |
| `flash_program_256_mean` | 412.734 | us |
| `flash_program_rate` | 0.911 | MB/s |
| `flash_append_frame_p50` | 383.000 | us |
| `flash_append_frame_p99` | 585.000 | us |
| `flash_append_frame_p999` | 592.000 | us |
| `flash_append_frame_max` | 653.000 | us |
| `flash_append_frame_mean` | 447.427 | us |
| `flash_frames_intact` | 1.000 | bool |

**timing**

| metric | value | unit |
|---|---:|---|
| `isr_entry_p50` | 0.133 | us |
| `isr_entry_p99` | 0.133 | us |
| `isr_entry_p999` | 2.667 | us |
| `isr_entry_max` | 19.387 | us |
| `isr_entry_mean` | 0.156 | us |
| `timer_1khz_lateness_p50` | 0.000 | us |
| `timer_1khz_lateness_p99` | 0.000 | us |
| `timer_1khz_lateness_p999` | 0.000 | us |
| `timer_1khz_lateness_max` | 5.000 | us |
| `timer_1khz_lateness_mean` | 0.001 | us |
| `timer_isr_to_loop_p50` | 0.307 | us |
| `timer_isr_to_loop_p99` | 0.307 | us |
| `timer_isr_to_loop_p999` | 0.307 | us |
| `timer_isr_to_loop_max` | 2.680 | us |
| `timer_isr_to_loop_mean` | 0.307 | us |
| `timer_1khz_missed` | 0.000 | wakes |
| `fifo_round_trip_cross_core_p50` | 0.267 | us |
| `fifo_round_trip_cross_core_p99` | 0.267 | us |
| `fifo_round_trip_cross_core_p999` | 0.267 | us |
| `fifo_round_trip_cross_core_max` | 5.327 | us |
| `fifo_round_trip_cross_core_mean` | 0.268 | us |
| `atomic_fetch_add` | 51.711 | ns |
| `critical_section` | 186.982 | ns |
| `timer_read` | 40.021 | ns |
| `cycle_read` | 26.672 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 36.033 | C |
| `die_end` | 36.033 | C |
<!-- coludo_bench: end of the generated part -->
