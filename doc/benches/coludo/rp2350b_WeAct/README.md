# coludo_bench: rp2350b_WeAct

A **WeAct RP2350B** core board (QFN80, chip revision 3, chip id 2bfd2834ad523fb5 from OTP, 12 MHz crystal): two
Cortex-M33 at 150 MHz, 520 KB SRAM, **8 MB PSRAM** (an ESP-PSRAM64H on its footprint, chip select GPIO0) and **16 MB
flash** (JEDEC 0x204018). It runs no OS and no std, so the suite runs without its flight group (the flight crates
need std; making them no_std is the defeaturing step a cheaper board needs).

- The probe reads the ID registers (on Arm nothing has to trap): the DSP extension's SIMD, a single-precision FPU with
  divide, sqrt and FMA, and no double precision. f64 is software unless the DCP coprocessor does it. The bootrom left
  flash XIP in EBh quad mode at clkdiv 3.
- **Stage 2's tuned build is `rp2350b-dcp`** (`--features dcp-fast-f64`: f64 add and multiply on the DCP), the newest
  run. Against suite 3's `rp2350b` run: f64 add 1041 -> 213 ns, mul 921 -> 327 ns, libm's f64 sin 15.6 -> 4.5 us, its
  f32 sin (f64 inside) 11.8 -> 3.6 us; f64 divide stays 1274.5 ns. f32 is unchanged (add 47 ns, mul-add 143 MFLOPS).
- **The SRAM** (no cache in front of it) reads at 533 MB/s and writes at 548 at 64 KB, 3.55 and 3.65 bytes a cycle:
  it keeps up with the core. A dependent load takes 13.5 ns, 2 cycles, at 16 and 256 KB alike. Suite 1 timed its
  loops instead (200 and 343 MB/s) and its index chase (33.9 ns), suite 2's read its add a word (266 MB/s).
- **Bare-metal timing, no scheduler:** interrupt entry 0.13 us, timer ISR to the WFI loop 0.31 us, the cross-core FIFO
  round trip 0.27 us, and the 1 kHz loop's lateness at most 5 us (whole TIMER0 microseconds), with 0 missed. A loop's
  wake is no task switch, so these do not compare with the ESP32s' FreeRTOS wakes: the cross-check's timing (71)
  scores only the atomic add (51.7 ns, the P4 v1.3's 30.7) and the cycle-counter read (26.7 ns, 22.3).
- Flash through the QMI: XIP reads at 22.2 MB/s cold and 21.8 uncached. A 4 KB block read again from the 16 KB cache,
  which holds the running code too, reads at 209 MB/s here and at 111-329 in the other suite-2 and suite-3 runs: it
  moves with the build (suite 1's warm read of 16 KB, 30-32 MB/s, never stayed in it). A 64 KB erase takes 72 ms, a
  256 B program 414 us, and the ring's append 384 us p50, with the frames intact. The bootrom's erase and program run
  from a RAM routine with XIP off, and the QMI's read setup is written back after.
- **The PSRAM** is found by its id on XIP_CS1's pins (GPIO0 here), set up as the WeAct guide's MicroPython does (QPI,
  EBh reads, 38h writes, 75 MHz at 150 MHz), and checked by a pattern across all 8 MB. Past the 16 KB XIP cache
  (which it shares with the flash) it reads at 30.4 MB/s, writes at 9.67 MB/s and copies at 4.6 MB/s, with a miss
  latency of 463 ns (suite 1, its loop and index chase: 28.0 MB/s, 489 ns). The P4 v1.3's PSRAM misses take about
  as long (458 ns), but its reads stream 4.2x faster (126 MB/s) and its writes 9x (87.7 MB/s).
- Found on the way: the first run wedged in the ring appends, its USB dead; the run under the watchdog crumb did not
  repeat it, and the guard now survives a hang or a fault anyway. Also rp235x-hal's TempSense reads ADC input 4, a
  floating pin on the QFN80 (406 C): the sensor is input 8 there.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T170110_034cb53478cb_rp2350b-dcp.csv`](2026-11-08T170110_034cb53478cb_rp2350b-dcp.csv) (console: [`2026-11-08T170110_034cb53478cb_rp2350b-dcp.log`](2026-11-08T170110_034cb53478cb_rp2350b-dcp.log)), board `weact`, variant `rp2350b-dcp`, commit `034cb53478cb`.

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
| `suite` | 3  |
| `platform` | rp2350b-dcp  |
| `mcu` | rp2350  |
| `commit` | 034cb53478cb  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | acquire-release,dsp,fpregs,mclass,thumb-mode,thumb2,v5te,v6,v6k,v6m,v6t2,v7,v8m,v8m.main,vfp2sp  |
| `cores` | 2  |
| `cpu_mhz_configured` | 150  |
| `cpu_clock_measured` | 149.999 MHz |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 151.077 | MOPS |
| `i32_mul_add` | 118.698 | MOPS |
| `i32_div` | 93.373 | ns |
| `i64_mul` | 106.727 | ns |
| `i64_div` | 220.222 | ns |
| `f32_add` | 46.682 | ns |
| `f32_mul` | 46.682 | ns |
| `f32_div` | 146.744 | ns |
| `f32_mul_add` | 142.906 | MFLOPS |
| `f32_sqrt_libm` | 520.218 | ns |
| `f32_sin_libm` | 3614.701 | ns |
| `f32_atan2_libm` | 593.763 | ns |
| `f64_add` | 213.435 | ns |
| `f64_mul` | 326.871 | ns |
| `f64_div` | 1274.500 | ns |
| `f64_sqrt_libm` | 1020.427 | ns |
| `f64_sin_libm` | 4490.040 | ns |
| `crc32_16k` | 19.261 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 524.105 | MB/s |
| `internal_write_4k` | 537.352 | MB/s |
| `internal_copy_4k` | 167.714 | MB/s |
| `internal_read_64k` | 532.737 | MB/s |
| `internal_write_64k` | 547.799 | MB/s |
| `internal_copy_64k` | 171.175 | MB/s |
| `internal_latency_16k` | 13.476 | ns |
| `internal_latency_256k` | 13.473 | ns |
| `psram_offered` | 8192.000 | KB |
| `psram_read_4k` | 429.998 | MB/s |
| `psram_write_4k` | 385.271 | MB/s |
| `psram_copy_4k` | 112.652 | MB/s |
| `psram_read_64k` | 30.410 | MB/s |
| `psram_write_64k` | 9.731 | MB/s |
| `psram_copy_64k` | 4.655 | MB/s |
| `psram_read_512k` | 30.322 | MB/s |
| `psram_write_512k` | 9.665 | MB/s |
| `psram_copy_512k` | 4.638 | MB/s |
| `psram_read_4m` | 30.351 | MB/s |
| `psram_write_4m` | 9.670 | MB/s |
| `psram_copy_4m` | 4.635 | MB/s |
| `psram_latency_16k` | 18.663 | ns |
| `psram_latency_256k` | 463.246 | ns |
| `psram_latency_4m` | 463.050 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 35558.341 | ns |
| `wrap_row` | 8229.605 | ns |
| `classify_wrapped_row` | 13815.333 | ns |
| `chunk_200b` | 12994.778 | ns |
| `chunk_200b_decode` | 10348.687 | ns |
| `block_header_encode` | 4404.610 | ns |
| `block_header_decode` | 7933.483 | ns |
| `cc_build_reply` | 80960.729 | ns |
| `cc_parse_command` | 118958.362 | ns |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | 0x200000 | 256 KB |
| `flash_read_xip_cold` | 22.178 | MB/s |
| `flash_read_xip_warm_4k` | 208.552 | MB/s |
| `flash_read_uncached` | 21.772 | MB/s |
| `flash_erase_64k_p50` | 72179.000 | us |
| `flash_erase_64k_p99` | 73921.000 | us |
| `flash_erase_64k_p999` | 73921.000 | us |
| `flash_erase_64k_max` | 78220.000 | us |
| `flash_erase_64k_mean` | 73757.250 | us |
| `flash_erase_4k_p50` | 10515.000 | us |
| `flash_erase_4k_p99` | 11422.000 | us |
| `flash_erase_4k_p999` | 11422.000 | us |
| `flash_erase_4k_max` | 11868.000 | us |
| `flash_erase_4k_mean` | 10758.562 | us |
| `flash_erase_4k_blank_p50` | 2084.000 | us |
| `flash_erase_4k_blank_p99` | 2115.000 | us |
| `flash_erase_4k_blank_p999` | 2115.000 | us |
| `flash_erase_4k_blank_max` | 2203.000 | us |
| `flash_erase_4k_blank_mean` | 2094.125 | us |
| `flash_program_256_p50` | 414.000 | us |
| `flash_program_256_p99` | 423.000 | us |
| `flash_program_256_p999` | 425.000 | us |
| `flash_program_256_max` | 499.000 | us |
| `flash_program_256_mean` | 413.707 | us |
| `flash_program_rate` | 0.910 | MB/s |
| `flash_append_frame_p50` | 384.000 | us |
| `flash_append_frame_p99` | 585.000 | us |
| `flash_append_frame_p999` | 589.000 | us |
| `flash_append_frame_max` | 589.000 | us |
| `flash_append_frame_mean` | 447.852 | us |
| `flash_frames_intact` | 1.000 | bool |

**timing**

| metric | value | unit |
|---|---:|---|
| `isr_entry_p50` | 0.133 | us |
| `isr_entry_p99` | 0.133 | us |
| `isr_entry_p999` | 0.927 | us |
| `isr_entry_max` | 2.667 | us |
| `isr_entry_mean` | 0.137 | us |
| `timer_1khz_lateness_p50` | 0.000 | us |
| `timer_1khz_lateness_p99` | 0.000 | us |
| `timer_1khz_lateness_p999` | 0.000 | us |
| `timer_1khz_lateness_max` | 5.000 | us |
| `timer_1khz_lateness_mean` | 0.001 | us |
| `timer_isr_to_loop_p50` | 0.307 | us |
| `timer_isr_to_loop_p99` | 0.307 | us |
| `timer_isr_to_loop_p999` | 0.307 | us |
| `timer_isr_to_loop_max` | 3.467 | us |
| `timer_isr_to_loop_mean` | 0.307 | us |
| `timer_1khz_missed` | 0.000 | wakes |
| `fifo_round_trip_cross_core_p50` | 0.267 | us |
| `fifo_round_trip_cross_core_p99` | 0.267 | us |
| `fifo_round_trip_cross_core_p999` | 0.267 | us |
| `fifo_round_trip_cross_core_max` | 5.787 | us |
| `fifo_round_trip_cross_core_mean` | 0.268 | us |
| `atomic_fetch_add` | 51.717 | ns |
| `critical_section` | 187.004 | ns |
| `timer_read` | 40.022 | ns |
| `cycle_read` | 26.672 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 36.501 | C |
| `die_end` | 37.906 | C |
<!-- coludo_bench: end of the generated part -->
