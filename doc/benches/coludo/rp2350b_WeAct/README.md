# coludo_bench: rp2350b_WeAct

A **WeAct RP2350B** core board (QFN80, chip revision 3, chip id 2bfd2834ad523fb5 from OTP, 12 MHz crystal): two
Cortex-M33 at 150 MHz, 520 KB SRAM, no PSRAM set up by this runner. It runs no OS and no std, so the suite runs without
its flight group (the flight crates need std; making them no_std is the defeaturing step a cheaper board needs).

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
- Found on the way: the first run wedged in the ring appends, its USB dead; the run under the watchdog crumb did not
  repeat it, and the guard now survives a hang or a fault anyway. Also rp235x-hal's TempSense reads ADC input 4, a
  floating pin on the QFN80 (406 C): the sensor is input 8 there.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T145850_260acfea65f3_rp2350b.csv`](2026-11-08T145850_260acfea65f3_rp2350b.csv) (console: [`2026-11-08T145850_260acfea65f3_rp2350b.log`](2026-11-08T145850_260acfea65f3_rp2350b.log)), board `weact`, variant `rp2350b`, commit `260acfea65f3`.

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
| `dcp_f64_in_code` | fail | dcp-fast-f64 (f64 add/mul via the DCP) |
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
| `suite` | 1  |
| `platform` | rp2350b  |
| `mcu` | rp2350  |
| `commit` | 260acfea65f3  |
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
| `i64_mul` | 106.727 | ns |
| `i64_div` | 220.220 | ns |
| `f32_add` | 46.682 | ns |
| `f32_mul` | 46.682 | ns |
| `f32_div` | 160.097 | ns |
| `f32_mul_add` | 142.907 | MFLOPS |
| `f32_sqrt_libm` | 533.586 | ns |
| `f32_sin_libm` | 11796.755 | ns |
| `f32_atan2_libm` | 593.760 | ns |
| `f64_add` | 1041.003 | ns |
| `f64_mul` | 920.502 | ns |
| `f64_div` | 2303.360 | ns |
| `f64_sqrt_libm` | 2644.950 | ns |
| `f64_sin_libm` | 15577.027 | ns |
| `crc32_16k` | 19.298 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 198.590 | MB/s |
| `internal_write_4k` | 338.818 | MB/s |
| `internal_copy_4k` | 167.672 | MB/s |
| `internal_read_64k` | 199.886 | MB/s |
| `internal_write_64k` | 342.594 | MB/s |
| `internal_copy_64k` | 171.182 | MB/s |
| `internal_latency_16k` | 33.889 | ns |
| `internal_latency_256k` | 33.889 | ns |
| `psram_offered` | 8192.000 | KB |
| `psram_read_4k` | 183.451 | MB/s |
| `psram_write_4k` | 296.675 | MB/s |
| `psram_copy_4k` | 131.077 | MB/s |
| `psram_read_64k` | 28.024 | MB/s |
| `psram_write_64k` | 9.703 | MB/s |
| `psram_copy_64k` | 4.685 | MB/s |
| `psram_read_512k` | 27.989 | MB/s |
| `psram_write_512k` | 9.626 | MB/s |
| `psram_copy_512k` | 4.682 | MB/s |
| `psram_read_4m` | 27.994 | MB/s |
| `psram_write_4m` | 9.628 | MB/s |
| `psram_copy_4m` | 4.676 | MB/s |
| `psram_latency_16k` | 49.184 | ns |
| `psram_latency_256k` | 488.963 | ns |
| `psram_latency_4m` | 489.305 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 35675.839 | ns |
| `wrap_row` | 8224.192 | ns |
| `classify_wrapped_row` | 12331.314 | ns |
| `chunk_200b` | 12994.701 | ns |
| `chunk_200b_decode` | 10369.771 | ns |
| `block_header_encode` | 4408.685 | ns |
| `block_header_decode` | 7933.514 | ns |
| `cc_build_reply` | 80913.165 | ns |
| `cc_parse_command` | 114193.059 | ns |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | 0x200000 | 256 KB |
| `flash_read_xip_cold` | 22.298 | MB/s |
| `flash_read_xip_warm_16k` | 31.744 | MB/s |
| `flash_read_uncached` | 21.759 | MB/s |
| `flash_erase_64k_p50` | 73458.000 | us |
| `flash_erase_64k_p99` | 74311.000 | us |
| `flash_erase_64k_p999` | 74311.000 | us |
| `flash_erase_64k_max` | 75523.000 | us |
| `flash_erase_64k_mean` | 73666.250 | us |
| `flash_erase_4k_p50` | 10536.000 | us |
| `flash_erase_4k_p99` | 11257.000 | us |
| `flash_erase_4k_p999` | 11257.000 | us |
| `flash_erase_4k_max` | 11434.000 | us |
| `flash_erase_4k_mean` | 10582.375 | us |
| `flash_erase_4k_blank_p50` | 2087.000 | us |
| `flash_erase_4k_blank_p99` | 2109.000 | us |
| `flash_erase_4k_blank_p999` | 2109.000 | us |
| `flash_erase_4k_blank_max` | 2217.000 | us |
| `flash_erase_4k_blank_mean` | 2092.562 | us |
| `flash_program_256_p50` | 413.000 | us |
| `flash_program_256_p99` | 422.000 | us |
| `flash_program_256_p999` | 422.000 | us |
| `flash_program_256_max` | 506.000 | us |
| `flash_program_256_mean` | 412.230 | us |
| `flash_program_rate` | 0.912 | MB/s |
| `flash_append_frame_p50` | 383.000 | us |
| `flash_append_frame_p99` | 584.000 | us |
| `flash_append_frame_p999` | 591.000 | us |
| `flash_append_frame_max` | 656.000 | us |
| `flash_append_frame_mean` | 448.133 | us |
| `flash_frames_intact` | 1.000 | bool |

**timing**

| metric | value | unit |
|---|---:|---|
| `isr_entry_p50` | 0.133 | us |
| `isr_entry_p99` | 0.133 | us |
| `isr_entry_p999` | 2.333 | us |
| `isr_entry_max` | 2.567 | us |
| `isr_entry_mean` | 0.138 | us |
| `timer_1khz_lateness_p50` | 0.000 | us |
| `timer_1khz_lateness_p99` | 0.000 | us |
| `timer_1khz_lateness_p999` | 0.000 | us |
| `timer_1khz_lateness_max` | 5.000 | us |
| `timer_1khz_lateness_mean` | 0.001 | us |
| `timer_isr_to_loop_p50` | 0.307 | us |
| `timer_isr_to_loop_p99` | 0.307 | us |
| `timer_isr_to_loop_p999` | 0.307 | us |
| `timer_isr_to_loop_max` | 3.480 | us |
| `timer_isr_to_loop_mean` | 0.307 | us |
| `timer_1khz_missed` | 0.000 | wakes |
| `fifo_round_trip_cross_core_p50` | 0.267 | us |
| `fifo_round_trip_cross_core_p99` | 0.267 | us |
| `fifo_round_trip_cross_core_p999` | 0.267 | us |
| `fifo_round_trip_cross_core_max` | 5.787 | us |
| `fifo_round_trip_cross_core_mean` | 0.268 | us |
| `atomic_fetch_add` | 51.711 | ns |
| `critical_section` | 186.982 | ns |
| `timer_read` | 40.010 | ns |
| `cycle_read` | 26.672 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 34.629 | C |
| `die_end` | 36.033 | C |
<!-- coludo_bench: end of the generated part -->
