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
The latest run: [`2026-11-08T144613_10fb2fe4d31d_rp2350b-dcp.csv`](2026-11-08T144613_10fb2fe4d31d_rp2350b-dcp.csv) (console: [`2026-11-08T144613_10fb2fe4d31d_rp2350b-dcp.log`](2026-11-08T144613_10fb2fe4d31d_rp2350b-dcp.log)), board `weact`, variant `rp2350b-dcp`, commit `10fb2fe4d31d`.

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
| `psram` | fail | not set up by this runner (QMI chip select 1) |
| `flash_xip_read` | ebh | clkdiv 3, M0_TIMING 0x60007203 |
| `temperature_sensor` | pass | ADC input, on-die |
| `cycle_counter` | pass | 150.0 MHz |

| build and chip | |
|---|---|
| `board` | weact  |
| `suite` | 1  |
| `platform` | rp2350b-dcp  |
| `mcu` | rp2350  |
| `commit` | 10fb2fe4d31d  |
| `rustc` | rustc 1.101.0-nightly (282215592 2026-10-04)  |
| `target_features` | acquire-release,dsp,fpregs,mclass,thumb-mode,thumb2,v5te,v6,v6k,v6m,v6t2,v7,v8m,v8m.main,vfp2sp  |
| `cores` | 2  |
| `cpu_mhz_configured` | 150  |
| `cpu_clock_measured` | 150.000 MHz |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 151.078 | MOPS |
| `i32_mul_add` | 118.700 | MOPS |
| `i32_div` | 93.373 | ns |
| `i64_mul` | 106.726 | ns |
| `i64_div` | 220.219 | ns |
| `f32_add` | 46.682 | ns |
| `f32_mul` | 46.682 | ns |
| `f32_div` | 160.096 | ns |
| `f32_mul_add` | 142.907 | MFLOPS |
| `f32_sqrt_libm` | 526.917 | ns |
| `f32_sin_libm` | 3615.024 | ns |
| `f32_atan2_libm` | 593.757 | ns |
| `f64_add` | 213.433 | ns |
| `f64_mul` | 326.867 | ns |
| `f64_div` | 1441.471 | ns |
| `f64_sqrt_libm` | 1194.476 | ns |
| `f64_sin_libm` | 4491.396 | ns |
| `crc32_16k` | 19.298 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_offered` | 256.000 | KB |
| `internal_read_4k` | 198.591 | MB/s |
| `internal_write_4k` | 338.609 | MB/s |
| `internal_copy_4k` | 167.627 | MB/s |
| `internal_read_64k` | 199.874 | MB/s |
| `internal_write_64k` | 342.539 | MB/s |
| `internal_copy_64k` | 171.183 | MB/s |
| `internal_latency_16k` | 33.889 | ns |
| `internal_latency_256k` | 33.889 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 35739.919 | ns |
| `wrap_row` | 8166.674 | ns |
| `classify_wrapped_row` | 12329.139 | ns |
| `chunk_200b` | 12940.049 | ns |
| `chunk_200b_decode` | 10244.065 | ns |
| `block_header_encode` | 4409.313 | ns |
| `block_header_decode` | 7934.800 | ns |
| `cc_build_reply` | 80372.734 | ns |
| `cc_parse_command` | 67239.431 | ns |

**storage**

| metric | value | unit |
|---|---:|---|
| `scratch` | 0x200000 | 256 KB |
| `flash_read_xip_cold` | 22.205 | MB/s |
| `flash_read_xip_warm_16k` | 32.356 | MB/s |
| `flash_read_uncached` | 21.862 | MB/s |
| `flash_erase_64k_p50` | 72324.000 | us |
| `flash_erase_64k_p99` | 73247.000 | us |
| `flash_erase_64k_p999` | 73247.000 | us |
| `flash_erase_64k_max` | 75775.000 | us |
| `flash_erase_64k_mean` | 73182.000 | us |
| `flash_erase_4k_p50` | 10513.000 | us |
| `flash_erase_4k_p99` | 11450.000 | us |
| `flash_erase_4k_p999` | 11450.000 | us |
| `flash_erase_4k_max` | 12397.000 | us |
| `flash_erase_4k_mean` | 10619.438 | us |
| `flash_erase_4k_blank_p50` | 2101.000 | us |
| `flash_erase_4k_blank_p99` | 2117.000 | us |
| `flash_erase_4k_blank_p999` | 2117.000 | us |
| `flash_erase_4k_blank_max` | 2199.000 | us |
| `flash_erase_4k_blank_mean` | 2094.312 | us |
| `flash_program_256_p50` | 413.000 | us |
| `flash_program_256_p99` | 422.000 | us |
| `flash_program_256_p999` | 473.000 | us |
| `flash_program_256_max` | 500.000 | us |
| `flash_program_256_mean` | 412.215 | us |
| `flash_program_rate` | 0.913 | MB/s |
| `flash_append_frame_p50` | 383.000 | us |
| `flash_append_frame_p99` | 582.000 | us |
| `flash_append_frame_p999` | 593.000 | us |
| `flash_append_frame_max` | 656.000 | us |
| `flash_append_frame_mean` | 447.514 | us |
| `flash_frames_intact` | 1.000 | bool |

**timing**

| metric | value | unit |
|---|---:|---|
| `isr_entry_p50` | 0.133 | us |
| `isr_entry_p99` | 0.133 | us |
| `isr_entry_p999` | 0.133 | us |
| `isr_entry_max` | 2.333 | us |
| `isr_entry_mean` | 0.136 | us |
| `timer_1khz_lateness_p50` | 0.000 | us |
| `timer_1khz_lateness_p99` | 0.000 | us |
| `timer_1khz_lateness_p999` | 0.000 | us |
| `timer_1khz_lateness_max` | 6.000 | us |
| `timer_1khz_lateness_mean` | 0.001 | us |
| `timer_isr_to_loop_p50` | 0.307 | us |
| `timer_isr_to_loop_p99` | 0.307 | us |
| `timer_isr_to_loop_p999` | 0.307 | us |
| `timer_isr_to_loop_max` | 3.480 | us |
| `timer_isr_to_loop_mean` | 0.307 | us |
| `timer_1khz_missed` | 0.000 | wakes |
| `fifo_round_trip_cross_core_p50` | 0.273 | us |
| `fifo_round_trip_cross_core_p99` | 0.273 | us |
| `fifo_round_trip_cross_core_p999` | 0.273 | us |
| `fifo_round_trip_cross_core_max` | 5.793 | us |
| `fifo_round_trip_cross_core_mean` | 0.274 | us |
| `atomic_fetch_add` | 51.716 | ns |
| `critical_section` | 186.981 | ns |
| `timer_read` | 40.021 | ns |
| `cycle_read` | 26.672 | ns |

**thermal**

| metric | value | unit |
|---|---:|---|
| `die_start` | 36.033 | C |
| `die_end` | 36.033 | C |
<!-- coludo_bench: end of the generated part -->
