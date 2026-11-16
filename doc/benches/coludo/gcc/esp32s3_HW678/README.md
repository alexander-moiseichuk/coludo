# coludo_bench in C: esp32s3_HW678

The run of `src/avionics/bench_gcc` (GCC and CoreMark) on the S3; what it shows against the Rust runs is in [the GCC
README](../README.md).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-16T141220_52b7c552fe51_s3-gcc.csv`](2026-11-16T141220_52b7c552fe51_s3-gcc.csv) (console: [`2026-11-16T141220_52b7c552fe51_s3-gcc.log`](2026-11-16T141220_52b7c552fe51_s3-gcc.log)), board `s3_a4cb8fee6fc0`, variant `s3-gcc`, commit `52b7c552fe51`.

| probe | result | detail |
|---|---|---|

| build and chip | |
|---|---|
| `board` | s3_a4cb8fee6fc0  |
| `suite` | gcc-1  |
| `platform` | s3-gcc  |
| `mcu` | esp32s3  |
| `commit` | 52b7c552fe51  |
| `compiler` | gcc 14.2.0  |
| `kernel_flags` | -O3 -ffp-contract=off  |
| `idf` | v5.5.5  |
| `chip_model` | 9  |
| `chip_revision` | v0.2  |
| `cores` | 2  |
| `cpu_mhz_configured` | 240  |
| `mac` | a4:cb:8f:ee:6f:c0  |
| `cpu_clock_measured` | 239.998 MHz |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 92.512 | MOPS |
| `i32_mul_add` | 86.648 | MOPS |
| `i32_div` | 67.033 | ns |
| `i64_mul` | 100.553 | ns |
| `i64_div` | 682.135 | ns |
| `f32_add` | 46.107 | ns |
| `f32_mul` | 41.850 | ns |
| `f32_div` | 255.610 | ns |
| `f32_mul_add` | 156.935 | MFLOPS |
| `f32_sqrt_native` | 318.222 | ns |
| `f32_sin_native` | 431.427 | ns |
| `f32_atan2_native` | 1022.870 | ns |
| `f32_fma_native` | 93.381 | MFLOPS |
| `f64_add` | 255.632 | ns |
| `f64_mul` | 464.690 | ns |
| `f64_div` | 2382.518 | ns |
| `f64_sin_native` | 5306.178 | ns |
| `crc32_16k` | 29.838 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_read_64k` | 449.023 | MB/s |
| `internal_write_64k` | 847.849 | MB/s |
<!-- coludo_bench: end of the generated part -->
