# coludo_bench in C: esp32p4v1.3_WaveShare

The run of `src/avionics/bench_gcc` (GCC and CoreMark) on the P4 v1.3, the taster; what it shows against the Rust runs
is in [the GCC README](../README.md).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-16T141449_52b7c552fe51_p4-v1-gcc.csv`](2026-11-16T141449_52b7c552fe51_p4-v1-gcc.csv) (console: [`2026-11-16T141449_52b7c552fe51_p4-v1-gcc.log`](2026-11-16T141449_52b7c552fe51_p4-v1-gcc.log)), board `taster`, variant `p4-v1-gcc`, commit `52b7c552fe51`.

| probe | result | detail |
|---|---|---|

| build and chip | |
|---|---|
| `board` | taster  |
| `suite` | gcc-1  |
| `platform` | p4-v1-gcc  |
| `mcu` | esp32p4  |
| `commit` | 52b7c552fe51  |
| `compiler` | gcc 14.2.0  |
| `kernel_flags` | -O3 -ffp-contract=off  |
| `idf` | v5.5.5  |
| `chip_model` | 18  |
| `chip_revision` | v1.3  |
| `cores` | 2  |
| `cpu_mhz_configured` | 360  |
| `mac` | e8:f6:0a:e0:ec:a4  |
| `cpu_clock_measured` | 360.000 MHz |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 339.499 | MOPS |
| `i32_mul_add` | 339.628 | MOPS |
| `i32_div` | 53.023 | ns |
| `i64_mul` | 58.577 | ns |
| `i64_div` | 371.433 | ns |
| `f32_add` | 19.540 | ns |
| `f32_mul` | 27.918 | ns |
| `f32_div` | 80.927 | ns |
| `f32_mul_add` | 331.071 | MFLOPS |
| `f32_sqrt_native` | 117.234 | ns |
| `f32_sin_native` | 195.568 | ns |
| `f32_atan2_native` | 478.026 | ns |
| `f32_fma_native` | 140.073 | MFLOPS |
| `f64_add` | 225.261 | ns |
| `f64_mul` | 237.106 | ns |
| `f64_div` | 803.960 | ns |
| `f64_sin_native` | 3915.736 | ns |
| `crc32_16k` | 32.550 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `internal_read_64k` | 1139.279 | MB/s |
| `internal_write_64k` | 1139.354 | MB/s |
<!-- coludo_bench: end of the generated part -->
