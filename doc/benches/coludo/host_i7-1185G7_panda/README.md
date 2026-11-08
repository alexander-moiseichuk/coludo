# coludo_bench: host_i7-1185G7_panda

**panda** (ThinkPad T15 Gen 2i, i7-1185G7, the 28 W limit): the portable suite and the flight code on a laptop, as
a reference for how far the boards are from one. It has no storage or timing group, and the cross-check keeps it out
of the ranking.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T1342_41bcb21a7919.csv`](2026-11-08T1342_41bcb21a7919.csv) (console: [`2026-11-08T1342_41bcb21a7919.log`](2026-11-08T1342_41bcb21a7919.log)), board `panda`, variant `host-x86_64`, commit `41bcb21a7919`.

| probe | result | detail |
|---|---|---|

| build and chip | |
|---|---|
| `board` | panda  |
| `suite` | 1  |
| `platform` | host-x86_64  |
| `chip` | 11th Gen Intel(R) Core(TM) i7-1185G7 @ 3.00GHz  |
| `os` | linux  |
| `cores` | 8  |
| `clock` | monotonic ns  |
| `commit` | 41bcb21a7919  |
| `rustc` | rustc 1.99.0 (b940084d7 2026-09-28)  |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 42925.552 | MOPS |
| `i32_mul_add` | 17401.025 | MOPS |
| `i32_div` | 2.562 | ns |
| `i64_mul` | 0.854 | ns |
| `i64_div` | 1.498 | ns |
| `f32_add` | 1.922 | ns |
| `f32_mul` | 1.921 | ns |
| `f32_div` | 5.611 | ns |
| `f32_mul_add` | 18488.197 | MFLOPS |
| `f32_sqrt_libm` | 5.692 | ns |
| `f32_sin_libm` | 9.679 | ns |
| `f32_atan2_libm` | 13.660 | ns |
| `f32_sqrt_native` | 5.622 | ns |
| `f32_sin_native` | 7.894 | ns |
| `f32_atan2_native` | 18.608 | ns |
| `f32_fma_native` | 1082.458 | MFLOPS |
| `f64_add` | 1.921 | ns |
| `f64_mul` | 1.921 | ns |
| `f64_div` | 5.982 | ns |
| `f64_sqrt_libm` | 5.907 | ns |
| `f64_sin_libm` | 10.836 | ns |
| `f64_sin_native` | 9.051 | ns |
| `crc32_16k` | 584.881 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `dram_offered` | 65536.000 | KB |
| `dram_read_4k` | 77558.396 | MB/s |
| `dram_write_4k` | 114799.377 | MB/s |
| `dram_copy_4k` | 220167.321 | MB/s |
| `dram_read_64k` | 84548.617 | MB/s |
| `dram_write_64k` | 90727.880 | MB/s |
| `dram_copy_64k` | 61972.534 | MB/s |
| `dram_read_512k` | 80642.376 | MB/s |
| `dram_write_512k` | 90656.831 | MB/s |
| `dram_copy_512k` | 56022.117 | MB/s |
| `dram_read_4m` | 80274.292 | MB/s |
| `dram_write_4m` | 51778.023 | MB/s |
| `dram_copy_4m` | 28867.436 | MB/s |
| `dram_read_16m` | 60087.728 | MB/s |
| `dram_write_16m` | 27134.003 | MB/s |
| `dram_copy_16m` | 21961.010 | MB/s |
| `dram_latency_16k` | 1.299 | ns |
| `dram_latency_256k` | 3.219 | ns |
| `dram_latency_4m` | 11.972 | ns |
| `dram_latency_16m` | 47.677 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 176.898 | ns |
| `wrap_row` | 110.703 | ns |
| `classify_wrapped_row` | 159.967 | ns |
| `chunk_200b` | 330.801 | ns |
| `chunk_200b_decode` | 324.909 | ns |
| `block_header_encode` | 67.193 | ns |
| `block_header_decode` | 102.665 | ns |
| `cc_build_reply` | 300.503 | ns |
| `cc_parse_command` | 221.937 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 25.957 | us |
| `boot_topology` | 7.355 | us |
| `databoard_push` | 1.492 | ns |
| `databoard_read_2_sources` | 2.348 | ns |
| `pid_step` | 2.987 | ns |
| `mixer_mix` | 9.015 | ns |
| `attitude_step` | 157.396 | ns |
| `sim_link_encode` | 156.456 | ns |
| `sim_link_decode` | 195.089 | ns |
| `boot_control_core` | 33.987 | us |
| `tick_setting_p50` | 0.234 | us |
| `tick_setting_p99` | 0.488 | us |
| `tick_setting_p999` | 0.542 | us |
| `tick_setting_max` | 3.965 | us |
| `tick_setting_mean` | 0.248 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_p50` | 0.365 | us |
| `tick_boosting_p99` | 0.498 | us |
| `tick_boosting_p999` | 0.700 | us |
| `tick_boosting_max` | 0.943 | us |
| `tick_boosting_mean` | 0.286 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_p50` | 0.235 | us |
| `tick_gliding_p99` | 0.557 | us |
| `tick_gliding_p999` | 1.188 | us |
| `tick_gliding_max` | 1.711 | us |
| `tick_gliding_mean` | 0.286 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_p50` | 0.183 | us |
| `tick_landing_p99` | 0.553 | us |
| `tick_landing_p999` | 0.567 | us |
| `tick_landing_max` | 0.605 | us |
| `tick_landing_mean` | 0.282 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_p50` | 0.076 | us |
| `tick_done_p99` | 0.152 | us |
| `tick_done_p999` | 0.167 | us |
| `tick_done_max` | 0.435 | us |
| `tick_done_mean` | 0.087 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 0.121 | us |
| `hitl_publish_p99` | 0.134 | us |
| `hitl_publish_p999` | 0.163 | us |
| `hitl_publish_max` | 0.514 | us |
| `hitl_publish_mean` | 0.119 | us |
<!-- coludo_bench: end of the generated part -->
