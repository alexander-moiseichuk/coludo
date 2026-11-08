# coludo_bench: host_i7-1185G7_panda

**panda** (ThinkPad T15 Gen 2i, i7-1185G7, the 28 W limit): the portable suite and the flight code on a laptop, as
a reference for how far the boards are from one. It has no storage or timing group, and the cross-check keeps it out
of the ranking.

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T161222_5c4002f6e223_host-x86_64.csv`](2026-11-08T161222_5c4002f6e223_host-x86_64.csv) (console: [`2026-11-08T161222_5c4002f6e223_host-x86_64.log`](2026-11-08T161222_5c4002f6e223_host-x86_64.log)), board `panda`, variant `host-x86_64`, commit `5c4002f6e223`.

| probe | result | detail |
|---|---|---|

| build and chip | |
|---|---|
| `board` | panda  |
| `suite` | 2  |
| `platform` | host-x86_64  |
| `chip` | 11th Gen Intel(R) Core(TM) i7-1185G7 @ 3.00GHz  |
| `os` | linux  |
| `cores` | 8  |
| `clock` | monotonic ns  |
| `commit` | 5c4002f6e223  |
| `rustc` | rustc 1.99.0 (b940084d7 2026-09-28)  |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 43588.015 | MOPS |
| `i32_mul_add` | 17310.489 | MOPS |
| `i32_div` | 2.578 | ns |
| `i64_mul` | 0.854 | ns |
| `i64_div` | 1.498 | ns |
| `f32_add` | 1.921 | ns |
| `f32_mul` | 1.921 | ns |
| `f32_div` | 4.482 | ns |
| `f32_mul_add` | 18561.116 | MFLOPS |
| `f32_sqrt_libm` | 4.695 | ns |
| `f32_sin_libm` | 9.689 | ns |
| `f32_atan2_libm` | 13.659 | ns |
| `f32_sqrt_native` | 4.748 | ns |
| `f32_sin_native` | 7.895 | ns |
| `f32_atan2_native` | 18.609 | ns |
| `f32_fma_native` | 1082.609 | MFLOPS |
| `f64_add` | 1.921 | ns |
| `f64_mul` | 1.921 | ns |
| `f64_div` | 5.122 | ns |
| `f64_sqrt_libm` | 5.976 | ns |
| `f64_sin_libm` | 10.893 | ns |
| `f64_sin_native` | 9.047 | ns |
| `crc32_16k` | 584.400 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `dram_offered` | 65536.000 | KB |
| `dram_read_4k` | 75300.534 | MB/s |
| `dram_write_4k` | 129597.633 | MB/s |
| `dram_copy_4k` | 223787.302 | MB/s |
| `dram_read_64k` | 70758.310 | MB/s |
| `dram_write_64k` | 90740.972 | MB/s |
| `dram_copy_64k` | 62128.090 | MB/s |
| `dram_read_512k` | 70875.933 | MB/s |
| `dram_write_512k` | 90804.446 | MB/s |
| `dram_copy_512k` | 60915.106 | MB/s |
| `dram_read_4m` | 56519.413 | MB/s |
| `dram_write_4m` | 52197.434 | MB/s |
| `dram_copy_4m` | 29604.732 | MB/s |
| `dram_read_16m` | 28978.313 | MB/s |
| `dram_write_16m` | 27306.013 | MB/s |
| `dram_copy_16m` | 22354.485 | MB/s |
| `dram_latency_16k` | 1.067 | ns |
| `dram_latency_256k` | 2.989 | ns |
| `dram_latency_4m` | 11.599 | ns |
| `dram_latency_16m` | 47.787 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 174.728 | ns |
| `wrap_row` | 110.889 | ns |
| `classify_wrapped_row` | 158.913 | ns |
| `chunk_200b` | 331.536 | ns |
| `chunk_200b_decode` | 324.865 | ns |
| `block_header_encode` | 64.168 | ns |
| `block_header_decode` | 101.248 | ns |
| `cc_build_reply` | 299.843 | ns |
| `cc_parse_command` | 207.645 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 25.139 | us |
| `boot_topology` | 7.384 | us |
| `databoard_push` | 1.494 | ns |
| `databoard_read_2_sources` | 2.379 | ns |
| `pid_step` | 3.004 | ns |
| `mixer_mix` | 8.987 | ns |
| `attitude_step` | 157.713 | ns |
| `sim_link_encode` | 157.665 | ns |
| `sim_link_decode` | 197.622 | ns |
| `boot_control_core` | 36.741 | us |
| `tick_setting_frame_p50` | 0.355 | us |
| `tick_setting_frame_p99` | 0.498 | us |
| `tick_setting_frame_p999` | 0.545 | us |
| `tick_setting_frame_max` | 3.680 | us |
| `tick_setting_frame_mean` | 0.377 | us |
| `tick_setting_between_p50` | 0.100 | us |
| `tick_setting_between_p99` | 0.221 | us |
| `tick_setting_between_p999` | 0.226 | us |
| `tick_setting_between_max` | 0.631 | us |
| `tick_setting_between_mean` | 0.124 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 0.409 | us |
| `tick_boosting_frame_p99` | 0.481 | us |
| `tick_boosting_frame_p999` | 0.488 | us |
| `tick_boosting_frame_max` | 0.902 | us |
| `tick_boosting_frame_mean` | 0.415 | us |
| `tick_boosting_between_p50` | 0.149 | us |
| `tick_boosting_between_p99` | 0.207 | us |
| `tick_boosting_between_p999` | 0.238 | us |
| `tick_boosting_between_max` | 0.740 | us |
| `tick_boosting_between_mean` | 0.161 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 0.431 | us |
| `tick_gliding_frame_p99` | 0.578 | us |
| `tick_gliding_frame_p999` | 1.157 | us |
| `tick_gliding_frame_max` | 2.084 | us |
| `tick_gliding_frame_mean` | 0.441 | us |
| `tick_gliding_between_p50` | 0.126 | us |
| `tick_gliding_between_p99` | 0.182 | us |
| `tick_gliding_between_p999` | 0.214 | us |
| `tick_gliding_between_max` | 0.223 | us |
| `tick_gliding_between_mean` | 0.134 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 0.425 | us |
| `tick_landing_frame_p99` | 0.555 | us |
| `tick_landing_frame_p999` | 0.586 | us |
| `tick_landing_frame_max` | 0.641 | us |
| `tick_landing_frame_mean` | 0.434 | us |
| `tick_landing_between_p50` | 0.125 | us |
| `tick_landing_between_p99` | 0.182 | us |
| `tick_landing_between_p999` | 0.184 | us |
| `tick_landing_between_max` | 0.209 | us |
| `tick_landing_between_mean` | 0.134 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 0.074 | us |
| `tick_done_frame_p99` | 0.151 | us |
| `tick_done_frame_p999` | 0.171 | us |
| `tick_done_frame_max` | 0.408 | us |
| `tick_done_frame_mean` | 0.087 | us |
| `tick_done_between_p50` | 0.073 | us |
| `tick_done_between_p99` | 0.104 | us |
| `tick_done_between_p999` | 0.106 | us |
| `tick_done_between_max` | 0.124 | us |
| `tick_done_between_mean` | 0.080 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 0.120 | us |
| `hitl_publish_p99` | 0.132 | us |
| `hitl_publish_p999` | 0.169 | us |
| `hitl_publish_max` | 0.577 | us |
| `hitl_publish_mean` | 0.119 | us |
<!-- coludo_bench: end of the generated part -->
