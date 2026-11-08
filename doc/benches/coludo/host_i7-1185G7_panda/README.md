# coludo_bench: host_i7-1185G7_panda

**panda** (ThinkPad T15 Gen 2i, i7-1185G7, the 28 W limit): the portable suite and the flight code on a laptop, as
a reference for how far the boards are from one. It has no storage or timing group, and the cross-check keeps it out
of the ranking; its `dram_*` rows share no name with a board's, so its portable score is cpu and codec alone.

- Its read is one 32-bit load a word, the same code as the boards, while its write compiles to vector stores and its
  copy is glibc's memcpy: at 4 KB the read's 36.4 GB/s against the write's 130.5 and the copy's 215.6 is those
  instructions, not the cache (at 16 MB 14.7, 26.8 and 21.7 GB/s).
- Found here: suite 1 read a buffer never written, the kernel's shared zero page in the cache (60.1 GB/s at 16 MB),
  so since suite 2 the buffer is written once first; suite 3's first run went in `-dirty` over a regenerated board
  README, so the host's stamp now counts only the binary's own sources (08a3df0b00db).

<!-- coludo_bench: generated, tools/coludo_bench.py -->
The latest run: [`2026-11-08T170005_08a3df0b00db_host-x86_64.csv`](2026-11-08T170005_08a3df0b00db_host-x86_64.csv) (console: [`2026-11-08T170005_08a3df0b00db_host-x86_64.log`](2026-11-08T170005_08a3df0b00db_host-x86_64.log)), board `panda`, variant `host-x86_64`, commit `08a3df0b00db`.

| probe | result | detail |
|---|---|---|

| build and chip | |
|---|---|
| `board` | panda  |
| `suite` | 3  |
| `platform` | host-x86_64  |
| `chip` | 11th Gen Intel(R) Core(TM) i7-1185G7 @ 3.00GHz  |
| `os` | linux  |
| `cores` | 8  |
| `clock` | monotonic ns  |
| `commit` | 08a3df0b00db  |
| `rustc` | rustc 1.99.0 (b940084d7 2026-09-28)  |
| `flight_config` | launches/20261205/TMS-8/tms8.config  |
| `flight_config_id` | 9d2a68f3a34c  |

**cpu**

| metric | value | unit |
|---|---:|---|
| `i32_add_xor_shift` | 43388.847 | MOPS |
| `i32_mul_add` | 17231.118 | MOPS |
| `i32_div` | 2.562 | ns |
| `i64_mul` | 0.854 | ns |
| `i64_div` | 1.498 | ns |
| `f32_add` | 1.921 | ns |
| `f32_mul` | 1.921 | ns |
| `f32_div` | 4.482 | ns |
| `f32_mul_add` | 18615.269 | MFLOPS |
| `f32_sqrt_libm` | 4.695 | ns |
| `f32_sin_libm` | 9.673 | ns |
| `f32_atan2_libm` | 13.660 | ns |
| `f32_sqrt_native` | 4.771 | ns |
| `f32_sin_native` | 7.897 | ns |
| `f32_atan2_native` | 18.609 | ns |
| `f32_fma_native` | 1082.582 | MFLOPS |
| `f64_add` | 1.921 | ns |
| `f64_mul` | 1.921 | ns |
| `f64_div` | 5.122 | ns |
| `f64_sqrt_libm` | 5.976 | ns |
| `f64_sin_libm` | 10.801 | ns |
| `f64_sin_native` | 9.051 | ns |
| `crc32_16k` | 583.339 | MB/s |

**memory**

| metric | value | unit |
|---|---:|---|
| `dram_offered` | 65536.000 | KB |
| `dram_read_4k` | 36352.737 | MB/s |
| `dram_write_4k` | 130462.175 | MB/s |
| `dram_copy_4k` | 215644.475 | MB/s |
| `dram_read_64k` | 25366.913 | MB/s |
| `dram_write_64k` | 90771.883 | MB/s |
| `dram_copy_64k` | 62058.210 | MB/s |
| `dram_read_512k` | 25395.294 | MB/s |
| `dram_write_512k` | 90584.068 | MB/s |
| `dram_copy_512k` | 56145.615 | MB/s |
| `dram_read_4m` | 24621.000 | MB/s |
| `dram_write_4m` | 51783.316 | MB/s |
| `dram_copy_4m` | 28932.562 | MB/s |
| `dram_read_16m` | 14695.225 | MB/s |
| `dram_write_16m` | 26789.433 | MB/s |
| `dram_copy_16m` | 21740.167 | MB/s |
| `dram_latency_16k` | 1.068 | ns |
| `dram_latency_256k` | 2.989 | ns |
| `dram_latency_4m` | 11.833 | ns |
| `dram_latency_16m` | 48.689 | ns |

**codec**

| metric | value | unit |
|---|---:|---|
| `row_13_cells` | 176.131 | ns |
| `wrap_row` | 111.739 | ns |
| `classify_wrapped_row` | 158.954 | ns |
| `chunk_200b` | 332.288 | ns |
| `chunk_200b_decode` | 324.726 | ns |
| `block_header_encode` | 64.090 | ns |
| `block_header_decode` | 101.132 | ns |
| `cc_build_reply` | 309.386 | ns |
| `cc_parse_command` | 203.744 | ns |

**flight**

| metric | value | unit |
|---|---:|---|
| `boot_config_parse` | 25.126 | us |
| `boot_topology` | 7.435 | us |
| `databoard_push` | 1.494 | ns |
| `databoard_read_2_sources` | 2.388 | ns |
| `pid_step` | 3.007 | ns |
| `mixer_mix` | 9.001 | ns |
| `attitude_step` | 157.445 | ns |
| `sim_link_encode` | 154.257 | ns |
| `sim_link_decode` | 195.924 | ns |
| `boot_control_core` | 38.596 | us |
| `tick_setting_frame_p50` | 0.358 | us |
| `tick_setting_frame_p99` | 0.502 | us |
| `tick_setting_frame_p999` | 0.549 | us |
| `tick_setting_frame_max` | 4.122 | us |
| `tick_setting_frame_mean` | 0.379 | us |
| `tick_setting_between_p50` | 0.100 | us |
| `tick_setting_between_p99` | 0.215 | us |
| `tick_setting_between_p999` | 0.252 | us |
| `tick_setting_between_max` | 2.030 | us |
| `tick_setting_between_mean` | 0.126 | us |
| `tick_setting_actuated` | 0.000 | ticks |
| `tick_boosting_frame_p50` | 0.405 | us |
| `tick_boosting_frame_p99` | 0.519 | us |
| `tick_boosting_frame_p999` | 0.529 | us |
| `tick_boosting_frame_max` | 0.752 | us |
| `tick_boosting_frame_mean` | 0.411 | us |
| `tick_boosting_between_p50` | 0.148 | us |
| `tick_boosting_between_p99` | 0.191 | us |
| `tick_boosting_between_p999` | 0.231 | us |
| `tick_boosting_between_max` | 1.052 | us |
| `tick_boosting_between_mean` | 0.162 | us |
| `tick_boosting_actuated` | 300.000 | ticks |
| `tick_gliding_frame_p50` | 0.426 | us |
| `tick_gliding_frame_p99` | 0.574 | us |
| `tick_gliding_frame_p999` | 1.063 | us |
| `tick_gliding_frame_max` | 1.753 | us |
| `tick_gliding_frame_mean` | 0.435 | us |
| `tick_gliding_between_p50` | 0.125 | us |
| `tick_gliding_between_p99` | 0.179 | us |
| `tick_gliding_between_p999` | 0.195 | us |
| `tick_gliding_between_max` | 0.232 | us |
| `tick_gliding_between_mean` | 0.133 | us |
| `tick_gliding_actuated` | 2000.000 | ticks |
| `tick_landing_frame_p50` | 0.423 | us |
| `tick_landing_frame_p99` | 0.570 | us |
| `tick_landing_frame_p999` | 0.576 | us |
| `tick_landing_frame_max` | 0.581 | us |
| `tick_landing_frame_mean` | 0.431 | us |
| `tick_landing_between_p50` | 0.125 | us |
| `tick_landing_between_p99` | 0.177 | us |
| `tick_landing_between_p999` | 0.178 | us |
| `tick_landing_between_max` | 0.178 | us |
| `tick_landing_between_mean` | 0.133 | us |
| `tick_landing_actuated` | 500.000 | ticks |
| `tick_done_frame_p50` | 0.075 | us |
| `tick_done_frame_p99` | 0.143 | us |
| `tick_done_frame_p999` | 0.169 | us |
| `tick_done_frame_max` | 0.407 | us |
| `tick_done_frame_mean` | 0.088 | us |
| `tick_done_between_p50` | 0.074 | us |
| `tick_done_between_p99` | 0.107 | us |
| `tick_done_between_p999` | 0.119 | us |
| `tick_done_between_max` | 0.132 | us |
| `tick_done_between_mean` | 0.081 | us |
| `tick_done_actuated` | 1.000 | ticks |
| `hitl_publish_p50` | 0.119 | us |
| `hitl_publish_p99` | 0.132 | us |
| `hitl_publish_p999` | 0.165 | us |
| `hitl_publish_max` | 0.574 | us |
| `hitl_publish_mean` | 0.118 | us |
<!-- coludo_bench: end of the generated part -->
