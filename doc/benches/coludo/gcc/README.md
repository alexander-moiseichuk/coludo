# coludo_bench in C: GCC against Rust, and CoreMark

The Rust suite ranks boards on the same Rust code. On the S3, though, Rust reaches the Xtensa cores only through
Espressif's LLVM fork, so part of the S3's gap to the RISC-V cores could be the compiler's.
`src/avionics/bench_gcc` separates the two:
- **The kernels.** It builds the suite's cpu kernels and the internal SRAM's read and write in C, line for line, with
  ESP-IDF's GCC (14.2.0, `-O3`, no floating-point contraction, which Rust never does). They are timed exactly as the
  Rust suite times them.
- **CoreMark.** It then runs Espressif's CoreMark port (1.1.0~2, single-threaded, `-O3` as Espressif builds it).
- **Same conditions.** Each board runs the same ESP-IDF (v5.5.5) and the sdkconfig of its Rust variant.

Runs of 2026-11-16 at commit 52b7c55: the S3 (`esp32s3_HW678`, as `s3`) and the P4 v1.3 (`esp32p4v1.3_WaveShare`, the
taster, as `p4-v1`), against their Rust runs (`s3`, 2026-11-16; `p4-v1`, suite 3, 2026-11-08).

| board | clock | CoreMark | CoreMark/MHz |
|---|---:|---:|---:|
| ESP32-S3 (Xtensa LX7), one core | 240 MHz | 607.9 | 2.53 |
| ESP32-P4 v1.3 (Espressif's RISC-V HP core), one core | 360 MHz | 1086.7 | 3.02 |

The S3's figure matches what Espressif publishes for one core (about 2.56/MHz), so the setup reproduces theirs.

| kernels (metrics) | S3: GCC against Rust | P4 v1.3: GCC against Rust |
|---|---:|---:|
| integer: i32, i64, CRC-32 (6) | 1.04x | 0.84x |
| f32: add, multiply, divide latency; 16-lane multiply-add (4) | 1.35x | 0.99x |
| the C library's sqrt, sin, atan2 and fmaf, f64 sin (5) | 1.10x | 0.70x |
| f64 in software: add, multiply, divide (3) | 0.99x | 1.00x |
| internal SRAM: read, write on 64 KB (2) | 1.25x | 1.00x |

| per clock, S3 against P4 v1.3 (240 against 360 MHz) | with Rust | with GCC |
|---|---:|---:|
| integer (6) | 0.60x | 0.75x |
| f32 (4) | 0.50x | 0.68x |
| f64 in software (3) | 0.80x | 0.80x |
| internal SRAM (2) | 0.65x | 0.81x |
| CoreMark | -- | 0.84x |

| metric | unit | S3 Rust | S3 GCC | P4 Rust | P4 GCC |
|---|---|---:|---:|---:|---:|
| i32 add/xor/shift, 16 lanes | MOPS | 155.1 | 92.5 | 339.7 | 339.5 |
| i32 multiply-add, 16 lanes | MOPS | 153.1 | 86.6 | 339.8 | 339.6 |
| i32 divide | ns | 100.7 | 67.0 | 50.3 | 53.0 |
| i64 multiply | ns | 151.5 | 100.6 | 58.7 | 58.6 |
| i64 divide | ns | 701.7 | 682.1 | 134.1 | 371.4 |
| CRC-32, 16 KiB | MB/s | 18.3 | 29.8 | 32.5 | 32.5 |
| f32 add; multiply | ns | 54.5; 54.5 | 46.1; 41.9 | 22.4; 22.3 | 19.5; 27.9 |
| f32 divide | ns | 268.5 | 255.6 | 83.7 | 80.9 |
| f32 multiply-add, 16 lanes | MFLOPS | 75.9 | 156.9 | 330.9 | 331.1 |
| f32 fused (`fmaf`), 16 lanes | MFLOPS | 90.3 | 93.4 | 615.5 | 140.1 |
| f32 sqrt (C library) | ns | 482.5 | 318.2 | 80.9 | 117.2 |
| f64 divide (software) | ns | 2389 | 2383 | 804 | 804 |
| SRAM read; write, 64 KB | MB/s | 382; 636 | 449; 848 | 1138; 1139 | 1139; 1139 |

- **On Espressif's RISC-V core the two compilers are alike.** GCC and Rust's LLVM run the throughput kernels, CRC-32,
  the SRAM and software f64 within 0.96-1.03x of each other. The differences are a few calls:
  - the 64-bit divide: GCC calls `__udivdi3` (371 against 134 ns);
  - `sqrtf`: GCC adds an errno fallback beside `fsqrt.s` (117 against 81 ns);
  - the loop around `fmaf`: both use `fmadd.s`, and GCC's runs 0.23x;
  - the f32 add and multiply latencies: 1.14x and 0.80x.
- **On the S3's Xtensa core they differ kernel by kernel.**
  - GCC is 1.5-2.1x faster on the CRC-32, the f32 lanes, the 32-bit divide and the 64-bit multiply, and 1.2-1.3x on the
    SRAM.
  - It is 0.57-0.60x on the 16-lane integer kernels, where both compilers run short of the 16 registers a window
    shows.
  - Over the sets, GCC leads by 4% in integer work, 35% in f32 and 25% in SRAM.
- **So the LX7 is slower per clock than Espressif's RISC-V core in silicon too**, and Rust widens it in float and
  memory work.
  - CoreMark puts the S3 at 0.84x the P4 per MHz, and GCC's kernels at 0.68-0.81x.
  - With Rust on both cores it is 0.50-0.65x. On the S3 itself, Rust's Xtensa backend costs 26% of the f32 speed
    against GCC (15% on the latency chains, half on the 16 lanes) and 20% of the SRAM rate, but 4% of the integer
    speed.
  - The integer ratio moves further, from 0.75x with GCC to 0.60x with Rust, mostly on the P4's side: there the 64-bit
    divide, a library call, takes 371 ns in GCC's build and 134 in Rust's. Without that metric the integer work runs
    0.74x with GCC and 0.70x with Rust.
  - f64 runs in software alike with both: 0.80x.
- **For a coludo-kind stack on the S3** (float-heavy control, logging through the SRAM), the compiler is part of the
  choice. By the kernels, Rust gives about a quarter of the LX7's f32 speed and a fifth of its SRAM rate to its
  compiler. Under Rust, coludo's own float steps run 0.41-0.67x the P4 per clock (the mixer 0.41x, the PID step 0.62x,
  the attitude step 0.67x), against 0.68x for GCC's f32 kernels; the tick itself has been built only in Rust.
- **The C5 runs the P4's core.** Its core ids are the P4's, without the F extension, and its Rust integer kernels match
  the P4's per clock to 0.1%. So the per-clock figures above stand for the C5's integer work too; its own GCC run is
  pending.

**Running it**:
1. Build on possu: `src/avionics/bench_gcc/possu.sh <esp32s3|esp32p4|esp32c5>`. It puts the chip's GCC, at the
   version ESP-IDF recommends, on PATH.
2. Flash with the Rust variant it mirrors: `PORT=<by-id> src/avionics/bench/flash.sh <s3|p4-v1|c5> <elf>`. It is
   checked against the same chip, flash and table, and on the P4 it goes into `ota_0` of the flight table.
3. Collect: `tools/coludo_bench.py collect <port> doc/benches/coludo/gcc/<board> --board <name>`. The run is suite
   `gcc-1`, so the Rust cross-check never takes it.
4. A flight board then gets its flight firmware back. The taster ran ELF 398f4225 (read from its `ota_0` before the
   run), and `firmware/flash.sh` put that image back; the hub saw it in SETTING again with config 8f46669d5a6a.
