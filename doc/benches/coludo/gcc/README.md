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
| sqrt, sin, atan2, fused multiply-add (a call or an instruction), f64 sin (5) | 1.10x | 0.70x |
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
| f32 sqrt | ns | 482.5 | 318.2 | 80.9 | 117.2 |
| f64 divide (software) | ns | 2389 | 2383 | 804 | 804 |
| SRAM read; write, 64 KB | MB/s | 382; 636 | 449; 848 | 1138; 1139 | 1139; 1139 |

- **On Espressif's RISC-V core the two compilers are alike in most kernels.** GCC and Rust's LLVM run the throughput
  kernels, the CRC-32, the SRAM and software f64 within 0.98-1.02x of each other. They differ on:
  - the 64-bit divide by a constant: GCC calls the ROM's `__udivdi3` (371 ns), where LLVM inlines a multiply by the
    reciprocal (134 ns);
  - `sqrtf`: GCC adds an errno fallback beside `fsqrt.s` (117 against 81 ns);
  - the loop around `fmaf`: both use `fmadd.s`, but GCC turns the loops around, into one 64-deep dependent chain per
    lane, and runs 0.23x;
  - the f32 add and multiply latency loops, the same five instructions in another order: 1.14x and 0.80x.
- **On the S3's Xtensa core they differ kernel by kernel, and the code shows why.**
  - Loops: GCC runs Xtensa's zero-overhead `loop` where Espressif's LLVM counts and branches. That gives GCC the
    CRC-32 at 1.63x and the SRAM read and write at 1.18x and 1.33x, with the same loads and stores.
  - Scheduling: on the 16-lane f32 multiply-add, GCC issues the multiplies in batches and then the adds; LLVM runs
    each lane's multiply and add back to back, 14 of the 16 lanes through one temporary register. GCC runs it 2.07x.
  - Registers: on the 16-lane integer kernels GCC spills more, 50-56 stack accesses a round against LLVM's 12, and
    runs them 0.57-0.60x.
  - The bench's barrier (`black_box`, which sends each step's value through a stack slot): in the f32 add, multiply
    and divide latencies and the 32-bit divide (GCC 1.05-1.50x), LLVM builds the slot's address inside the loop with
    three instructions (`movi`, `add.n`, `addi`) where GCC uses one `addi` or none, and in the 32-bit divide it also
    reloads a constant from the literal pool that GCC keeps in a register. Those ratios size the barrier more than the
    arithmetic.
  - The 64-bit multiply (GCC 1.51x): LLVM carries into the high word with a branch and reloads both halves of the
    constant every step; GCC computes the carry with `nsau` and keeps the low half in a register.
  - Espressif's LLVM emits no zero-overhead `loop` anywhere in the bench's Rust code; the probe's one is written by
    hand.
  - The library: Rust's `sqrtf` on the S3 is compiler-builtins' software root, GCC's is newlib's, on the FPU's
    `sqrt0.s`. GCC runs it 1.52x.
  - Over the sets, GCC runs 1.04x Rust's speed in integer work, 1.35x in f32 and 1.25x in SRAM.
- **So the LX7 is slower per clock than Espressif's RISC-V core in silicon too, by less than Rust shows.**
  - CoreMark, one thread under GCC on each chip, puts the S3 at 0.84x the P4 per MHz.
  - The integer kernels run 0.60x the P4 per clock under Rust and 0.75x under GCC. With each chip's faster compiler
    per kernel they run 0.91x, leaving out the constant divide, which LLVM inlines on RISC-V and both compilers leave
    to the ROM on Xtensa (0.29x).
  - The f32 kernels run 0.50x under Rust and 0.68x under GCC; f64 in software 0.80x with both.
  - The two Rusts are two LLVMs: the S3's is espup's `esp` (rustc 1.95 on Espressif's LLVM 21 fork), the P4's and
    the C5's upstream nightly-2026-10-05 (rustc 1.101 on LLVM 23). GCC is 14.2.0 on both.
- **For a coludo-like stack on the S3, the compiler's share is not measured.** coludo's own code has been built only in
  Rust, and the kernels do not size it:
  - its float steps lean on library calls on this core. The attitude step calls the ROM's f32 divide (the FPU has no
    single divide instruction, and GCC's code calls the same routine), `sqrtf`, `fmodf` and newlib's sine, cosine and
    arctangent; the mixer rounds with a `rintf` call where the P4 converts inline. Under Rust these steps run
    0.41-0.67x the P4 per clock (`s3-xip`: the mixer, the PID step, the attitude step), against the f32 kernels'
    0.50x;
  - its logging copies with `memcpy`, the ROM's in both languages, and checks its records with
    `recorder_wire::crc32`, the CRC-32 kernel's own code, whose C port GCC runs 1.63x;
  - the caches and where the code runs moved the S3's one-core spare 10x (1.9x to 18.6x: the largest caches about 5x,
    the PSRAM about 2x); the compilers differ by 1.35x at most over a kernel set, 2.07x on one kernel.
- **The C5 runs the P4's core.** Its core ids are the P4's, without the F extension, and its Rust integer kernels match
  the P4's per clock to 0.2%, but for the 32-bit divide (one cycle more, 0.95x): 0.99x over the six. So the per-clock
  figures above stand for the C5's integer work too; its own GCC run is pending.

**Running it**:
1. Build on possu: `src/avionics/bench_gcc/possu.sh <esp32s3|esp32p4|esp32c5>`. It puts the chip's GCC, at the
   version ESP-IDF recommends, on PATH.
2. Flash with the Rust variant it mirrors: `PORT=<by-id> src/avionics/bench/flash.sh <s3|p4-v1|c5> <elf>`. It is
   checked against the same chip, flash and table, and on the P4 it goes into `ota_0` of the flight table.
3. Collect: `tools/coludo_bench.py collect <port> doc/benches/coludo/gcc/<board> --board <name>`. The run is suite
   `gcc-1`, so the Rust cross-check never takes it.
4. A flight board then gets its flight firmware back. The taster ran ELF 398f4225 (read from its `ota_0` before the
   run), and `firmware/flash.sh` put that image back; the hub saw it in SETTING again with config 8f46669d5a6a.
