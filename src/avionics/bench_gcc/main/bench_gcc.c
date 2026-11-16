/*
 * Coludo project, copyright under MIT license, Alexander Moiseichuk
 *
 * coludo_bench's kernels in C with ESP-IDF's GCC, and Espressif's CoreMark (doc/benches/coludo/gcc). The kernels are
 * crates/coludo_bench's, line for line: the cpu group (integer and float latency and throughput, CRC-32) and the
 * internal SRAM's read and write, each timed as measure.rs times it -- nanoseconds per call, loop included, the best
 * of five runs of a count doubled until a run lasts its budget -- with Rust's core::hint::black_box as an empty asm
 * statement taking the value's address and clobbering memory, which is what black_box compiles to. Then CoreMark,
 * single-threaded, its own report captured from stdout. The lines and the dump are the Rust runner's, so
 * tools/coludo_bench.py files a run; `meta;suite` is gcc-1, which the Rust suite's cross-check never takes.
 */

#include <float.h>
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_chip_info.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

/* The tag every line starts with. */
#define TAG "coludo_bench"
/* Rounds of the chains per call of a throughput kernel (cpu.rs ROUNDS). */
#define ROUNDS 64
/* The chains of a throughput kernel (cpu.rs CHAINS). */
#define CHAINS 16
/* Runs per cost, the best kept (measure.rs RUNS). */
#define RUNS 5
/* About how long one run of a cost lasts, us (measure.rs RUN_BUDGET_US). */
#define RUN_BUDGET_US 2000
/* A memory case's run, us (memory.rs BUDGET_US). */
#define MEMORY_BUDGET_US 20000
/* The most calls a run takes (measure.rs MOST_CALLS). */
#define MOST_CALLS (1u << 24)
/* Words a pass of the SRAM read and write (memory.rs UNROLL). */
#define UNROLL 8
/* The SRAM buffer, bytes: the 64 KB case. */
#define SRAM_BYTES (64 << 10)
/* How often the closing dump repeats, ms. */
#define DUMP_EVERY_MS 30000

/* Rust's core::hint::black_box: the value goes to memory, and the compiler takes it as read and changed there. */
#define BLACK_BOX(lvalue) __asm__ volatile("" : : "r"(&(lvalue)) : "memory")

/* The cycle counter's measured rate, Hz. */
static uint32_t hertz;

/* The cycle counter: CCOUNT on the S3, the cycle CSR on the RISC-V chips, as ESP-IDF reads it. */
static inline uint32_t ticks(void)
{
    return (uint32_t)esp_cpu_get_cycle_count();
}

/* Nanoseconds per call of the statements after `budget_us` into `result`: the best of RUNS runs of a count doubled
 * from one until a run lasts the budget (measure.rs cost_within, the body inlined as Rust's closure is). */
#define COST_WITHIN(result, budget_us, ...)                                                                          \
    do {                                                                                                             \
        uint32_t budget_ = (uint32_t)((uint64_t)hertz * (budget_us) / 1000000u), count_ = 1, best_ = UINT32_MAX;     \
        for (;;) {                                                                                                   \
            uint32_t start_ = ticks();                                                                               \
            for (uint32_t call_ = 0; call_ < count_; call_++) {                                                      \
                __VA_ARGS__                                                                                          \
            }                                                                                                        \
            if (count_ >= MOST_CALLS || ticks() - start_ >= budget_) {                                               \
                break;                                                                                               \
            }                                                                                                        \
            count_ *= 2;                                                                                             \
        }                                                                                                            \
        for (int run_ = 0; run_ < RUNS; run_++) {                                                                    \
            uint32_t start_ = ticks();                                                                               \
            for (uint32_t call_ = 0; call_ < count_; call_++) {                                                      \
                __VA_ARGS__                                                                                          \
            }                                                                                                        \
            uint32_t took_ = ticks() - start_;                                                                       \
            if (took_ < best_) {                                                                                     \
                best_ = took_;                                                                                       \
            }                                                                                                        \
        }                                                                                                            \
        (result) = (double)best_ * 1e9 / (double)hertz / (double)count_;                                             \
    } while (0)

/* As COST_WITHIN, each run about RUN_BUDGET_US. */
#define COST(result, ...) COST_WITHIN(result, RUN_BUDGET_US, __VA_ARGS__)

/* The lines kept for the dump. */
static char **kept;
/* How many lines are kept, and room for how many. */
static size_t kept_count, kept_room;

/* zlib's CRC-32 table (recorder_wire::crc32's), in flash as Rust's const table is. */
static const uint32_t CRC_TABLE[256] = {
    0x00000000u, 0x77073096u, 0xee0e612cu, 0x990951bau, 0x076dc419u, 0x706af48fu,
    0xe963a535u, 0x9e6495a3u, 0x0edb8832u, 0x79dcb8a4u, 0xe0d5e91eu, 0x97d2d988u,
    0x09b64c2bu, 0x7eb17cbdu, 0xe7b82d07u, 0x90bf1d91u, 0x1db71064u, 0x6ab020f2u,
    0xf3b97148u, 0x84be41deu, 0x1adad47du, 0x6ddde4ebu, 0xf4d4b551u, 0x83d385c7u,
    0x136c9856u, 0x646ba8c0u, 0xfd62f97au, 0x8a65c9ecu, 0x14015c4fu, 0x63066cd9u,
    0xfa0f3d63u, 0x8d080df5u, 0x3b6e20c8u, 0x4c69105eu, 0xd56041e4u, 0xa2677172u,
    0x3c03e4d1u, 0x4b04d447u, 0xd20d85fdu, 0xa50ab56bu, 0x35b5a8fau, 0x42b2986cu,
    0xdbbbc9d6u, 0xacbcf940u, 0x32d86ce3u, 0x45df5c75u, 0xdcd60dcfu, 0xabd13d59u,
    0x26d930acu, 0x51de003au, 0xc8d75180u, 0xbfd06116u, 0x21b4f4b5u, 0x56b3c423u,
    0xcfba9599u, 0xb8bda50fu, 0x2802b89eu, 0x5f058808u, 0xc60cd9b2u, 0xb10be924u,
    0x2f6f7c87u, 0x58684c11u, 0xc1611dabu, 0xb6662d3du, 0x76dc4190u, 0x01db7106u,
    0x98d220bcu, 0xefd5102au, 0x71b18589u, 0x06b6b51fu, 0x9fbfe4a5u, 0xe8b8d433u,
    0x7807c9a2u, 0x0f00f934u, 0x9609a88eu, 0xe10e9818u, 0x7f6a0dbbu, 0x086d3d2du,
    0x91646c97u, 0xe6635c01u, 0x6b6b51f4u, 0x1c6c6162u, 0x856530d8u, 0xf262004eu,
    0x6c0695edu, 0x1b01a57bu, 0x8208f4c1u, 0xf50fc457u, 0x65b0d9c6u, 0x12b7e950u,
    0x8bbeb8eau, 0xfcb9887cu, 0x62dd1ddfu, 0x15da2d49u, 0x8cd37cf3u, 0xfbd44c65u,
    0x4db26158u, 0x3ab551ceu, 0xa3bc0074u, 0xd4bb30e2u, 0x4adfa541u, 0x3dd895d7u,
    0xa4d1c46du, 0xd3d6f4fbu, 0x4369e96au, 0x346ed9fcu, 0xad678846u, 0xda60b8d0u,
    0x44042d73u, 0x33031de5u, 0xaa0a4c5fu, 0xdd0d7cc9u, 0x5005713cu, 0x270241aau,
    0xbe0b1010u, 0xc90c2086u, 0x5768b525u, 0x206f85b3u, 0xb966d409u, 0xce61e49fu,
    0x5edef90eu, 0x29d9c998u, 0xb0d09822u, 0xc7d7a8b4u, 0x59b33d17u, 0x2eb40d81u,
    0xb7bd5c3bu, 0xc0ba6cadu, 0xedb88320u, 0x9abfb3b6u, 0x03b6e20cu, 0x74b1d29au,
    0xead54739u, 0x9dd277afu, 0x04db2615u, 0x73dc1683u, 0xe3630b12u, 0x94643b84u,
    0x0d6d6a3eu, 0x7a6a5aa8u, 0xe40ecf0bu, 0x9309ff9du, 0x0a00ae27u, 0x7d079eb1u,
    0xf00f9344u, 0x8708a3d2u, 0x1e01f268u, 0x6906c2feu, 0xf762575du, 0x806567cbu,
    0x196c3671u, 0x6e6b06e7u, 0xfed41b76u, 0x89d32be0u, 0x10da7a5au, 0x67dd4accu,
    0xf9b9df6fu, 0x8ebeeff9u, 0x17b7be43u, 0x60b08ed5u, 0xd6d6a3e8u, 0xa1d1937eu,
    0x38d8c2c4u, 0x4fdff252u, 0xd1bb67f1u, 0xa6bc5767u, 0x3fb506ddu, 0x48b2364bu,
    0xd80d2bdau, 0xaf0a1b4cu, 0x36034af6u, 0x41047a60u, 0xdf60efc3u, 0xa867df55u,
    0x316e8eefu, 0x4669be79u, 0xcb61b38cu, 0xbc66831au, 0x256fd2a0u, 0x5268e236u,
    0xcc0c7795u, 0xbb0b4703u, 0x220216b9u, 0x5505262fu, 0xc5ba3bbeu, 0xb2bd0b28u,
    0x2bb45a92u, 0x5cb36a04u, 0xc2d7ffa7u, 0xb5d0cf31u, 0x2cd99e8bu, 0x5bdeae1du,
    0x9b64c2b0u, 0xec63f226u, 0x756aa39cu, 0x026d930au, 0x9c0906a9u, 0xeb0e363fu,
    0x72076785u, 0x05005713u, 0x95bf4a82u, 0xe2b87a14u, 0x7bb12baeu, 0x0cb61b38u,
    0x92d28e9bu, 0xe5d5be0du, 0x7cdcefb7u, 0x0bdbdf21u, 0x86d3d2d4u, 0xf1d4e242u,
    0x68ddb3f8u, 0x1fda836eu, 0x81be16cdu, 0xf6b9265bu, 0x6fb077e1u, 0x18b74777u,
    0x88085ae6u, 0xff0f6a70u, 0x66063bcau, 0x11010b5cu, 0x8f659effu, 0xf862ae69u,
    0x616bffd3u, 0x166ccf45u, 0xa00ae278u, 0xd70dd2eeu, 0x4e048354u, 0x3903b3c2u,
    0xa7672661u, 0xd06016f7u, 0x4969474du, 0x3e6e77dbu, 0xaed16a4au, 0xd9d65adcu,
    0x40df0b66u, 0x37d83bf0u, 0xa9bcae53u, 0xdebb9ec5u, 0x47b2cf7fu, 0x30b5ffe9u,
    0xbdbdf21cu, 0xcabac28au, 0x53b39330u, 0x24b4a3a6u, 0xbad03605u, 0xcdd70693u,
    0x54de5729u, 0x23d967bfu, 0xb3667a2eu, 0xc4614ab8u, 0x5d681b02u, 0x2a6f2b94u,
    0xb40bbe37u, 0xc30c8ea1u, 0x5a05df1bu, 0x2d02ef8du,
};

/* recorder_wire::crc32: zlib's CRC-32 of `bytes`, continuing from `previous`. */
static uint32_t crc32(uint32_t previous, const uint8_t *bytes, size_t length)
{
    uint32_t reg = ~previous;
    for (size_t index = 0; index < length; index++) {
        reg = CRC_TABLE[(reg ^ bytes[index]) & 0xff] ^ (reg >> 8);
    }
    return ~reg;
}

/* Print `line` and keep it for the dump. */
static void keep(char *line)
{
    printf("%s\n", line);
    if (kept_count == kept_room) {
        kept_room = kept_room ? kept_room * 2 : 128;
        kept = realloc(kept, kept_room * sizeof *kept);
    }
    kept[kept_count++] = line;
}

/* `text` with ';' and line breaks made spaces, trimmed (report.rs clean), in a new string. */
static char *clean(const char *text)
{
    while (*text == ' ') {
        text++;
    }
    char *copy = strdup(text);
    for (char *cursor = copy; *cursor; cursor++) {
        if (*cursor == ';' || *cursor == '\n' || *cursor == '\r') {
            *cursor = ' ';
        }
    }
    for (size_t end = strlen(copy); end > 0 && copy[end - 1] == ' '; end--) {
        copy[end - 1] = '\0';
    }
    return copy;
}

/* A line of `format`, kept. */
static void keep_format(const char *format, ...)
{
    va_list arguments;
    va_start(arguments, format);
    char *line = NULL;
    if (vasprintf(&line, format, arguments) >= 0) {
        keep(line);
    }
    va_end(arguments);
}

/* `value` in `unit` under group;name, three decimals as report.rs prints it (NaN as NaN). */
static void value(const char *group, const char *name, double number, const char *unit)
{
    if (isnan(number)) {
        keep_format(TAG ";%s;%s;NaN;%s", group, name, unit);
    } else {
        keep_format(TAG ";%s;%s;%.3f;%s", group, name, number, unit);
    }
}

/* A fact: a text value and its detail. */
static void fact(const char *group, const char *name, const char *text, const char *detail)
{
    char *value_text = clean(text), *detail_text = clean(detail);
    keep_format(TAG ";%s;%s;%s;%s", group, name, value_text, detail_text);
    free(value_text);
    free(detail_text);
}

/* A meta fact. */
static void meta(const char *name, const char *text)
{
    fact("meta", name, text, "");
}

/* A progress note, printed and never kept. */
static void note(const char *text)
{
    printf(TAG ";note;%s\n", text);
}

/* Every kept line between begin and end, with their count and CRC-32 (report.rs dump). */
static void dump(void)
{
    printf(TAG ";begin;%u\n", (unsigned)kept_count);
    uint32_t crc = 0;
    for (size_t index = 0; index < kept_count; index++) {
        printf("%s\n", kept[index]);
        crc = crc32(crc, (const uint8_t *)kept[index], strlen(kept[index]));
        crc = crc32(crc, (const uint8_t *)"\n", 1);
    }
    printf(TAG ";end;%u;%08" PRIx32 "\n", (unsigned)kept_count, crc);
    fflush(stdout);
}

/* Millions of operations a second, for `operations` per call taking `nanoseconds`. */
static double millions(double operations, double nanoseconds)
{
    return operations * 1e3 / nanoseconds;
}

/* The facts of the build and the chip. */
static void facts(void)
{
    meta("suite", "gcc-1");
    meta("platform", BENCH_VARIANT);
    meta("mcu", CONFIG_IDF_TARGET);
    meta("commit", BENCH_COMMIT);
    meta("compiler", "gcc " __VERSION__);
    meta("kernel_flags", BENCH_FLAGS);
    meta("idf", esp_get_idf_version());
    esp_chip_info_t info;
    esp_chip_info(&info);
    char text[64];
    snprintf(text, sizeof text, "%d", (int)info.model);
    meta("chip_model", text);
    snprintf(text, sizeof text, "v%d.%d", info.revision / 100, info.revision % 100);
    meta("chip_revision", text);
    snprintf(text, sizeof text, "%d", info.cores);
    meta("cores", text);
    snprintf(text, sizeof text, "%d", CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    meta("cpu_mhz_configured", text);
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_BASE) == ESP_OK) {
        snprintf(text, sizeof text, "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        meta("mac", text);
    }
}

/* The cycle counter's rate against esp_timer over 100 ms (clock.rs). */
static void calibrate(void)
{
    uint32_t start_cycles = ticks();
    int64_t start_us = esp_timer_get_time();
    while (esp_timer_get_time() - start_us < 100000) {
    }
    uint32_t elapsed = ticks() - start_cycles;
    int64_t took = esp_timer_get_time() - start_us;
    hertz = (uint32_t)((uint64_t)elapsed * 1000000u / (uint64_t)took);
    value("meta", "cpu_clock_measured", hertz / 1e6, "MHz");
}

/* cpu.rs integers(): add/xor/shift and multiply-add throughput, the latency of a division and a 64-bit multiply and
 * division. */
static void integers(void)
{
    uint32_t lanes[CHAINS];
    for (int lane = 0; lane < CHAINS; lane++) {
        lanes[lane] = (uint32_t)lane * 0x01010101u + 1;
    }
    double nanoseconds;
    COST(nanoseconds,
         for (int round = 0; round < ROUNDS; round++) {
             for (int lane = 0; lane < CHAINS; lane++) {
                 lanes[lane] = (lanes[lane] + 0x9E3779B9u) ^ (lanes[lane] >> 7);
             }
         }
         BLACK_BOX(lanes););
    value("cpu", "i32_add_xor_shift", millions(ROUNDS * CHAINS * 3, nanoseconds), "MOPS");
    COST(nanoseconds,
         for (int round = 0; round < ROUNDS; round++) {
             for (int lane = 0; lane < CHAINS; lane++) {
                 lanes[lane] = lanes[lane] * 0x01000193u + (lanes[lane] >> 3);
             }
         }
         BLACK_BOX(lanes););
    value("cpu", "i32_mul_add", millions(ROUNDS * CHAINS * 3, nanoseconds), "MOPS");
    uint32_t word = 12345;
    COST(nanoseconds, uint32_t operand_ = word; BLACK_BOX(operand_); uint32_t quotient_ = 1000000007u / (operand_ | 1u);
         BLACK_BOX(quotient_); word = quotient_ + word;);
    value("cpu", "i32_div", nanoseconds, "ns");
    uint64_t big = 0x0123456789ABCDEFull;
    COST(nanoseconds, uint64_t operand_ = big; BLACK_BOX(operand_);
         uint64_t product_ = operand_ * 0x9E3779B97F4A7C15ull + 1; BLACK_BOX(product_); big = product_;);
    value("cpu", "i64_mul", nanoseconds, "ns");
    COST(nanoseconds, uint64_t operand_ = big; BLACK_BOX(operand_);
         uint64_t quotient_ = operand_ / 1000u + 0x0123456789ABCDEFull; BLACK_BOX(quotient_); big = quotient_;);
    value("cpu", "i64_div", nanoseconds, "ns");
}

/* cpu.rs floats(): f32 add, multiply, divide latency, multiply-add throughput, and the C library's sqrt, sin and
 * atan2 (the Rust run's `_native`: the same newlib's sin and atan2, while its sqrt is `fsqrt.s` on the P4 and
 * compiler-builtins' on the S3), and the fused multiply-add's throughput. */
static void floats(void)
{
    float number = 1.0001f, other = 0.9999f;
    double nanoseconds;
    COST(nanoseconds, float sum_ = number + other; BLACK_BOX(sum_); number = sum_;);
    value("cpu", "f32_add", nanoseconds, "ns");
    float product = 1.0f, growth = 1.0f + FLT_EPSILON;
    COST(nanoseconds, float next_ = product * growth; BLACK_BOX(next_); product = next_;);
    value("cpu", "f32_mul", nanoseconds, "ns");
    COST(nanoseconds, float operand_ = number; BLACK_BOX(operand_); float inverse_ = 1.0f / operand_;
         BLACK_BOX(inverse_); number = inverse_;);
    value("cpu", "f32_div", nanoseconds, "ns");
    float lanes[CHAINS];
    for (int lane = 0; lane < CHAINS; lane++) {
        lanes[lane] = 1.0f + (float)lane * 0.01f;
    }
    COST(nanoseconds,
         for (int round = 0; round < ROUNDS; round++) {
             for (int lane = 0; lane < CHAINS; lane++) {
                 lanes[lane] = lanes[lane] * 0.9999f + 0.0001f;
             }
         }
         BLACK_BOX(lanes););
    value("cpu", "f32_mul_add", millions(ROUNDS * CHAINS * 2, nanoseconds), "MFLOPS");
    COST(nanoseconds, float operand_ = number; BLACK_BOX(operand_); float root_ = sqrtf(operand_); BLACK_BOX(root_);
         number = root_;);
    value("cpu", "f32_sqrt_native", nanoseconds, "ns");
    COST(nanoseconds, float operand_ = number; BLACK_BOX(operand_); float sine_ = sinf(operand_); BLACK_BOX(sine_);
         number = sine_;);
    value("cpu", "f32_sin_native", nanoseconds, "ns");
    COST(nanoseconds, float operand_ = number; BLACK_BOX(operand_); float angle_ = atan2f(operand_, other);
         BLACK_BOX(angle_); number = angle_;);
    value("cpu", "f32_atan2_native", nanoseconds, "ns");
    COST(nanoseconds,
         for (int round = 0; round < ROUNDS; round++) {
             for (int lane = 0; lane < CHAINS; lane++) {
                 lanes[lane] = fmaf(lanes[lane], 0.9999f, 0.0001f);
             }
         }
         BLACK_BOX(lanes););
    value("cpu", "f32_fma_native", millions(ROUNDS * CHAINS * 2, nanoseconds), "MFLOPS");
}

/* cpu.rs doubles(): f64 add, multiply, divide (software on these cores) and the C library's sin. */
static void doubles(void)
{
    double number = 1.0001, other = 0.9999, nanoseconds;
    COST(nanoseconds, double sum_ = number + other; BLACK_BOX(sum_); number = sum_;);
    value("cpu", "f64_add", nanoseconds, "ns");
    double product = 1.0, growth = 1.0 + DBL_EPSILON;
    COST(nanoseconds, double next_ = product * growth; BLACK_BOX(next_); product = next_;);
    value("cpu", "f64_mul", nanoseconds, "ns");
    COST(nanoseconds, double operand_ = number; BLACK_BOX(operand_); double inverse_ = 1.0 / operand_;
         BLACK_BOX(inverse_); number = inverse_;);
    value("cpu", "f64_div", nanoseconds, "ns");
    COST(nanoseconds, double operand_ = number; BLACK_BOX(operand_); double sine_ = sin(operand_); BLACK_BOX(sine_);
         number = sine_;);
    value("cpu", "f64_sin_native", nanoseconds, "ns");
}

/* cpu.rs crc(): recorder_wire's CRC-32 over 16 KiB on the heap. */
static void crc(void)
{
    const size_t length = 16384;
    uint8_t *data = malloc(length);
    for (size_t index = 0; index < length; index++) {
        data[index] = (uint8_t)(index * 31 + 7);
    }
    double nanoseconds;
    COST(nanoseconds, BLACK_BOX(data); uint32_t sum_ = crc32(0, data, length); BLACK_BOX(sum_););
    value("cpu", "crc32_16k", (double)length * 1e3 / nanoseconds, "MB/s");
    free(data);
}

/* memory.rs bandwidth() on 64 KB of internal SRAM: a volatile load of every word, UNROLL a pass, and a fill. */
static void sram(void)
{
    uint32_t *words = heap_caps_aligned_calloc(64, 1, SRAM_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (words == NULL) {
        note("memory: no internal block to measure");
        return;
    }
    const size_t count = SRAM_BYTES / 4;
    double nanoseconds;
    COST_WITHIN(nanoseconds, MEMORY_BUDGET_US, uint32_t *base_ = words; BLACK_BOX(base_);
                for (size_t block_ = 0; block_ + UNROLL <= count; block_ += UNROLL) {
                    for (int word_ = 0; word_ < UNROLL; word_++) {
                        (void)((volatile uint32_t *)base_)[block_ + word_];
                    }
                });
    value("memory", "internal_read_64k", SRAM_BYTES * 1e3 / nanoseconds, "MB/s");
    uint32_t pattern = 0x5A5A5A5Au;
    COST_WITHIN(nanoseconds, MEMORY_BUDGET_US, pattern = (pattern << 1) | (pattern >> 31); uint32_t *base_ = words;
                BLACK_BOX(base_);
                for (size_t block_ = 0; block_ + UNROLL <= count; block_ += UNROLL) {
                    for (int word_ = 0; word_ < UNROLL; word_++) {
                        base_[block_ + word_] = pattern;
                    }
                });
    value("memory", "internal_write_64k", SRAM_BYTES * 1e3 / nanoseconds, "MB/s");
    heap_caps_free(words);
}

/* CoreMark's main(), from espressif/coremark: single-threaded, its own report. */
extern int main(void);

/* The value after `label` in CoreMark's report `text`, NaN when it is not there. */
static double coremark_field(const char *text, const char *label)
{
    const char *found = strstr(text, label);
    if (found == NULL) {
        return NAN;
    }
    found = strchr(found, ':');
    return found ? strtod(found + 1, NULL) : NAN;
}

/* CoreMark, its report captured from this task's stdout into memory: its iterations a second, CoreMark/MHz on the
 * measured clock, its run time, whether it validated and its result line; the report echoed as notes. */
static void coremark(void)
{
    static char text[4096];
    memset(text, 0, sizeof text);
    FILE *saved = stdout;
    FILE *capture = fmemopen(text, sizeof text - 1, "w");
    if (capture == NULL) {
        note("coremark: no memory stream, so no CoreMark");
        return;
    }
    note("coremark: running, at least 10 s");
    fflush(stdout);
    stdout = capture;
    main();
    fflush(capture);
    stdout = saved;
    fclose(capture);
    double per_second = coremark_field(text, "Iterations/Sec");
    value("coremark", "iterations_per_s", per_second, "it/s");
    value("coremark", "coremark_per_mhz", per_second / (hertz / 1e6), "CoreMark/MHz");
    value("coremark", "iterations", coremark_field(text, "Iterations       :"), "iterations");
    value("coremark", "total_time", coremark_field(text, "Total time (secs)"), "s");
    fact("coremark", "validated", strstr(text, "Correct operation validated") ? "pass" : "fail", "");
    const char *result = strstr(text, "CoreMark 1.0 :");
    if (result != NULL) {
        char line[256];
        size_t length = strcspn(result, "\n");
        snprintf(line, sizeof line, "%.*s", (int)(length < sizeof line - 1 ? length : sizeof line - 1), result);
        fact("coremark", "result", line, "");
    }
    for (char *line = strtok(text, "\n"); line != NULL; line = strtok(NULL, "\n")) {
        printf(TAG ";note;coremark: %s\n", line);
    }
}

/* The run: the facts, the clock, the kernels, CoreMark; then the dump, repeated. */
void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(2000));
    facts();
    calibrate();
    note("the kernels: cpu, then the internal SRAM");
    integers();
    floats();
    doubles();
    crc();
    sram();
    coremark();
    note("done: the dump repeats every 30 s");
    for (;;) {
        dump();
        vTaskDelay(pdMS_TO_TICKS(DUMP_EVERY_MS));
    }
}
