# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# The kernels at -O3, as the Rust suite is built at opt-level 3, and with no floating-point contraction, which Rust
# never does (GCC's GNU C default would fuse f32_mul_add's multiply and add); the run reports these flags.
idf_component_register(SRCS "bench_gcc.c"
                       PRIV_REQUIRES esp_timer esp_hw_support heap)
set(kernel_flags "-O3" "-ffp-contract=off")
target_compile_options(${COMPONENT_LIB} PRIVATE ${kernel_flags})
string(JOIN " " kernel_flags_text ${kernel_flags})
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    BENCH_COMMIT="${COLUDO_BENCH_COMMIT}"
    BENCH_VARIANT="${COLUDO_BENCH_VARIANT}"
    BENCH_FLAGS="${kernel_flags_text}")
