# Coludo project, copyright under MIT license, Alexander Moiseichuk
#
# coludo_bench's kernels in C, built by ESP-IDF's GCC, and Espressif's CoreMark (doc/benches/coludo/gcc): the same
# cases as the Rust suite's (crates/coludo_bench: cpu, the internal SRAM's read and write), timed the same way, so a
# board's GCC run against its Rust run tells the compiler from the silicon. Build with build.sh <target> (on possu).
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# one lock per target, kept with the sources: the CoreMark component as it was built for that chip
idf_build_set_property(DEPENDENCIES_LOCK "${CMAKE_CURRENT_LIST_DIR}/dependencies.lock.${IDF_TARGET}")
project(bench_gcc)
