# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(embedded_pidr_zephyr_benchmark)

set(BENCH_COMMON_DIR "${CMAKE_CURRENT_LIST_DIR}/../common")

target_sources(app PRIVATE
    src/main.c
    "${BENCH_COMMON_DIR}/pidr_bench_stats.c"
    "${BENCH_COMMON_DIR}/pidr_bench_cases.c"
    "${BENCH_COMMON_DIR}/pidr_bench_validation.c"
)
target_include_directories(app PRIVATE "${BENCH_COMMON_DIR}")

target_compile_options(app PRIVATE -std=c99 -Wall -Wextra -Wpedantic)

if(CONFIG_PIDR_BENCH_FORCE_O3)
    target_compile_options(app PRIVATE -O3)
    if(TARGET embedded_pidr)
        target_compile_options(embedded_pidr PRIVATE -O3)
    endif()
    set(BENCH_OPT_STR "-O3")
elseif(CONFIG_SPEED_OPTIMIZATIONS)
    set(BENCH_OPT_STR "-O2")
elseif(CONFIG_SIZE_OPTIMIZATIONS)
    set(BENCH_OPT_STR "-Os")
elseif(CONFIG_DEBUG_OPTIMIZATIONS)
    set(BENCH_OPT_STR "-Og")
else()
    set(BENCH_OPT_STR "default")
endif()

if(CONFIG_LTO)
    set(BENCH_LTO_STR "on")
else()
    set(BENCH_LTO_STR "off")
endif()

target_compile_definitions(app PRIVATE
    PIDR_BENCH_BOARD_STR="${BOARD}"
    PIDR_BENCH_SOC_STR="${CONFIG_SOC}"
    PIDR_BENCH_OPT_STR="${BENCH_OPT_STR}"
    PIDR_BENCH_LTO_STR="${BENCH_LTO_STR}"
    PIDR_BENCH_COMPILER_STR="${CMAKE_C_COMPILER_ID}_${CMAKE_C_COMPILER_VERSION}"
)
