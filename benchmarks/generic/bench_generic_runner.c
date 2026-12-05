/*
 * Generic Host Benchmark & Embedded Validation Runner (Phase 10A).
 *
 * Uses benchmarks/common/ with POSIX CLOCK_MONOTONIC (nanoseconds) for host
 * smoke-testing, CSV schema validation, coefficient hashing, and golden
 * numerical validation. Host timings are labeled timer_unit=ns and MUST NOT
 * be extrapolated to microcontrollers.
 *
 * CLI flags:
 *   --validate-only : Run ABI report, coeff digest, and numerical validation only
 *   --bench-only    : Run CSV benchmark suite (including pinned originals) only
 *   (default)       : Run validation first, then full CSV benchmark suite
 */

#define _POSIX_C_SOURCE 200809L

#include "pidr_bench_common.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#ifndef PIDR_BENCH_OPT_STR
#define PIDR_BENCH_OPT_STR "unknown"
#endif

#ifndef PIDR_BENCH_LTO_STR
#define PIDR_BENCH_LTO_STR "off"
#endif

#ifndef PIDR_BENCH_COMPILER_STR
#define PIDR_BENCH_COMPILER_STR "unknown"
#endif

static uint64_t host_read_ns(void *ctx) {
    (void)ctx;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t host_diff_u64(uint64_t start, uint64_t end) {
    return end - start;
}

/* Static benchmark storage (zero malloc). */
static pidr_resonator_config_t g_res_cfgs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
static pidr_resonator_coeff_t g_coeffs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
static pidr_resonator_state_t g_states[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
static pidr_resonator_state_t g_ws_states[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
static float g_diag_outputs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
static float g_ws_outputs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];

int main(int argc, char **argv) {
    bool run_val = true;
    bool run_bench = true;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--validate-only") == 0) {
            run_val = true;
            run_bench = false;
        } else if (strcmp(argv[i], "--bench-only") == 0) {
            run_val = false;
            run_bench = true;
        }
    }

    pidr_bench_storage_t storage = {
        .res_configs = g_res_cfgs,
        .coeffs = g_coeffs,
        .states = g_states,
        .ws_states = g_ws_states,
        .diag_outputs = g_diag_outputs,
        .ws_outputs = g_ws_outputs,
        .capacity = PIDR_BENCH_MAX_RESONATORS_DEFAULT
    };

    const pidr_bench_platform_t plat = {
        .mcu = "host_generic",
        .board = "host_os",
        .framework = "cmake_generic",
        .sdk_version = "posix",
        .compiler = PIDR_BENCH_COMPILER_STR,
        .code_region = "HOST_RAM",
        .data_region = "HOST_RAM",
        .opt_level = PIDR_BENCH_OPT_STR,
        .lto_status = PIDR_BENCH_LTO_STR,
        .exec_mode = "HOST_PROCESS",
        .cache_info = "host_cpu_cache",
        .fpu_info = "host_fpu",
        .flash_wait_states = "N/A",
        .cpu_freq_hz = 0ULL,
        .timer_is_cycles = false,
        .measure_individual_in_critical = false,
        .read_counter = host_read_ns,
        .counter_diff = host_diff_u64,
        .enter_critical = NULL,
        .exit_critical = NULL,
        .prepare_cold_cache = NULL,
        .print_line = NULL,
        .get_stack_free_bytes = NULL,
        .ctx = NULL
    };

    pidr_bench_print_abi_report(&plat);
    pidr_bench_print_coeff_report(&plat, &storage);

    const char *val_status = "NOT_RUN";
    if (run_val) {
        pidr_bench_validation_summary_t sum;
        const bool ok = pidr_bench_run_numerical_validation(&plat, &storage, &sum);
        val_status = ok ? "PASS" : "FAIL";
        if (!ok) {
            return 1;
        }
    }

    if (run_bench) {
        const double overhead = pidr_bench_calibrate_overhead(&plat);
        if (!pidr_bench_run_all(&plat, &storage, val_status)) {
            fprintf(stderr, "ERROR: one or more benchmark cases failed path verification\n");
            return 2;
        }
#if defined(PIDR_BENCH_HAS_ORIGINALS) && (PIDR_BENCH_HAS_ORIGINALS != 0)
        if (!pidr_bench_run_originals_comparison(&plat, overhead, val_status)) {
            fprintf(stderr, "ERROR: original-component comparison failed\n");
            return 3;
        }
#else
        (void)overhead;
#endif
    }

    return 0;
}
