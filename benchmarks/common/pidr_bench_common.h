#ifndef PIDR_BENCH_COMMON_H_
#define PIDR_BENCH_COMMON_H_

/*
 * Shared portable ISO C99 benchmark & embedded numerical validation core
 * for embedded_pidr (Phase 10A).
 *
 * Strictly external to include/ and src/. Zero dynamic allocation, zero
 * framework headers, zero platform-specific attributes.
 */

#include "embedded_pidr.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    PIDR_BENCH_MAX_RESONATORS_DEFAULT = 128U,
    PIDR_BENCH_WAVE_LEN = 256U,
    PIDR_BENCH_WARMUP_SAMPLES = 64U,
    PIDR_BENCH_LATENCY_SAMPLES = 256U,
    PIDR_BENCH_THROUGHPUT_CALLS = 1024U,
    PIDR_BENCH_OVERHEAD_TRIALS = 64U
};

/** @brief Prevent dead-code elimination of benchmark outputs in portable C99. */
#define PIDR_BENCH_SINK_FLOAT(val)                                             \
    do {                                                                       \
        static volatile float pidr_bench_sink_f_;                              \
        pidr_bench_sink_f_ = (val);                                            \
        (void)pidr_bench_sink_f_;                                              \
    } while (0)

/** @brief Saturation and tracking excitation regime for a benchmark case. */
typedef enum {
    PIDR_BENCH_SCEN_UNSAT = 0,
    PIDR_BENCH_SCEN_INT_SAT,
    PIDR_BENCH_SCEN_EXT_ZERO,
    PIDR_BENCH_SCEN_EXT_NONZERO,
    PIDR_BENCH_SCEN_INT_AND_EXT
} pidr_bench_scenario_t;

/** @brief Controller topology family for benchmark cases. */
typedef enum {
    PIDR_BENCH_CTRL_P = 0,
    PIDR_BENCH_CTRL_PI,
    PIDR_BENCH_CTRL_PID,
    PIDR_BENCH_CTRL_PID_VAR_DT,
    PIDR_BENCH_CTRL_PR,
    PIDR_BENCH_CTRL_PIR,
    PIDR_BENCH_CTRL_PIDR
} pidr_bench_ctrl_kind_t;

/** @brief Descriptor of one standardized benchmark case. */
typedef struct {
    const char *case_id;
    pidr_bench_ctrl_kind_t ctrl_kind;
    size_t resonator_count;
    bool phase_comp;
    bool diag_enabled;
    bool aw_enabled;
    pidr_bench_scenario_t scenario;
} pidr_bench_case_t;

/** @brief Statistical summary computed from individual-call measurements. */
typedef struct {
    double mean;
    double median;
    double min_val;
    double max_obs;
    double stddev;
    double p95;
    double p99;
    double jitter_range;
    double jitter_p99;
    uint32_t sample_count;
    double overhead;
} pidr_bench_stats_t;

/** @brief Result of executing one benchmark case (latency + throughput + path check). */
typedef struct {
    pidr_bench_stats_t latency;
    double throughput_per_call;
    uint32_t throughput_calls;
    uint32_t saturated_samples;
    uint32_t aw_nonzero_samples;
    uint32_t tracking_nonzero_samples;
    uint32_t coeff_hash;
    float final_output;
    bool path_verified;
    bool skipped;
} pidr_bench_run_result_t;

/**
 * @brief Caller-provided static storage placed in the target data region
 *        (e.g., DRAM_ATTR on ESP-IDF, SRAM or __dtcm_bss_section on STM32H7).
 */
typedef struct {
    pidr_model_t model;
    pidr_controller_t ctrl;
    pidr_workspace_t workspace;
    pidr_resonator_config_t *res_configs;
    pidr_resonator_coeff_t *coeffs;
    pidr_resonator_state_t *states;
    pidr_resonator_state_t *ws_states;
    float *diag_outputs;
    float *ws_outputs;
    size_t capacity;
} pidr_bench_storage_t;

/**
 * @brief Platform hooks and metadata supplied by generic/esp_idf/zephyr runners.
 */
typedef struct {
    const char *mcu;
    const char *board;
    const char *framework;
    const char *sdk_version;
    const char *compiler;
    const char *code_region;
    const char *data_region;
    const char *opt_level;
    const char *lto_status;
    const char *exec_mode;
    const char *cache_info;
    const char *fpu_info;
    const char *flash_wait_states;
    uint64_t cpu_freq_hz;
    bool timer_is_cycles;
    bool measure_individual_in_critical;
    uint64_t (*read_counter)(void *ctx);
    uint64_t (*counter_diff)(uint64_t start, uint64_t end);
    void (*enter_critical)(void *ctx);
    void (*exit_critical)(void *ctx);
    void (*prepare_cold_cache)(void *ctx);
    void (*print_line)(const char *line);
    size_t (*get_stack_free_bytes)(void *ctx);
    void *ctx;
} pidr_bench_platform_t;

/** @brief Summary of the embedded numerical validation suite. */
typedef struct {
    uint32_t total_checks;
    uint32_t passed_checks;
    uint32_t failed_checks;
    double worst_abs_err;
    double worst_norm_err;
    uint32_t coeff_digest;
    bool all_passed;
} pidr_bench_validation_summary_t;

/* ---- Statistics engine (pidr_bench_stats.c) ---- */

double pidr_bench_calibrate_overhead(const pidr_bench_platform_t *plat);

void pidr_bench_compute_stats(const uint64_t *raw_samples,
                              uint32_t count,
                              double overhead,
                              pidr_bench_stats_t *out_stats);

/* ---- Standardized benchmark suite (pidr_bench_cases.c) ---- */

const pidr_bench_case_t *pidr_bench_get_cases(size_t *out_count);

const char *pidr_bench_ctrl_kind_name(pidr_bench_ctrl_kind_t kind);

const char *pidr_bench_scenario_name(pidr_bench_scenario_t scen);

uint32_t pidr_bench_hash_float(uint32_t h, float v);

uint32_t pidr_bench_hash_model(const pidr_model_t *model);

void pidr_bench_print_abi_report(const pidr_bench_platform_t *plat);

void pidr_bench_print_coeff_report(const pidr_bench_platform_t *plat,
                                   pidr_bench_storage_t *storage);

void pidr_bench_print_csv_header(const pidr_bench_platform_t *plat);

void pidr_bench_print_csv_row(const pidr_bench_platform_t *plat,
                              const char *impl_name,
                              const pidr_bench_case_t *bc,
                              const pidr_bench_run_result_t *res,
                              const char *validation_status);

bool pidr_bench_run_case(const pidr_bench_platform_t *plat,
                         pidr_bench_storage_t *storage,
                         const pidr_bench_case_t *bc,
                         double overhead,
                         pidr_bench_run_result_t *out_res);

bool pidr_bench_run_all(const pidr_bench_platform_t *plat,
                        pidr_bench_storage_t *storage,
                        const char *validation_status);

/* ---- Embedded numerical validation suite (pidr_bench_validation.c) ---- */

bool pidr_bench_run_numerical_validation(const pidr_bench_platform_t *plat,
                                         pidr_bench_storage_t *storage,
                                         pidr_bench_validation_summary_t *summary);

/* ---- Optional original-component comparison (pidr_bench_orig_compare.c) ---- */
#if defined(PIDR_BENCH_HAS_ORIGINALS) && (PIDR_BENCH_HAS_ORIGINALS != 0)
bool pidr_bench_run_originals_comparison(const pidr_bench_platform_t *plat,
                                         double overhead,
                                         const char *validation_status);
#endif

#ifdef __cplusplus
}
#endif

#endif /* PIDR_BENCH_COMMON_H_ */
