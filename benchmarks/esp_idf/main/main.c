/*
 * ESP-IDF Embedded Benchmark & Numerical Validation Runner (Phase 10A).
 *
 * Targets: ESP32, ESP32-S3, ESP32-P4 (and optionally ESP32-C3, ESP32-C6).
 * Uses esp_cpu_get_cycle_count() (CPU clock domain, 32-bit modular diff),
 * architecture instruction barriers, DRAM_ATTR static buffers, and a FreeRTOS
 * task pinned to Core 0 to prevent multicore migration.
 */

#include "pidr_bench_common.h"

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <stdint.h>
#include <stdio.h>

#ifndef PIDR_BENCH_IDF_TARGET
#define PIDR_BENCH_IDF_TARGET "esp_unknown"
#endif

#ifndef PIDR_BENCH_IDF_VER
#define PIDR_BENCH_IDF_VER "unknown"
#endif

#ifndef PIDR_BENCH_COMPILER_STR
#define PIDR_BENCH_COMPILER_STR "gcc"
#endif

#ifndef PIDR_BENCH_OPT_STR
#define PIDR_BENCH_OPT_STR "unknown"
#endif

/* Place all benchmark data buffers in internal DRAM (never PSRAM). */
DRAM_ATTR static pidr_resonator_config_t g_res_cfgs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
DRAM_ATTR static pidr_resonator_coeff_t g_coeffs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
DRAM_ATTR static pidr_resonator_state_t g_states[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
DRAM_ATTR static pidr_resonator_state_t g_ws_states[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
DRAM_ATTR static float g_diag_outputs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
DRAM_ATTR static float g_ws_outputs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
DRAM_ATTR static pidr_bench_storage_t g_storage;

static portMUX_TYPE s_bench_mux = portMUX_INITIALIZER_UNLOCKED;

static uint64_t esp_read_cycles(void *ctx) {
    (void)ctx;
#if defined(__XTENSA__)
    __asm__ volatile("isync" ::: "memory");
#elif defined(__riscv)
    __asm__ volatile("fence" ::: "memory");
#else
    __asm__ volatile("" ::: "memory");
#endif
    const uint32_t c = (uint32_t)esp_cpu_get_cycle_count();
    __asm__ volatile("" ::: "memory");
    return (uint64_t)c;
}

static uint64_t esp_diff_u32(uint64_t start, uint64_t end) {
    /* 32-bit modular subtraction handles wrap-around cleanly. */
    return (uint64_t)((uint32_t)end - (uint32_t)start);
}

static void esp_enter_crit(void *ctx) {
    (void)ctx;
    portENTER_CRITICAL(&s_bench_mux);
}

static void esp_exit_crit(void *ctx) {
    (void)ctx;
    portEXIT_CRITICAL(&s_bench_mux);
}

static size_t esp_stack_free_bytes(void *ctx) {
    (void)ctx;
    return (size_t)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t);
}

static void bench_task(void *arg) {
    (void)arg;

    g_storage.res_configs = g_res_cfgs;
    g_storage.coeffs = g_coeffs;
    g_storage.states = g_states;
    g_storage.ws_states = g_ws_states;
    g_storage.diag_outputs = g_diag_outputs;
    g_storage.ws_outputs = g_ws_outputs;
    g_storage.capacity = PIDR_BENCH_MAX_RESONATORS_DEFAULT;

    const uint64_t cpu_hz = (uint64_t)esp_rom_get_cpu_ticks_per_us() * 1000000ULL;

#if CONFIG_EMBEDDED_PIDR_IN_IRAM
    const char *code_reg = "IRAM";
#else
    const char *code_reg = "FLASH";
#endif

#if CONFIG_PIDR_BENCH_EXEC_CRITICAL
    const char *exec_mode = "CONTROLLED_CRITICAL";
    const bool use_crit = true;
#else
    const char *exec_mode = "RTOS_NORMAL_CORE0";
    const bool use_crit = false;
#endif

#if defined(__XTENSA__)
    const char *fpu_str = "xtensa_sp_fpu_madd_s";
#elif defined(__riscv_flen) && (__riscv_flen >= 32)
    const char *fpu_str = "riscv_fpu_fmadd_s";
#else
    const char *fpu_str = "soft_float_no_fpu";
#endif

    const pidr_bench_platform_t plat = {
        .mcu = PIDR_BENCH_IDF_TARGET,
        .board = PIDR_BENCH_IDF_TARGET "_devkit",
        .framework = "esp_idf",
        .sdk_version = PIDR_BENCH_IDF_VER,
        .compiler = PIDR_BENCH_COMPILER_STR,
        .code_region = code_reg,
        .data_region = "DRAM_INTERNAL",
        .opt_level = PIDR_BENCH_OPT_STR,
        .lto_status = "off",
        .exec_mode = exec_mode,
        .cache_info = "flash_cache_enabled_warm",
        .fpu_info = fpu_str,
        .flash_wait_states = "spi_flash_default",
        .cpu_freq_hz = cpu_hz,
        .timer_is_cycles = true,
        .measure_individual_in_critical = use_crit,
        .read_counter = esp_read_cycles,
        .counter_diff = esp_diff_u32,
        .enter_critical = esp_enter_crit,
        .exit_critical = esp_exit_crit,
        .prepare_cold_cache = NULL,
        .print_line = NULL,
        .get_stack_free_bytes = esp_stack_free_bytes,
        .ctx = NULL
    };

    puts("# BENCH_START framework=esp_idf");
    pidr_bench_print_abi_report(&plat);
    pidr_bench_print_coeff_report(&plat, &g_storage);

    const char *val_status = "NOT_RUN";
#if CONFIG_PIDR_BENCH_RUN_VALIDATION
    pidr_bench_validation_summary_t val_sum;
    const bool val_ok = pidr_bench_run_numerical_validation(&plat, &g_storage, &val_sum);
    val_status = val_ok ? "PASS" : "FAIL";
#endif

#if CONFIG_PIDR_BENCH_RUN_PERF
    const double overhead = pidr_bench_calibrate_overhead(&plat);
    const bool perf_ok = pidr_bench_run_all(&plat, &g_storage, val_status);
    printf("# BENCH_PERF_STATUS=%s\n", perf_ok ? "OK" : "PATH_VERIFY_FAIL");
#if defined(PIDR_BENCH_HAS_ORIGINALS) && (PIDR_BENCH_HAS_ORIGINALS != 0)
    const bool orig_ok = pidr_bench_run_originals_comparison(&plat, overhead, val_status);
    printf("# BENCH_ORIG_STATUS=%s\n", orig_ok ? "OK" : "FAIL");
#else
    (void)overhead;
#endif
#endif

    printf("# STACK_HIGH_WATER_FREE_BYTES=%zu\n", esp_stack_free_bytes(NULL));
    puts("# BENCH_END");
    vTaskDelete(NULL);
}

void app_main(void) {
    /* Pin to Core 0 to prevent multicore task migration during cycle counting. */
    xTaskCreatePinnedToCore(bench_task, "pidr_bench", 8192, NULL,
                            configMAX_PRIORITIES - 2, NULL, 0);
}
