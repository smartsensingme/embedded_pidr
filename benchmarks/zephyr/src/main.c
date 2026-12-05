/*
 * SPDX-License-Identifier: MIT
 *
 * Zephyr RTOS Embedded Benchmark & Numerical Validation Runner (Phase 10A).
 *
 * Priority targets:
 *   - STM32G474 (nucleo_g474re, Cortex-M4F): Flash vs CCM SRAM, data in SRAM.
 *   - STM32H743 (nucleo_h743zi, Cortex-M7):  Flash+SRAM vs ITCM+SRAM vs ITCM+DTCM.
 *
 * Cycle counter: ARM CoreSight DWT->CYCCNT (CPU clock domain, 32-bit modular
 * subtraction, __DSB()/__ISB() barriers, LAR unlock on Cortex-M7).
 */

#include "pidr_bench_common.h"

#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/sys/printk.h>
#include <zephyr/version.h>
#include <cmsis_core.h>

#include <stdint.h>
#include <stdio.h>

#ifndef PIDR_BENCH_BOARD_STR
#define PIDR_BENCH_BOARD_STR "zephyr_board"
#endif

#ifndef PIDR_BENCH_SOC_STR
#define PIDR_BENCH_SOC_STR "stm32"
#endif

#ifndef PIDR_BENCH_OPT_STR
#define PIDR_BENCH_OPT_STR "unknown"
#endif

#ifndef PIDR_BENCH_LTO_STR
#define PIDR_BENCH_LTO_STR "off"
#endif

#ifndef PIDR_BENCH_COMPILER_STR
#define PIDR_BENCH_COMPILER_STR "gcc"
#endif

#if defined(CONFIG_PIDR_BENCH_DATA_DTCM)
#define PIDR_BENCH_DATA_ATTR __dtcm_bss_section
#define PIDR_BENCH_DATA_REGION_STR "DTCM"
#else
#define PIDR_BENCH_DATA_ATTR
#define PIDR_BENCH_DATA_REGION_STR "SRAM"
#endif

/* Static benchmark storage (zero malloc; placed in SRAM or DTCM via macro). */
PIDR_BENCH_DATA_ATTR static pidr_resonator_config_t g_res_cfgs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
PIDR_BENCH_DATA_ATTR static pidr_resonator_coeff_t g_coeffs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
PIDR_BENCH_DATA_ATTR static pidr_resonator_state_t g_states[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
PIDR_BENCH_DATA_ATTR static pidr_resonator_state_t g_ws_states[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
PIDR_BENCH_DATA_ATTR static float g_diag_outputs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
PIDR_BENCH_DATA_ATTR static float g_ws_outputs[PIDR_BENCH_MAX_RESONATORS_DEFAULT];
PIDR_BENCH_DATA_ATTR static pidr_bench_storage_t g_storage;

typedef struct {
    unsigned int irq_key;
} zephyr_bench_ctx_t;

static bool dwt_cyccnt_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    __DSB();
    __ISB();

#if defined(DWT_LAR_KEY) || defined(CONFIG_CPU_CORTEX_M7)
    /* Unlock DWT Software Lock Access Register on Cortex-M7 (CoreSight). */
    *(volatile uint32_t *)0xE0001FB0UL = 0xC5ACCE55UL;
    __DSB();
#endif

    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U) {
        return false;
    }

    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();

    const uint32_t c0 = DWT->CYCCNT;
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    const uint32_t c1 = DWT->CYCCNT;
    return (c1 != c0);
}

static uint64_t dwt_read_cycles(void *ctx) {
    (void)ctx;
    __DSB();
    __ISB();
    const uint32_t c = DWT->CYCCNT;
    __asm__ volatile("" ::: "memory");
    return (uint64_t)c;
}

static uint64_t dwt_diff_u32(uint64_t start, uint64_t end) {
    /* 32-bit unsigned modular subtraction handles wrap-around cleanly. */
    return (uint64_t)((uint32_t)end - (uint32_t)start);
}

static void zephyr_enter_crit(void *ctx) {
    zephyr_bench_ctx_t *z = (zephyr_bench_ctx_t *)ctx;
    z->irq_key = irq_lock();
}

static void zephyr_exit_crit(void *ctx) {
    zephyr_bench_ctx_t *z = (zephyr_bench_ctx_t *)ctx;
    irq_unlock(z->irq_key);
}

static size_t zephyr_stack_free_bytes(void *ctx) {
    (void)ctx;
#if defined(CONFIG_INIT_STACKS) && defined(CONFIG_THREAD_STACK_INFO)
    size_t unused = 0U;
    if (k_thread_stack_space_get(k_current_get(), &unused) == 0) {
        return unused;
    }
#endif
    return 0U;
}

int main(void) {
    const bool dwt_ok = dwt_cyccnt_init();
    if (!dwt_ok) {
        puts("# ERROR DWT->CYCCNT unavailable or not incrementing");
        return -1;
    }

    g_storage.res_configs = g_res_cfgs;
    g_storage.coeffs = g_coeffs;
    g_storage.states = g_states;
    g_storage.ws_states = g_ws_states;
    g_storage.diag_outputs = g_diag_outputs;
    g_storage.ws_outputs = g_ws_outputs;
    g_storage.capacity = PIDR_BENCH_MAX_RESONATORS_DEFAULT;

#if defined(CONFIG_EMBEDDED_PIDR_RELOCATE)
#if defined(CONFIG_CPU_CORTEX_M7)
    const char *code_reg = "ITCM";
#else
    const char *code_reg = "CCM";
#endif
#else
    const char *code_reg = "FLASH";
#endif

#if defined(CONFIG_PIDR_BENCH_EXEC_CRITICAL)
    const char *exec_mode = "CONTROLLED_CRITICAL";
    const bool use_crit = true;
#else
    const char *exec_mode = "RTOS_NORMAL";
    const bool use_crit = false;
#endif

#if defined(CONFIG_CPU_CORTEX_M7)
    const char *fpu_str = "fpv5_d16_hard_vfma";
    const char *cache_str = "icache_dcache_warm";
#else
    const char *fpu_str = "fpv4_sp_d16_hard_vfma";
    const char *cache_str = "art_prefetch_warm";
#endif

    zephyr_bench_ctx_t zctx = {0};

    const pidr_bench_platform_t plat = {
        .mcu = PIDR_BENCH_SOC_STR,
        .board = PIDR_BENCH_BOARD_STR,
        .framework = "zephyr",
        .sdk_version = KERNEL_VERSION_STRING,
        .compiler = PIDR_BENCH_COMPILER_STR,
        .code_region = code_reg,
        .data_region = PIDR_BENCH_DATA_REGION_STR,
        .opt_level = PIDR_BENCH_OPT_STR,
        .lto_status = PIDR_BENCH_LTO_STR,
        .exec_mode = exec_mode,
        .cache_info = cache_str,
        .fpu_info = fpu_str,
        .flash_wait_states = "soc_dts_default",
        .cpu_freq_hz = (uint64_t)sys_clock_hw_cycles_per_sec(),
        .timer_is_cycles = true,
        .measure_individual_in_critical = use_crit,
        .read_counter = dwt_read_cycles,
        .counter_diff = dwt_diff_u32,
        .enter_critical = zephyr_enter_crit,
        .exit_critical = zephyr_exit_crit,
        .prepare_cold_cache = NULL,
        .print_line = NULL,
        .get_stack_free_bytes = zephyr_stack_free_bytes,
        .ctx = &zctx
    };

    puts("# BENCH_START framework=zephyr");
    pidr_bench_print_abi_report(&plat);
    pidr_bench_print_coeff_report(&plat, &g_storage);

    const char *val_status = "NOT_RUN";
#if defined(CONFIG_PIDR_BENCH_RUN_VALIDATION)
    pidr_bench_validation_summary_t val_sum;
    const bool val_ok = pidr_bench_run_numerical_validation(&plat, &g_storage, &val_sum);
    val_status = val_ok ? "PASS" : "FAIL";
#endif

#if defined(CONFIG_PIDR_BENCH_RUN_PERF)
    const bool perf_ok = pidr_bench_run_all(&plat, &g_storage, val_status);
    printf("# BENCH_PERF_STATUS=%s\n", perf_ok ? "OK" : "PATH_VERIFY_FAIL");
#endif

    printf("# STACK_HIGH_WATER_FREE_BYTES=%zu\n", zephyr_stack_free_bytes(&zctx));
    puts("# BENCH_END");
    return 0;
}
