/**
 * @file app_main.c
 * @brief ESP-IDF IRAM relocation example for embedded_pidr.
 *
 * Demonstrates:
 * - Enabling CONFIG_EMBEDDED_PIDR_IN_IRAM=y (in sdkconfig.defaults) so that
 *   esp_idf/linker.lf relocates the 4 real-time compilation units
 *   (pidr_update, pidr_pid_core, pidr_resonator_core, pidr_anti_windup) to
 *   internal RAM (IRAM text + DRAM rodata) while keeping pidr_prepare,
 *   pidr_lifecycle, and pidr_diagnostics in Flash.
 * - Explicit application-side internal DRAM placement (DRAM_ATTR) for all
 *   controller structures and buffers accessed by the hot path. Code
 *   relocation alone does NOT place caller-allocated buffers in internal RAM
 *   (never place them in PSRAM if cache-off execution is required).
 * - Exercises all hot-path entry points (pidr_update, pidr_apply_tracking,
 *   pidr_apply_tracking_for_sample, and pidr_update_variable_dt) so ELF/MAP
 *   audits can inspect every symbol and its external dependencies.
 *
 * IMPORTANT — FPU in ISR warning:
 * - embedded_pidr performs single-precision floating-point arithmetic.
 * - On ESP32 and ESP32-S3 (Xtensa with lazy FPU context saving), using FPU
 *   instructions inside an ISR is NOT generally safe unless specific ESP-IDF
 *   constraints are met (typically only allowed from a high-priority task or
 *   with explicit FPU handling). Always consult the target's ESP-IDF
 *   documentation before calling floating-point code from an ISR.
 */

#include <stddef.h>
#include <stdint.h>

#include "embedded_pidr.h"
#include "esp_attr.h"
#include "esp_log.h"

static const char *TAG = "pidr_iram";

#define NUM_RESONATORS 3U

/*
 * Application-owned buffers explicitly placed in internal DRAM.
 * Note: DRAM_ATTR belongs strictly in application code, never in embedded_pidr.
 */
static DRAM_ATTR pidr_model_t s_pidr_model;
static DRAM_ATTR pidr_controller_t s_pidr_ctrl;
static DRAM_ATTR pidr_resonator_coeff_t s_coeffs[NUM_RESONATORS];
static DRAM_ATTR pidr_resonator_state_t s_states[NUM_RESONATORS];
static DRAM_ATTR pidr_resonator_state_t s_ws_states[NUM_RESONATORS];
static DRAM_ATTR float s_diag_outputs[NUM_RESONATORS];
static DRAM_ATTR float s_ws_outputs[NUM_RESONATORS];
static DRAM_ATTR pidr_workspace_t s_workspace = {
    .candidate_states = s_ws_states,
    .candidate_outputs = s_ws_outputs,
    .capacity = NUM_RESONATORS,
};

/* Separate pure-PID variable-dt instance (for ELF/MAP audit of expm1f). */
static DRAM_ATTR pidr_model_t s_var_model;
static DRAM_ATTR pidr_controller_t s_var_ctrl;

void app_main(void)
{
    /* 1. Prepare and initialize fixed-dt PIDR controller (in Flash). */
    const unsigned orders[NUM_RESONATORS] = {1U, 3U, 5U};
    const float kr[NUM_RESONATORS] = {100.0f, 50.0f, 25.0f};
    const float damp[NUM_RESONATORS] = {0.5f, 0.5f, 0.5f};
    const float phase[NUM_RESONATORS] = {0.0f, 0.1f, 0.2f};

    pidr_resonator_config_t res_cfg[NUM_RESONATORS];
    pidr_err_t err = pidr_make_harmonics(
        res_cfg, NUM_RESONATORS, 60.0f, orders, kr, damp, phase, NULL);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_make_harmonics failed: %d", (int)err);
        return;
    }

    const pidr_config_t pidr_cfg = {
        .sample_rate_hz = 20000.0f,
        .kp = 1.0f,
        .ki = 20.0f,
        .kd = 0.001f,
        .derivative_filter_tau_s = 0.001f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.01f,
        .maximum_dt_s = 0.0f,
        .aw_weight_i = 0.0f,
        .resonators = res_cfg,
        .resonator_count = NUM_RESONATORS,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    const pidr_model_storage_t m_storage = {
        .coeffs = s_coeffs,
        .capacity = NUM_RESONATORS,
    };
    const pidr_instance_storage_t i_storage = {
        .states = s_states,
        .state_capacity = NUM_RESONATORS,
        .diag_resonator_outputs = s_diag_outputs,
        .diag_capacity = NUM_RESONATORS,
    };

    err = pidr_prepare(&s_pidr_model, &pidr_cfg, &m_storage);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_prepare (PIDR) failed: %d", (int)err);
        return;
    }

    err = pidr_init(&s_pidr_ctrl, &s_pidr_model, &i_storage, &s_workspace);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_init (PIDR) failed: %d", (int)err);
        return;
    }

    /* 2. Run fixed-dt critical path (no logging inside the loop). */
    float u_out = 0.0f;
    for (unsigned k = 0U; k < 64U; ++k) {
        err = pidr_update(&s_pidr_ctrl, 1.0f, 0.25f, &u_out);
        if (err != PIDR_OK) {
            ESP_LOGE(TAG, "pidr_update failed: %d", (int)err);
            return;
        }
        if ((k & 1U) == 0U) {
            err = pidr_apply_tracking(&s_pidr_ctrl, u_out * 0.9f);
        } else {
            uint32_t sid = pidr_get_sample_id(&s_pidr_ctrl);
            err = pidr_apply_tracking_for_sample(&s_pidr_ctrl, sid, u_out * 0.9f);
        }
        if (err != PIDR_OK) {
            ESP_LOGE(TAG, "tracking failed: %d", (int)err);
            return;
        }
    }

    /*
     * 3. Exercise variable-dt pure PID (note: exponential AW in variable-dt
     *    mode may invoke libm expm1f(), which can reside in Flash).
     */
    const pidr_config_t var_cfg = {
        .sample_rate_hz = 0.0f,
        .kp = 1.0f,
        .ki = 10.0f,
        .kd = 0.0f,
        .derivative_filter_tau_s = 0.0f,
        .output_min = -5.0f,
        .output_max = 5.0f,
        .anti_windup_tracking_time_s = 0.05f,
        .maximum_dt_s = 0.1f,
        .aw_weight_i = 1.0f,
        .resonators = NULL,
        .resonator_count = 0U,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_VARIABLE,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    float u_var = 0.0f;
    if (pidr_prepare(&s_var_model, &var_cfg, NULL) == PIDR_OK &&
        pidr_init(&s_var_ctrl, &s_var_model, NULL, NULL) == PIDR_OK) {
        (void)pidr_update_variable_dt(&s_var_ctrl, 10.0f, 0.0f, 0.002f, &u_var);
    }

    ESP_LOGI(TAG, "IRAM relocation demo done: u_pidr=%.4f u_var=%.4f (IN_IRAM=%d)",
             (double)u_out, (double)u_var,
#ifdef CONFIG_EMBEDDED_PIDR_IN_IRAM
             1
#else
             0
#endif
    );
}
