/**
 * @file app_main.c
 * @brief Minimal ESP-IDF fixed-interval PID example using embedded_pidr.
 *
 * Demonstrates:
 * - Pure PID (resonator_count == 0): zero resonator buffers or workspace needed.
 * - Fixed sample rate with centralized exponential internal anti-windup.
 * - Strict error-code checking and zero logging inside the control loop.
 * - Reports actual 32-bit sizeof() of the core structures at startup.
 */

#include <stddef.h>
#include <stdint.h>

#include "embedded_pidr.h"
#include "esp_log.h"

static const char *TAG = "pidr_pid_basic";

static pidr_model_t s_model;
static pidr_controller_t s_ctrl;

void app_main(void)
{
    ESP_LOGI(TAG, "32-bit struct sizes (bytes): model=%u controller=%u workspace=%u "
                  "diag=%u coeff=%u state=%u",
             (unsigned)sizeof(pidr_model_t),
             (unsigned)sizeof(pidr_controller_t),
             (unsigned)sizeof(pidr_workspace_t),
             (unsigned)sizeof(pidr_diagnostics_t),
             (unsigned)sizeof(pidr_resonator_coeff_t),
             (unsigned)sizeof(pidr_resonator_state_t));

    const pidr_config_t cfg = {
        .sample_rate_hz = 1000.0f,
        .kp = 1.5f,
        .ki = 25.0f,
        .kd = 0.02f,
        .derivative_filter_tau_s = 0.005f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.05f,
        .maximum_dt_s = 0.0f,
        .aw_weight_i = 1.0f,
        .resonators = NULL,
        .resonator_count = 0U,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    /* Pure PID requires NULL storage and NULL workspace. */
    pidr_err_t err = pidr_prepare(&s_model, &cfg, NULL);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_prepare failed: %d", (int)err);
        return;
    }

    err = pidr_init(&s_ctrl, &s_model, NULL, NULL);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_init failed: %d", (int)err);
        return;
    }

    /* Simple first-order plant simulation (no logging inside the loop). */
    float plant_y = 0.0f;
    float last_u = 0.0f;
    const float ref = 1.0f;
    const float dt = 1.0f / cfg.sample_rate_hz;
    const float plant_tau = 0.1f;

    for (unsigned k = 0U; k < 500U; ++k) {
        err = pidr_update(&s_ctrl, ref, plant_y, &last_u);
        if (err != PIDR_OK) {
            ESP_LOGE(TAG, "pidr_update failed at k=%u: %d", k, (int)err);
            return;
        }
        plant_y += (dt / plant_tau) * (last_u - plant_y);
    }

    pidr_diagnostics_t diag;
    err = pidr_get_diagnostics(&s_ctrl, &diag, NULL, 0U);
    if (err == PIDR_OK) {
        ESP_LOGI(TAG, "Done (500 steps): y=%.4f u=%.4f P=%.4f I=%.4f D=%.4f sat=%d",
                 (double)plant_y, (double)last_u,
                 (double)diag.proportional, (double)diag.integral,
                 (double)diag.derivative, (int)diag.saturated);
    }
}
