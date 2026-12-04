/**
 * @file app_main.c
 * @brief ESP-IDF multi-resonant PIDR example (60/180/300 Hz) with phase lead,
 *        internal anti-windup, optional external actuator tracking, and static
 *        application-allocated buffers.
 */

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "embedded_pidr.h"
#include "esp_log.h"

static const char *TAG = "pidr_multires";

#define NUM_HARMONICS 3U

/* Static application-owned storage (zero dynamic allocation). */
static pidr_model_t s_model;
static pidr_controller_t s_ctrl;
PIDR_DECLARE_RESONATOR_BUFFERS(s_res, NUM_HARMONICS);

extern pidr_err_t pidr_cpp_smoke_check(float *out_u);

static float apply_actuator_slew_limit(float u_cmd, float u_prev, float max_step)
{
    float delta = u_cmd - u_prev;
    if (delta > max_step) {
        return u_prev + max_step;
    }
    if (delta < -max_step) {
        return u_prev - max_step;
    }
    return u_cmd;
}

void app_main(void)
{
    const float fs_hz = 10000.0f;
    const unsigned orders[NUM_HARMONICS] = {1U, 3U, 5U};
    const float kr[NUM_HARMONICS] = {80.0f, 40.0f, 20.0f};
    const float damping_hz[NUM_HARMONICS] = {0.5f, 0.5f, 0.5f};
    const float phase_lead_rad[NUM_HARMONICS] = {0.05f, 0.15f, 0.25f};

    pidr_resonator_config_t res_cfg[NUM_HARMONICS];
    pidr_err_t err = pidr_make_harmonics(
        res_cfg, NUM_HARMONICS, 60.0f,
        orders, kr, damping_hz, phase_lead_rad, NULL);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_make_harmonics failed: %d", (int)err);
        return;
    }

    const pidr_config_t cfg = {
        .sample_rate_hz = fs_hz,
        .kp = 0.8f,
        .ki = 15.0f,
        .kd = 0.0f,
        .derivative_filter_tau_s = 0.0f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.02f,
        .maximum_dt_s = 0.0f,
        .aw_weight_i = 0.0f, /* AUTO hierarchical policy: w_I=0.5, sum(w_R)=0.5 */
        .resonators = res_cfg,
        .resonator_count = NUM_HARMONICS,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    err = pidr_prepare(&s_model, &cfg, &s_res_model_storage);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_prepare failed: %d", (int)err);
        return;
    }

    err = pidr_init(&s_ctrl, &s_model, &s_res_instance_storage, &s_res_workspace);
    if (err != PIDR_OK) {
        ESP_LOGE(TAG, "pidr_init failed: %d", (int)err);
        return;
    }

    /* Closed-loop simulation with slew-limited actuator (no logging in loop). */
    const float two_pi_f0_dt = (2.0f * 3.14159265358979323846f * 60.0f) / fs_hz;
    float plant_y = 0.0f;
    float u_actual = 0.0f;
    float u_cmd = 0.0f;

    for (unsigned k = 0U; k < 200U; ++k) {
        float ref = sinf(two_pi_f0_dt * (float)k);
        err = pidr_update(&s_ctrl, ref, plant_y, &u_cmd);
        if (err != PIDR_OK) {
            ESP_LOGE(TAG, "pidr_update failed at k=%u: %d", k, (int)err);
            return;
        }

        u_actual = apply_actuator_slew_limit(u_cmd, u_actual, 0.5f);

        /* Optional external tracking using explicit sample_id guard. */
        uint32_t sid = pidr_get_sample_id(&s_ctrl);
        err = pidr_apply_tracking_for_sample(&s_ctrl, sid, u_actual);
        if (err != PIDR_OK) {
            ESP_LOGE(TAG, "pidr_apply_tracking_for_sample failed: %d", (int)err);
            return;
        }

        plant_y += 0.02f * (u_actual - plant_y);
    }

    float res_out[NUM_HARMONICS] = {0.0f};
    pidr_diagnostics_t diag;
    err = pidr_get_diagnostics(&s_ctrl, &diag, res_out, NUM_HARMONICS);
    if (err == PIDR_OK) {
        ESP_LOGI(TAG, "PIDR done: u_cmd=%.4f u_act=%.4f R=[%.4f, %.4f, %.4f] ext_trk=%d",
                 (double)u_cmd, (double)u_actual,
                 (double)res_out[0], (double)res_out[1], (double)res_out[2],
                 (int)diag.external_tracking_applied);
    }

    float cpp_u = 0.0f;
    err = pidr_cpp_smoke_check(&cpp_u);
    ESP_LOGI(TAG, "C++ smoke check: err=%d u=%.4f", (int)err, (double)cpp_u);
}
