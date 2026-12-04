/*
 * Phase 6B Regression Suite: Centralized Internal Anti-Windup
 *
 * Compares embedded_pidr against:
 *   1. esp_pr (9203077) with internal anti-windup active (phase=0 and phase=1)
 *   2. esp_pid (6f0e509) with internal anti-windup active:
 *      - PIDR_AW_EULER_LEGACY (fixed and variable dt, including same-sample recomposition)
 *      - PIDR_AW_EXPONENTIAL (quantified difference vs Euler)
 *   3. Composed esp_pid + esp_pr + esp_anti_windup (ba7b730) with AW active:
 *      - Equal 1:1 weights (AUTO hierarchical) and unequal 1:3 weights (EXPLICIT)
 *      - With and without phase compensation
 *   4. Independent double-precision unified reference (ref_pidr_double_t)
 */

#include "embedded_pidr.h"
#include "esp_anti_windup.h"
#include "esp_pid.h"
#include "esp_pr.h"
#include "ref_models.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            return 1;                                                          \
        }                                                                      \
        ++g_checks;                                                            \
    } while (0)

static uint32_t ulp_diff(float a, float b)
{
    if (a == b) {
        return 0U;
    }
    uint32_t ua = 0U;
    uint32_t ub = 0U;
    memcpy(&ua, &a, sizeof(ua));
    memcpy(&ub, &b, sizeof(ub));
    const int32_t ia = (ua & 0x80000000U) ? (int32_t)(0x80000000U - ua) : (int32_t)ua;
    const int32_t ib = (ub & 0x80000000U) ? (int32_t)(0x80000000U - ub) : (int32_t)ub;
    const int64_t d = (int64_t)ia - (int64_t)ib;
    return (uint32_t)(d < 0 ? -d : d);
}

/* 1. Strict regression vs esp_pr (9203077) with AW active */
static int run_pr_aw_regression(const char *label, bool with_phase)
{
    const float fs = 10000.0f;
    const float tt = 0.004f;
    const float limit_val = 4.0f;

    const esp_pr_resonator_config_t e_res[3] = {
        { .frequency_hz = 60.0f,  .kr = 60.0f, .damping_hz = 1.0f,
          .phase_lead_rad = with_phase ? 0.35f : 0.0f },
        { .frequency_hz = 180.0f, .kr = 30.0f, .damping_hz = 2.0f,
          .phase_lead_rad = with_phase ? -0.25f : 0.0f },
        { .frequency_hz = 300.0f, .kr = 10.0f, .damping_hz = 3.0f,
          .phase_lead_rad = with_phase ? 0.15f : 0.0f },
    };
    const esp_pr_config_t e_cfg = {
        .sample_rate_hz = fs,
        .kp = 1.2f,
        .output_min = -limit_val,
        .output_max = limit_val,
        .anti_windup_tracking_time_s = tt,
        .resonators = e_res,
        .resonator_count = 3U,
        .tracking_mode = ESP_PR_TRACKING_INTERNAL,
    };
    esp_pr_model_t e_model;
    esp_pr_t e_ctrl;
    CHECK(esp_pr_prepare(&e_model, &e_cfg) == ESP_OK);
    CHECK(esp_pr_init(&e_ctrl, &e_model) == ESP_OK);

    const pidr_resonator_config_t p_res[3] = {
        { .frequency_hz = 60.0f,  .kr = 60.0f, .damping_hz = 1.0f,
          .phase_lead_rad = with_phase ? 0.35f : 0.0f, .aw_weight = 0.0f },
        { .frequency_hz = 180.0f, .kr = 30.0f, .damping_hz = 2.0f,
          .phase_lead_rad = with_phase ? -0.25f : 0.0f, .aw_weight = 0.0f },
        { .frequency_hz = 300.0f, .kr = 10.0f, .damping_hz = 3.0f,
          .phase_lead_rad = with_phase ? 0.15f : 0.0f, .aw_weight = 0.0f },
    };
    pidr_resonator_coeff_t p_coeffs[3];
    pidr_resonator_state_t p_states[3], ws_states[3];
    float p_diag[3], ws_out[3];
    const pidr_model_storage_t ms = { p_coeffs, 3U };
    const pidr_instance_storage_t is = { p_states, 3U, p_diag, 3U };
    pidr_workspace_t ws = { ws_states, ws_out, 3U };
    const pidr_config_t p_cfg = {
        .sample_rate_hz = fs,
        .kp = 1.2f,
        .ki = 0.0f,
        .kd = 0.0f,
        .output_min = -limit_val,
        .output_max = limit_val,
        .anti_windup_tracking_time_s = tt,
        .resonators = p_res,
        .resonator_count = 3U,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };
    pidr_model_t p_model;
    pidr_controller_t p_ctrl;
    CHECK(pidr_prepare(&p_model, &p_cfg, &ms) == PIDR_OK);
    CHECK(pidr_init(&p_ctrl, &p_model, &is, &ws) == PIDR_OK);

    /* Coefficients including track_p and track_q must be 0 ULP vs esp_pr */
    CHECK(ulp_diff(p_model.aw_alpha, e_model.correction_alpha) == 0U);
    for (size_t i = 0U; i < 3U; ++i) {
        CHECK(ulp_diff(p_coeffs[i].k1, e_model.branches[i].k1) == 0U);
        CHECK(ulp_diff(p_coeffs[i].k2, e_model.branches[i].k2) == 0U);
        CHECK(ulp_diff(p_coeffs[i].ke, e_model.branches[i].ke) == 0U);
        CHECK(ulp_diff(p_coeffs[i].g, e_model.branches[i].g) == 0U);
        CHECK(ulp_diff(p_coeffs[i].cp, e_model.branches[i].cp) == 0U);
        CHECK(ulp_diff(p_coeffs[i].cq, e_model.branches[i].cq) == 0U);
        CHECK(ulp_diff(p_coeffs[i].track_p, e_model.branches[i].track_p) == 0U);
        CHECK(ulp_diff(p_coeffs[i].track_q, e_model.branches[i].track_q) == 0U);
    }

    uint32_t max_state_ulp = 0U;
    uint32_t max_out_ulp = 0U;
    double max_state_diff = 0.0;
    double max_out_diff = 0.0;
    int sat_steps = 0;

    for (int k = 0; k < 1500; ++k) {
        const float r_in = 3.0f * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs)
                         + 1.5f * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);
        const float y_in = 0.2f * sinf(2.0f * 3.14159265f * 300.0f * (float)k / fs);

        float u_e = 0.0f;
        float u_p = 0.0f;
        CHECK(esp_pr_update(&e_ctrl, r_in, y_in, &u_e) == ESP_OK);
        CHECK(pidr_update(&p_ctrl, r_in, y_in, &u_p) == PIDR_OK);

        if (p_ctrl.diagnostics.saturated) {
            sat_steps++;
        }

        const uint32_t uo = ulp_diff(u_p, u_e);
        if (uo > max_out_ulp) max_out_ulp = uo;
        const double od = fabs((double)u_p - (double)u_e);
        if (od > max_out_diff) max_out_diff = od;

        for (size_t i = 0U; i < 3U; ++i) {
            const uint32_t up = ulp_diff(p_states[i].p, e_ctrl.branches[i].p);
            const uint32_t uq = ulp_diff(p_states[i].q, e_ctrl.branches[i].q);
            if (up > max_state_ulp) max_state_ulp = up;
            if (uq > max_state_ulp) max_state_ulp = uq;
            const double sd = fmax(fabs((double)p_states[i].p - (double)e_ctrl.branches[i].p),
                                   fabs((double)p_states[i].q - (double)e_ctrl.branches[i].q));
            if (sd > max_state_diff) max_state_diff = sd;
        }
    }

    CHECK(sat_steps > 200);
    /* Allow tiny float accumulation-order ULP diff in resonant sum; states and output must stay tight */
    CHECK(max_out_diff < 1e-5);
    CHECK(max_state_diff < 1e-5);
    printf("[test_phase6b_aw_regression] PR %-14s | sat=%4d | max_state=%.2e (%u ULP) | max_out=%.2e (%u ULP)\n",
           label, sat_steps, max_state_diff, max_state_ulp, max_out_diff, max_out_ulp);
    return 0;
}

/* 2. Strict regression vs esp_pid (6f0e509) in Euler legacy and Exponential modes */
static int run_pid_aw_regression(void)
{
    const float fs = 1000.0f;
    const float dt_fixed = 1.0f / fs;
    const float tt = 0.005f;

    /* 2a. PIDR_AW_EULER_LEGACY fixed-dt vs esp_pid */
    {
        const esp_pid_config_t e_cfg = {
            .kp = 2.0f, .ki = 120.0f, .kd = 0.002f,
            .output_min = -5.0f, .output_max = 8.0f,
            .derivative_filter_tau_s = 0.004f,
            .anti_windup_tracking_time_s = tt,
            .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
            .tracking_mode = ESP_PID_TRACKING_INTERNAL,
        };
        esp_pid_t e_pid;
        CHECK(esp_pid_init(&e_pid, &e_cfg) == ESP_OK);

        const pidr_config_t p_cfg = {
            .sample_rate_hz = fs,
            .kp = 2.0f, .ki = 120.0f, .kd = 0.002f,
            .derivative_filter_tau_s = 0.004f,
            .output_min = -5.0f, .output_max = 8.0f,
            .anti_windup_tracking_time_s = tt,
            .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
            .timing_mode = PIDR_TIMING_FIXED,
            .anti_windup_mode = PIDR_AW_EULER_LEGACY,
            .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
        };
        pidr_model_t p_model;
        pidr_controller_t p_ctrl;
        CHECK(pidr_prepare(&p_model, &p_cfg, NULL) == PIDR_OK);
        CHECK(pidr_init(&p_ctrl, &p_model, NULL, NULL) == PIDR_OK);

        double max_out_diff = 0.0;
        double max_int_diff = 0.0;
        int sat_steps = 0;

        for (int k = 0; k < 800; ++k) {
            const float r_in = (k % 200 < 100) ? 10.0f : -8.0f;
            const float y_in = 0.5f * sinf(0.05f * (float)k);
            float u_e = 0.0f, u_p = 0.0f;
            CHECK(esp_pid_update(&e_pid, r_in, y_in, dt_fixed, &u_e) == ESP_OK);
            CHECK(pidr_update(&p_ctrl, r_in, y_in, &u_p) == PIDR_OK);
            if (p_ctrl.diagnostics.saturated) sat_steps++;
            max_out_diff = fmax(max_out_diff, fabs((double)u_p - (double)u_e));
            max_int_diff = fmax(max_int_diff, fabs((double)p_ctrl.integral_state - (double)e_pid.state.integral_term));
        }
        CHECK(sat_steps > 100);
        CHECK(max_out_diff < 2e-5);
        CHECK(max_int_diff < 2e-5);
        printf("[test_phase6b_aw_regression] PID legacy_fixed  | sat=%4d | max_int=%.2e | max_out=%.2e\n",
               sat_steps, max_int_diff, max_out_diff);
    }

    /* 2b. PIDR_AW_EULER_LEGACY variable-dt (including dt > Tt) vs esp_pid */
    {
        const esp_pid_config_t e_cfg = {
            .kp = 1.5f, .ki = 80.0f, .kd = 0.0f,
            .output_min = -6.0f, .output_max = 6.0f,
            .anti_windup_tracking_time_s = 0.002f,
            .tracking_mode = ESP_PID_TRACKING_INTERNAL,
        };
        esp_pid_t e_pid;
        CHECK(esp_pid_init(&e_pid, &e_cfg) == ESP_OK);

        const pidr_config_t p_cfg = {
            .sample_rate_hz = 0.0f,
            .kp = 1.5f, .ki = 80.0f, .kd = 0.0f,
            .output_min = -6.0f, .output_max = 6.0f,
            .anti_windup_tracking_time_s = 0.002f,
            .timing_mode = PIDR_TIMING_VARIABLE,
            .anti_windup_mode = PIDR_AW_EULER_LEGACY,
            .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
        };
        pidr_model_t p_model;
        pidr_controller_t p_ctrl;
        CHECK(pidr_prepare(&p_model, &p_cfg, NULL) == PIDR_OK);
        CHECK(pidr_init(&p_ctrl, &p_model, NULL, NULL) == PIDR_OK);

        const float dts[4] = { 0.0005f, 0.001f, 0.0025f, 0.003f }; /* last two > Tt */
        uint32_t max_out_ulp = 0U;
        uint32_t max_int_ulp = 0U;
        for (int k = 0; k < 200; ++k) {
            const float dt = dts[k % 4];
            const float r_in = (k % 40 < 20) ? 7.0f : -7.0f;
            float u_e = 0.0f, u_p = 0.0f;
            CHECK(esp_pid_update(&e_pid, r_in, 0.0f, dt, &u_e) == ESP_OK);
            CHECK(pidr_update_variable_dt(&p_ctrl, r_in, 0.0f, dt, &u_p) == PIDR_OK);
            const uint32_t uo = ulp_diff(u_p, u_e);
            const uint32_t ui = ulp_diff(p_ctrl.integral_state, e_pid.state.integral_term);
            if (uo > max_out_ulp) max_out_ulp = uo;
            if (ui > max_int_ulp) max_int_ulp = ui;
        }
        CHECK(max_out_ulp <= 2U);
        CHECK(max_int_ulp <= 2U);
        printf("[test_phase6b_aw_regression] PID legacy_vardt  | max_int=%u ULP | max_out=%u ULP\n",
               max_int_ulp, max_out_ulp);
    }

    /* 2c. PIDR_AW_EXPONENTIAL (default) vs esp_pid: quantify expected law difference */
    {
        const esp_pid_config_t e_cfg = {
            .kp = 2.0f, .ki = 100.0f, .kd = 0.0f,
            .output_min = -10.0f, .output_max = 10.0f,
            .anti_windup_tracking_time_s = 0.01f, /* Ts/Tt = 0.1 -> Euler=0.1, Exp=0.09516 */
            .tracking_mode = ESP_PID_TRACKING_INTERNAL,
        };
        esp_pid_t e_pid;
        CHECK(esp_pid_init(&e_pid, &e_cfg) == ESP_OK);

        const pidr_config_t p_cfg = {
            .sample_rate_hz = fs,
            .kp = 2.0f, .ki = 100.0f, .kd = 0.0f,
            .output_min = -10.0f, .output_max = 10.0f,
            .anti_windup_tracking_time_s = 0.01f,
            .timing_mode = PIDR_TIMING_FIXED,
            .anti_windup_mode = PIDR_AW_EXPONENTIAL,
            .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
        };
        pidr_model_t p_model;
        pidr_controller_t p_ctrl;
        CHECK(pidr_prepare(&p_model, &p_cfg, NULL) == PIDR_OK);
        CHECK(pidr_init(&p_ctrl, &p_model, NULL, NULL) == PIDR_OK);

        double max_int_diff = 0.0;
        for (int k = 0; k < 200; ++k) {
            const float r_in = (k < 60) ? 10.0f : 1.0f;
            float u_e = 0.0f, u_p = 0.0f;
            CHECK(esp_pid_update(&e_pid, r_in, 0.0f, dt_fixed, &u_e) == ESP_OK);
            CHECK(pidr_update(&p_ctrl, r_in, 0.0f, &u_p) == PIDR_OK);
            max_int_diff = fmax(max_int_diff, fabs((double)p_ctrl.integral_state - (double)e_pid.state.integral_term));
        }
        /* Difference is non-zero (exponential vs Euler) but bounded and convergent */
        CHECK(max_int_diff > 1e-3 && max_int_diff < 1.0);
        printf("[test_phase6b_aw_regression] PID exp_vs_legacy | max_int_diff=%.4e (expected law delta)\n",
               max_int_diff);
    }
    return 0;
}

/* 3. Composed esp_pid + esp_pr + esp_anti_windup (ba7b730) AND ref_pidr_double_t with AW active */
static int run_composed_aw_regression(const char *label,
                                      bool with_phase,
                                      float w_pid,
                                      float w_pr,
                                      bool use_auto)
{
    const float fs = 10000.0f;
    const float dt = 1.0f / fs;
    const float tt = 0.005f;
    const float limit_val = 4.0f;
    const float kp_pid = 0.6f;
    const float kp_pr = 1.4f;
    const float kp_total = kp_pid + kp_pr;

    /* 3a. Composed reference */
    esp_pid_t ref_pid;
    const esp_pid_config_t e_pid_cfg = {
        .kp = kp_pid, .ki = 25.0f, .kd = 0.002f,
        .output_min = -limit_val, .output_max = limit_val,
        .derivative_filter_tau_s = 0.004f,
        .anti_windup_tracking_time_s = 0.0f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
        .tracking_mode = ESP_PID_TRACKING_EXTERNAL,
    };
    CHECK(esp_pid_init(&ref_pid, &e_pid_cfg) == ESP_OK);

    const esp_pr_resonator_config_t e_res[2] = {
        { .frequency_hz = 60.0f,  .kr = 60.0f, .damping_hz = 1.5f,
          .phase_lead_rad = with_phase ? 0.3f : 0.0f },
        { .frequency_hz = 180.0f, .kr = 20.0f, .damping_hz = 2.5f,
          .phase_lead_rad = with_phase ? -0.2f : 0.0f },
    };
    esp_pr_model_t ref_pr_model;
    esp_pr_t ref_pr;
    const esp_pr_config_t e_pr_cfg = {
        .sample_rate_hz = fs, .kp = kp_pr,
        .output_min = -limit_val, .output_max = limit_val,
        .resonators = e_res, .resonator_count = 2U,
        .tracking_mode = ESP_PR_TRACKING_EXTERNAL,
    };
    CHECK(esp_pr_prepare(&ref_pr_model, &e_pr_cfg) == ESP_OK);
    CHECK(esp_pr_init(&ref_pr, &ref_pr_model) == ESP_OK);

    const esp_anti_windup_participant_t parts[2] = {
        { .kind = ESP_ANTI_WINDUP_PID, .controller.pid = &ref_pid, .weight = w_pid },
        { .kind = ESP_ANTI_WINDUP_PR,  .controller.pr = &ref_pr,   .weight = w_pr },
    };
    const esp_anti_windup_config_t e_aw_cfg = {
        .minimum = -limit_val, .maximum = limit_val,
        .dt_s = dt, .tracking_time_s = tt,
        .participants = parts, .count = 2U,
    };
    esp_anti_windup_t ref_group;
    CHECK(esp_anti_windup_init(&ref_group, &e_aw_cfg) == ESP_OK);

    /* 3b. Unified embedded_pidr */
    const float kr0 = 60.0f, kr1 = 20.0f;
    const pidr_resonator_config_t p_res[2] = {
        { .frequency_hz = 60.0f,  .kr = kr0, .damping_hz = 1.5f,
          .phase_lead_rad = with_phase ? 0.3f : 0.0f,
          .aw_weight = use_auto ? 0.0f : (w_pr * (kr0 / (kr0 + kr1))) },
        { .frequency_hz = 180.0f, .kr = kr1, .damping_hz = 2.5f,
          .phase_lead_rad = with_phase ? -0.2f : 0.0f,
          .aw_weight = use_auto ? 0.0f : (w_pr * (kr1 / (kr0 + kr1))) },
    };
    pidr_resonator_coeff_t p_coeffs[2];
    pidr_resonator_state_t p_states[2], ws_states[2];
    float p_diag[2], ws_out[2];
    const pidr_model_storage_t ms = { p_coeffs, 2U };
    const pidr_instance_storage_t is = { p_states, 2U, p_diag, 2U };
    pidr_workspace_t ws = { ws_states, ws_out, 2U };
    const pidr_config_t p_cfg = {
        .sample_rate_hz = fs,
        .kp = kp_total, .ki = 25.0f, .kd = 0.002f,
        .derivative_filter_tau_s = 0.004f,
        .output_min = -limit_val, .output_max = limit_val,
        .anti_windup_tracking_time_s = tt,
        .aw_weight_i = use_auto ? 0.0f : w_pid,
        .resonators = p_res, .resonator_count = 2U,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = use_auto ? PIDR_AW_WEIGHTS_AUTO : PIDR_AW_WEIGHTS_EXPLICIT,
    };
    pidr_model_t p_model;
    pidr_controller_t p_ctrl;
    CHECK(pidr_prepare(&p_model, &p_cfg, &ms) == PIDR_OK);
    CHECK(pidr_init(&p_ctrl, &p_model, &is, &ws) == PIDR_OK);

    /* 3c. Independent double-precision reference */
    ref_pidr_config_t d_cfg;
    memset(&d_cfg, 0, sizeof(d_cfg));
    d_cfg.sample_rate_hz = (double)fs;
    d_cfg.kp = (double)kp_total;
    d_cfg.ki = 25.0;
    d_cfg.kd = 0.002;
    d_cfg.derivative_filter_tau_s = 0.004;
    d_cfg.derivative_on_measurement = false;
    d_cfg.output_min = -(double)limit_val;
    d_cfg.output_max = (double)limit_val;
    d_cfg.tracking_time_s = (double)tt;
    d_cfg.weight_i = (double)w_pid;
    d_cfg.resonator_count = 2U;
    d_cfg.resonators[0].frequency_hz = 60.0;
    d_cfg.resonators[0].kr = 60.0;
    d_cfg.resonators[0].damping_hz = 1.5;
    d_cfg.resonators[0].phase_lead_rad = with_phase ? 0.3 : 0.0;
    d_cfg.weight_r[0] = (double)w_pr * (60.0 / 80.0);
    d_cfg.resonators[1].frequency_hz = 180.0;
    d_cfg.resonators[1].kr = 20.0;
    d_cfg.resonators[1].damping_hz = 2.5;
    d_cfg.resonators[1].phase_lead_rad = with_phase ? -0.2 : 0.0;
    d_cfg.weight_r[1] = (double)w_pr * (20.0 / 80.0);

    ref_pidr_double_t d_ref;
    CHECK(ref_pidr_init(&d_ref, &d_cfg));

    double max_composed_out = 0.0;
    double max_composed_res = 0.0;
    double max_composed_int = 0.0;
    double max_double_out = 0.0;
    int sat_steps = 0;

    for (int k = 0; k < 1500; ++k) {
        const float r_in = 1.5f + 2.5f * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs);
        const float y_in = 0.3f * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);

        esp_anti_windup_result_t e_res_out;
        float u_p = 0.0f;
        double u_d = 0.0;
        CHECK(esp_anti_windup_update(&ref_group, r_in, y_in, &e_res_out) == ESP_OK);
        CHECK(pidr_update(&p_ctrl, r_in, y_in, &u_p) == PIDR_OK);
        u_d = ref_pidr_step(&d_ref, (double)r_in, (double)y_in);

        if (p_ctrl.diagnostics.saturated) {
            sat_steps++;
        }

        max_composed_out = fmax(max_composed_out, fabs((double)u_p - (double)e_res_out.applied));
        max_composed_int = fmax(max_composed_int, fabs((double)p_ctrl.integral_state - (double)ref_pid.state.integral_term));
        for (size_t i = 0U; i < 2U; ++i) {
            max_composed_res = fmax(max_composed_res,
                                    fabs((double)p_states[i].p - (double)ref_pr.branches[i].p));
            max_composed_res = fmax(max_composed_res,
                                    fabs((double)p_states[i].q - (double)ref_pr.branches[i].q));
        }
        max_double_out = fmax(max_double_out, fabs((double)u_p - u_d));
    }

    CHECK(sat_steps > 200);
    CHECK(max_composed_out < 5e-4);
    CHECK(max_composed_int < 5e-4);
    CHECK(max_composed_res < 5e-4);
    CHECK(max_double_out < 5e-4);
    printf("[test_phase6b_aw_regression] %-18s | sat=%4d | vs_comp(out=%.2e,I=%.2e,R=%.2e) | vs_dbl=%.2e\n",
           label, sat_steps, max_composed_out, max_composed_int, max_composed_res, max_double_out);
    return 0;
}

int main(void)
{
    printf("=== Phase 6B Regression Suite: Centralized Internal Anti-Windup ===\n");
    if (run_pr_aw_regression("no_phase", false) != 0) return 1;
    if (run_pr_aw_regression("phase", true) != 0) return 1;
    if (run_pid_aw_regression() != 0) return 1;
    if (run_composed_aw_regression("comp_1:1_no_ph", false, 1.0f, 1.0f, true) != 0) return 1;
    if (run_composed_aw_regression("comp_1:1_phase", true,  1.0f, 1.0f, true) != 0) return 1;
    if (run_composed_aw_regression("comp_1:3_no_ph", false, 1.0f, 3.0f, false) != 0) return 1;
    if (run_composed_aw_regression("comp_1:3_phase", true,  1.0f, 3.0f, false) != 0) return 1;

    printf("PASS: test_phase6b_aw_regression (%d checks)\n", g_checks);
    return 0;
}
