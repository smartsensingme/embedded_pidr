/*
 * Phase 5 Regression Suite: Unified embedded_pidr vs Composed
 * esp_pid (6f0e509) + esp_pr (9203077) + esp_anti_windup (ba7b730)
 * with anti-windup disabled (Tt = 0) and single common Kp = Kp_PID + Kp_PR.
 */

#include "embedded_pidr.h"
#include "esp_anti_windup.h"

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

static uint32_t ulp_diff(float a, float b) {
    if (a == b) return 0U;
    uint32_t ua = 0U, ub = 0U;
    memcpy(&ua, &a, sizeof(ua));
    memcpy(&ub, &b, sizeof(ub));
    const int32_t ia = (ua & 0x80000000U) ? (int32_t)(0x80000000U - ua) : (int32_t)ua;
    const int32_t ib = (ub & 0x80000000U) ? (int32_t)(0x80000000U - ub) : (int32_t)ub;
    const int64_t d = (int64_t)ia - (int64_t)ib;
    return (uint32_t)(d < 0 ? -d : d);
}

static int run_regression_case(const char *label,
                               bool with_phase,
                               bool deriv_on_meas,
                               float limit_val) {
    const float fs = 10000.0f;
    const float dt = 1.0f / fs;
    const float kp_pid = 0.7f;
    const float kp_pr = 1.3f;
    const float kp_unified = kp_pid + kp_pr; /* single common Kp = 2.0 */

    /* 1. Composed reference: esp_pid + esp_pr + esp_anti_windup (Tt = 0) */
    esp_pid_t ref_pid;
    const esp_pid_config_t e_pid_cfg = {
        .kp = kp_pid, .ki = 15.0f, .kd = 0.005f,
        .output_min = -limit_val, .output_max = limit_val,
        .derivative_filter_tau_s = 0.005f,
        .anti_windup_tracking_time_s = 0.0f,
        .derivative_source = deriv_on_meas ? ESP_PID_DERIVATIVE_ON_MEASUREMENT
                                           : ESP_PID_DERIVATIVE_ON_ERROR,
        .tracking_mode = ESP_PID_TRACKING_EXTERNAL,
    };
    CHECK(esp_pid_init(&ref_pid, &e_pid_cfg) == ESP_OK);

    const esp_pr_resonator_config_t e_res[2] = {
        {.frequency_hz = 60.0f, .kr = 50.0f, .damping_hz = 2.0f,
         .phase_lead_rad = with_phase ? 0.3f : 0.0f},
        {.frequency_hz = 180.0f, .kr = 20.0f, .damping_hz = 3.0f,
         .phase_lead_rad = with_phase ? -0.2f : 0.0f},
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
        {.kind = ESP_ANTI_WINDUP_PID, .controller.pid = &ref_pid, .weight = 1.0f},
        {.kind = ESP_ANTI_WINDUP_PR, .controller.pr = &ref_pr, .weight = 1.0f},
    };
    const esp_anti_windup_config_t e_aw_cfg = {
        .minimum = -limit_val, .maximum = limit_val,
        .dt_s = dt, .tracking_time_s = 0.0f, /* AW disabled for Phase 5 */
        .participants = parts, .count = 2U,
    };
    esp_anti_windup_t ref_group;
    CHECK(esp_anti_windup_init(&ref_group, &e_aw_cfg) == ESP_OK);

    /* 2. Unified embedded_pidr */
    const pidr_resonator_config_t p_res[2] = {
        {.frequency_hz = 60.0f, .kr = 50.0f, .damping_hz = 2.0f,
         .phase_lead_rad = with_phase ? 0.3f : 0.0f},
        {.frequency_hz = 180.0f, .kr = 20.0f, .damping_hz = 3.0f,
         .phase_lead_rad = with_phase ? -0.2f : 0.0f},
    };
    pidr_resonator_coeff_t p_coeffs[2];
    pidr_resonator_state_t p_states[2], ws_states[2];
    float p_diag[2], ws_out[2];
    const pidr_model_storage_t ms = {p_coeffs, 2U};
    const pidr_instance_storage_t is = {p_states, 2U, p_diag, 2U};
    pidr_workspace_t ws = {ws_states, ws_out, 2U};
    const pidr_config_t p_cfg = {
        .sample_rate_hz = fs,
        .kp = kp_unified, .ki = 15.0f, .kd = 0.005f,
        .derivative_filter_tau_s = 0.005f,
        .output_min = -limit_val, .output_max = limit_val,
        .anti_windup_tracking_time_s = 0.0f,
        .resonators = p_res, .resonator_count = 2U,
        .derivative_source = deriv_on_meas ? PIDR_DERIVATIVE_ON_MEASUREMENT
                                           : PIDR_DERIVATIVE_ON_ERROR,
    };
    pidr_model_t p_model;
    pidr_controller_t p_ctrl;
    CHECK(pidr_prepare(&p_model, &p_cfg, &ms) == PIDR_OK);
    CHECK(pidr_init(&p_ctrl, &p_model, &is, &ws) == PIDR_OK);

    /* Resonator coefficients (k1, k2, ke, g, cp, cq) must be 0 ULP */
    for (size_t i = 0U; i < 2U; ++i) {
        CHECK(ulp_diff(p_coeffs[i].k1, ref_pr_model.branches[i].k1) == 0U);
        CHECK(ulp_diff(p_coeffs[i].k2, ref_pr_model.branches[i].k2) == 0U);
        CHECK(ulp_diff(p_coeffs[i].ke, ref_pr_model.branches[i].ke) == 0U);
        CHECK(ulp_diff(p_coeffs[i].g, ref_pr_model.branches[i].g) == 0U);
        CHECK(ulp_diff(p_coeffs[i].cp, ref_pr_model.branches[i].cp) == 0U);
        CHECK(ulp_diff(p_coeffs[i].cq, ref_pr_model.branches[i].cq) == 0U);
    }

    uint32_t max_res_state_ulp = 0U;
    double max_req_diff = 0.0;
    double max_app_diff = 0.0;

    for (int k = 0; k < 1500; ++k) {
        const float r_in = 0.3f + 0.5f * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs);
        const float y_in = 0.1f * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);

        esp_anti_windup_result_t ref_res;
        float u_pidr = 0.0f;
        CHECK(esp_anti_windup_update(&ref_group, r_in, y_in, &ref_res) == ESP_OK);
        CHECK(pidr_update(&p_ctrl, r_in, y_in, &u_pidr) == PIDR_OK);

        for (size_t i = 0U; i < 2U; ++i) {
            const uint32_t up = ulp_diff(p_states[i].p, ref_pr.branches[i].p);
            const uint32_t uq = ulp_diff(p_states[i].q, ref_pr.branches[i].q);
            const uint32_t uc = ulp_diff(p_diag[i], ref_pr.diagnostics.resonant_output[i]);
            if (up > max_res_state_ulp) max_res_state_ulp = up;
            if (uq > max_res_state_ulp) max_res_state_ulp = uq;
            if (uc > max_res_state_ulp) max_res_state_ulp = uc;
        }
        const double rd = fabs((double)p_ctrl.diagnostics.unsaturated_output -
                               (double)ref_res.requested);
        const double ad = fabs((double)u_pidr - (double)ref_res.applied);
        if (rd > max_req_diff) max_req_diff = rd;
        if (ad > max_app_diff) max_app_diff = ad;
    }

    CHECK(max_res_state_ulp == 0U);
    CHECK(max_req_diff < 5e-4);
    CHECK(max_app_diff < 5e-4);
    printf("[test_phase5_pidr_regression] %-22s | res_states=%u ULP | max_req=%.2e | max_app=%.2e\n",
           label, max_res_state_ulp, max_req_diff, max_app_diff);
    return 0;
}

int main(void) {
    if (run_regression_case("unsat_nophase_dErr",  false, false, 1e6f) != 0) return 1;
    if (run_regression_case("unsat_phase_dMeas",   true,  true,  1e6f) != 0) return 1;
    if (run_regression_case("sat_nophase_dErr",    false, false, 15.0f) != 0) return 1;
    if (run_regression_case("sat_phase_dMeas",     true,  true,  15.0f) != 0) return 1;
    printf("[test_phase5_pidr_regression] PASS (%d checks)\n", g_checks);
    return 0;
}
