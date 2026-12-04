#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "embedded_pidr.h"

static int g_failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);  \
            g_failures++;                                                      \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                      \
    do {                                                                       \
        double _a = (double)(actual);                                          \
        double _e = (double)(expected);                                        \
        double _d = fabs(_a - _e);                                             \
        if (!isfinite(_a) || _d > (double)(tol)) {                             \
            fprintf(stderr,                                                    \
                    "FAIL [%s:%d]: %s=%.9g expected=%.9g diff=%.3e tol=%.3e\n",\
                    __FILE__, __LINE__, #actual, _a, _e, _d, (double)(tol));   \
            g_failures++;                                                      \
        }                                                                      \
    } while (0)

static pidr_config_t make_base_pid_cfg(void)
{
    pidr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = 1000.0f;
    cfg.kp = 2.0f;
    cfg.ki = 100.0f;
    cfg.kd = 0.0f;
    cfg.derivative_filter_tau_s = 0.0f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.01f;
    cfg.maximum_dt_s = 0.0f;
    cfg.aw_weight_i = 0.0f;
    cfg.resonators = NULL;
    cfg.resonator_count = 0U;
    cfg.derivative_source = PIDR_DERIVATIVE_ON_ERROR;
    cfg.timing_mode = PIDR_TIMING_FIXED;
    cfg.anti_windup_mode = PIDR_AW_EXPONENTIAL;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;
    return cfg;
}

/* 1. Pure PID exponential AW (fixed & variable dt, pos/neg/asym saturation, fast-path) */
static void test_pid_exponential_aw(void)
{
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.output_min = -6.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.01f; /* Ts/Tt = 0.1 */

    pidr_model_t model;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.aw_enabled == true);
    CHECK_NEAR(model.aw_weight_i, 1.0f, 1e-7f);
    double expected_alpha = -expm1(-0.001 / 0.01);
    CHECK_NEAR(model.aw_alpha, (float)expected_alpha, 1e-7f);

    pidr_controller_t ctrl;
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    /* Unsaturated fast-path: correction == 0.0f */
    float out = 0.0f;
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    CHECK_NEAR(out, 2.1f, 1e-6f);
    CHECK(ctrl.diagnostics.saturated == false);
    CHECK(ctrl.diagnostics.saturation_error == 0.0f);
    CHECK(ctrl.diagnostics.aw_correction == 0.0f);
    CHECK_NEAR(ctrl.integral_state, 0.1f, 1e-6f);

    /* Positive saturation: error = 10 -> P = 20, I_pre = 0.1 + 1.0 = 1.1, u_unsat = 21.1 -> u_sat = 10 */
    CHECK(pidr_update(&ctrl, 10.0f, 0.0f, &out) == PIDR_OK);
    CHECK_NEAR(out, 10.0f, 1e-6f);
    CHECK(ctrl.diagnostics.saturated == true);
    float expected_sat_err = 10.0f - 21.1f; /* -11.1 */
    float expected_corr = model.aw_alpha * expected_sat_err;
    CHECK_NEAR(ctrl.diagnostics.saturation_error, expected_sat_err, 1e-5f);
    CHECK_NEAR(ctrl.diagnostics.aw_correction, expected_corr, 1e-5f);
    /* Post-sample: diagnostics.integral reflects pre-AW or post-AW? In embedded_pidr,
     * integral_state is updated post-sample and diagnostics.integral records the integral
     * term used for that sample's output (u_unsat = P + I + D). Verify both! */
    CHECK_NEAR(ctrl.diagnostics.integral, 1.1f, 1e-5f);
    CHECK_NEAR(ctrl.integral_state, 1.1f + expected_corr, 1e-5f);

    /* Negative asymmetric saturation */
    CHECK(pidr_reset(&ctrl) == PIDR_OK);
    CHECK(pidr_update(&ctrl, -10.0f, 0.0f, &out) == PIDR_OK);
    CHECK_NEAR(out, -6.0f, 1e-6f);
    CHECK(ctrl.diagnostics.saturated == true);
    float neg_unsat = -20.0f - 1.0f; /* -21.0 */
    float neg_sat_err = -6.0f - neg_unsat; /* +15.0 */
    float neg_corr = model.aw_alpha * neg_sat_err;
    CHECK_NEAR(ctrl.diagnostics.aw_correction, neg_corr, 1e-5f);
    CHECK_NEAR(ctrl.integral_state, -1.0f + neg_corr, 1e-5f);

    /* Variable-dt exponential mode */
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    cfg.maximum_dt_s = 0.05f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.aw_enabled == true);
    CHECK(model.aw_alpha == 0.0f); /* computed per-step in variable mode */
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    float dt1 = 0.002f;
    CHECK(pidr_update_variable_dt(&ctrl, 10.0f, 0.0f, dt1, &out) == PIDR_OK);
    float alpha1 = (float)(-expm1(-(double)dt1 / 0.01));
    float unsat1 = 20.0f + 100.0f * 10.0f * dt1; /* 22.0 */
    float corr1 = alpha1 * (10.0f - unsat1);
    CHECK_NEAR(out, 10.0f, 1e-6f);
    CHECK_NEAR(ctrl.last_step_dt_s, dt1, 1e-7f);
    CHECK_NEAR(ctrl.last_step_aw_alpha, alpha1, 1e-6f);
    CHECK_NEAR(ctrl.diagnostics.aw_correction, corr1, 1e-5f);
    CHECK_NEAR(ctrl.integral_state, (100.0f * 10.0f * dt1) + corr1, 1e-5f);
}

/* 2. Pure PID Euler legacy mode (fixed & variable dt, same-sample recomposition, N > 0 rejected) */
static void test_pid_euler_legacy_aw(void)
{
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.anti_windup_mode = PIDR_AW_EULER_LEGACY;
    cfg.anti_windup_tracking_time_s = 0.005f; /* Ts/Tt = 0.2 */

    pidr_model_t model;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.aw_enabled == true);
    CHECK_NEAR(model.aw_alpha, 0.2f, 1e-7f);

    pidr_controller_t ctrl;
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    /* Saturate positively and verify same-sample output recomposition */
    float out = 0.0f;
    /* error = 6 -> P = 12, I_pre = 0.6, u_unsat = 12.6, u_sat = 10.0, sat_err = -2.6,
     * corr = 0.2 * (-2.6) = -0.52, I_post = 0.08, recomposed u = clamp(12 + 0.08) = 10.0 */
    CHECK(pidr_update(&ctrl, 6.0f, 0.0f, &out) == PIDR_OK);
    CHECK_NEAR(out, 10.0f, 1e-6f);
    CHECK_NEAR(ctrl.integral_state, 0.6f + 0.2f * (-2.6f), 1e-5f);

    /* Case where recomposition pulls output strictly inside limits (unclamped dt/Tt > 1) */
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    cfg.anti_windup_tracking_time_s = 0.001f;
    cfg.kp = 1.0f;
    cfg.ki = 100.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    /* dt = 0.002 -> dt/Tt = 2.0 (unclamped!). error = 6 -> P = 6, I_pre = 1.2?
     * Actually I_pre = 100*6*0.002 = 1.2? No, make error = 10 -> P = 10, I_pre = 2.0,
     * u_unsat = 12.0, u_sat = 10.0, sat_err = -2.0, corr = 2.0 * (-2.0) = -4.0,
     * I_post = 2.0 - 4.0 = -2.0, recomposed u = 10.0 + (-2.0) = 8.0 (< 10.0)! */
    CHECK(pidr_update_variable_dt(&ctrl, 10.0f, 0.0f, 0.002f, &out) == PIDR_OK);
    CHECK_NEAR(ctrl.integral_state, -2.0f, 1e-5f);
    CHECK_NEAR(out, 8.0f, 1e-5f);
    CHECK_NEAR(ctrl.diagnostics.output, 8.0f, 1e-5f);

    /* Verify PIDR_AW_EULER_LEGACY is rejected when N > 0 */
    pidr_resonator_config_t res_cfg = { 60.0f, 50.0f, 1.0f, 0.0f, 0.0f };
    pidr_resonator_coeff_t coeffs[1];
    pidr_model_storage_t mstor = { coeffs, 1U };
    cfg = make_base_pid_cfg();
    cfg.anti_windup_mode = PIDR_AW_EULER_LEGACY;
    cfg.resonators = &res_cfg;
    cfg.resonator_count = 1U;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_UNSUPPORTED);
}

/* 3. Pure PR without and with phase compensation */
static void test_pr_aw_no_phase_and_phase(void)
{
    for (int with_phase = 0; with_phase <= 1; ++with_phase) {
        pidr_resonator_config_t res_cfg[2];
        res_cfg[0].frequency_hz = 60.0f;
        res_cfg[0].kr = 60.0f;
        res_cfg[0].damping_hz = 1.0f;
        res_cfg[0].phase_lead_rad = with_phase ? 0.35f : 0.0f;
        res_cfg[0].aw_weight = 0.0f;

        res_cfg[1].frequency_hz = 180.0f;
        res_cfg[1].kr = 20.0f;
        res_cfg[1].damping_hz = 2.0f;
        res_cfg[1].phase_lead_rad = with_phase ? -0.25f : 0.0f;
        res_cfg[1].aw_weight = 0.0f;

        pidr_config_t cfg = make_base_pid_cfg();
        cfg.sample_rate_hz = 10000.0f;
        cfg.kp = 1.0f;
        cfg.ki = 0.0f;
        cfg.kd = 0.0f;
        cfg.output_min = -5.0f;
        cfg.output_max = 8.0f;
        cfg.anti_windup_tracking_time_s = 0.002f;
        cfg.resonators = res_cfg;
        cfg.resonator_count = 2U;
        cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

        pidr_resonator_coeff_t coeffs[2];
        pidr_model_storage_t mstor = { coeffs, 2U };
        pidr_model_t model;
        CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
        CHECK(model.aw_enabled == true);
        CHECK(model.aw_weight_i == 0.0f);
        CHECK(model.phase_compensated == (with_phase != 0));
        /* Pure PR AUTO weights: w0 = 60/80 = 0.75, w1 = 20/80 = 0.25 */
        CHECK_NEAR(coeffs[0].track_p, 0.75f * coeffs[0].cp, 1e-6f);
        CHECK_NEAR(coeffs[0].track_q, 0.75f * coeffs[0].cq, 1e-6f);
        CHECK_NEAR(coeffs[1].track_p, 0.25f * coeffs[1].cp, 1e-6f);
        CHECK_NEAR(coeffs[1].track_q, 0.25f * coeffs[1].cq, 1e-6f);

        pidr_resonator_state_t states[2];
        pidr_resonator_state_t ws_states[2];
        float diag_out[2];
        float ws_out[2];
        pidr_instance_storage_t istor = { states, 2U, diag_out, 2U };
        pidr_workspace_t ws = { ws_states, ws_out, 2U };
        pidr_controller_t ctrl;
        CHECK(pidr_init(&ctrl, &model, &istor, &ws) == PIDR_OK);

        /* Step 1: unsaturated */
        float out = 0.0f;
        CHECK(pidr_update(&ctrl, 0.5f, 0.0f, &out) == PIDR_OK);
        CHECK(ctrl.diagnostics.saturated == false);
        CHECK(ctrl.diagnostics.aw_correction == 0.0f);

        /* Step 2: strong positive saturation */
        float p0_before_aw, q0_before_aw, p1_before_aw, q1_before_aw;
        /* Compute exact pre-AW resonator states for comparison */
        {
            float e = 20.0f;
            float e_sum = e + ctrl.previous_error;
            float dp0 = fmaf(coeffs[0].k1, states[0].p,
                             fmaf(coeffs[0].k2, states[0].q, coeffs[0].ke * e_sum));
            p0_before_aw = states[0].p + dp0;
            q0_before_aw = fmaf(coeffs[0].g, p0_before_aw + states[0].p, states[0].q);

            float dp1 = fmaf(coeffs[1].k1, states[1].p,
                             fmaf(coeffs[1].k2, states[1].q, coeffs[1].ke * e_sum));
            p1_before_aw = states[1].p + dp1;
            q1_before_aw = fmaf(coeffs[1].g, p1_before_aw + states[1].p, states[1].q);
        }

        CHECK(pidr_update(&ctrl, 20.0f, 0.0f, &out) == PIDR_OK);
        CHECK_NEAR(out, 8.0f, 1e-6f);
        CHECK(ctrl.diagnostics.saturated == true);
        float corr = ctrl.diagnostics.aw_correction;
        CHECK(corr < 0.0f);

        if (!with_phase) {
            CHECK_NEAR(states[0].p, fmaf(coeffs[0].track_p, corr, p0_before_aw), 1e-6f);
            CHECK_NEAR(states[0].q, q0_before_aw, 1e-6f);
            CHECK_NEAR(states[1].p, fmaf(coeffs[1].track_p, corr, p1_before_aw), 1e-6f);
            CHECK_NEAR(states[1].q, q1_before_aw, 1e-6f);
        } else {
            CHECK_NEAR(states[0].p, fmaf(coeffs[0].track_p, corr, p0_before_aw), 1e-6f);
            CHECK_NEAR(states[0].q, fmaf(coeffs[0].track_q, corr, q0_before_aw), 1e-6f);
            CHECK_NEAR(states[1].p, fmaf(coeffs[1].track_p, corr, p1_before_aw), 1e-6f);
            CHECK_NEAR(states[1].q, fmaf(coeffs[1].track_q, corr, q1_before_aw), 1e-6f);
        }
    }
}

/* 4. Hierarchical AUTO weights (N = 0, 1, 3, 7) for PIR and PIDR */
static void test_hierarchical_auto_weights(void)
{
    const size_t counts[4] = { 0U, 1U, 3U, 7U };
    for (size_t c = 0U; c < 4U; ++c) {
        size_t n = counts[c];
        pidr_resonator_config_t res_cfg[7];
        pidr_resonator_coeff_t coeffs[7];
        double kr_sum = 0.0;
        for (size_t i = 0U; i < n; ++i) {
            res_cfg[i].frequency_hz = 60.0f * (float)(2U * i + 1U);
            res_cfg[i].kr = 100.0f / (float)(i + 1U);
            res_cfg[i].damping_hz = 1.0f;
            res_cfg[i].phase_lead_rad = 0.1f * (float)i;
            res_cfg[i].aw_weight = 0.0f;
            kr_sum += (double)res_cfg[i].kr;
        }

        pidr_config_t cfg = make_base_pid_cfg();
        cfg.sample_rate_hz = 20000.0f;
        cfg.kp = 1.5f;
        cfg.ki = 80.0f;
        cfg.kd = (c % 2U == 0U) ? 0.0f : 0.0002f; /* PIR and PIDR */
        cfg.derivative_filter_tau_s = 0.0005f;
        cfg.anti_windup_tracking_time_s = 0.005f;
        cfg.resonators = (n > 0U) ? res_cfg : NULL;
        cfg.resonator_count = n;
        cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

        pidr_model_storage_t mstor = { coeffs, n };
        pidr_model_t model;
        CHECK(pidr_prepare(&model, &cfg, (n > 0U) ? &mstor : NULL) == PIDR_OK);
        CHECK(model.aw_enabled == true);

        if (n == 0U) {
            CHECK_NEAR(model.aw_weight_i, 1.0f, 1e-7f);
        } else {
            /* ADR-012: hierarchical beta = 0.5 -> w_I = 0.5, sum(w_R) = 0.5 */
            CHECK_NEAR(model.aw_weight_i, 0.5f, 1e-7f);
            double w_r_sum = 0.0;
            for (size_t i = 0U; i < n; ++i) {
                double expected_wj = 0.5 * ((double)res_cfg[i].kr / kr_sum);
                double wj_mag = hypot((double)coeffs[i].track_p, (double)coeffs[i].track_q);
                CHECK_NEAR(wj_mag, expected_wj, 1e-6);
                w_r_sum += wj_mag;
            }
            CHECK_NEAR((double)model.aw_weight_i + w_r_sum, 1.0, 1e-6);
        }
    }
}

/* 5. EXPLICIT weights, extreme scales, all-zero disable, zero-gain R, ADR-013 strict eligibility */
static void test_explicit_weights_and_eligibility(void)
{
    pidr_resonator_config_t res_cfg[2];
    res_cfg[0].frequency_hz = 60.0f;
    res_cfg[0].kr = 50.0f;
    res_cfg[0].damping_hz = 1.0f;
    res_cfg[0].phase_lead_rad = 0.2f;
    res_cfg[0].aw_weight = 1.0f;

    res_cfg[1].frequency_hz = 180.0f;
    res_cfg[1].kr = 25.0f;
    res_cfg[1].damping_hz = 1.5f;
    res_cfg[1].phase_lead_rad = 0.0f;
    res_cfg[1].aw_weight = 3.0f;

    pidr_resonator_coeff_t coeffs[2];
    pidr_model_storage_t mstor = { coeffs, 2U };
    pidr_model_t model;

    /* Relative weights: 2, 1, 3 -> 2/6, 1/6, 3/6 */
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.sample_rate_hz = 10000.0f;
    cfg.resonators = res_cfg;
    cfg.resonator_count = 2U;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_EXPLICIT;
    cfg.aw_weight_i = 2.0f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
    CHECK(model.aw_enabled == true);
    CHECK_NEAR(model.aw_weight_i, 2.0f / 6.0f, 1e-6f);
    CHECK_NEAR(hypot(coeffs[0].track_p, coeffs[0].track_q), 1.0 / 6.0, 1e-6);
    CHECK_NEAR(hypot(coeffs[1].track_p, coeffs[1].track_q), 3.0 / 6.0, 1e-6);

    /* Extreme-scale explicit weights (tiny 1e-35 and huge 1e35) */
    cfg.aw_weight_i = 1e-35f;
    res_cfg[0].aw_weight = 1e-35f;
    res_cfg[1].aw_weight = 2e-35f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
    CHECK(model.aw_enabled == true);
    CHECK_NEAR(model.aw_weight_i, 0.25f, 1e-6f);
    CHECK_NEAR(hypot(coeffs[0].track_p, coeffs[0].track_q), 0.25, 1e-6);
    CHECK_NEAR(hypot(coeffs[1].track_p, coeffs[1].track_q), 0.50, 1e-6);

    cfg.aw_weight_i = 1e35f;
    res_cfg[0].aw_weight = 3e35f;
    res_cfg[1].aw_weight = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
    CHECK(model.aw_enabled == true);
    CHECK_NEAR(model.aw_weight_i, 0.25f, 1e-6f);
    CHECK_NEAR(hypot(coeffs[0].track_p, coeffs[0].track_q), 0.75, 1e-6);
    CHECK(coeffs[1].track_p == 0.0f && coeffs[1].track_q == 0.0f);

    /* All-zero explicit weights -> disables AW cleanly, NO fallback to AUTO */
    cfg.aw_weight_i = 0.0f;
    res_cfg[0].aw_weight = 0.0f;
    res_cfg[1].aw_weight = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
    CHECK(model.aw_enabled == false);
    CHECK(model.aw_weight_i == 0.0f);
    CHECK(coeffs[0].track_p == 0.0f && coeffs[0].track_q == 0.0f);
    CHECK(coeffs[1].track_p == 0.0f && coeffs[1].track_q == 0.0f);

    /* Zero-gain resonator (kr = 0) in AUTO: stays (0, 0) during saturation */
    res_cfg[1].kr = 0.0f;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
    CHECK(model.aw_enabled == true);
    CHECK_NEAR(model.aw_weight_i, 0.5f, 1e-6f);
    CHECK_NEAR(hypot(coeffs[0].track_p, coeffs[0].track_q), 0.5, 1e-6);
    CHECK(coeffs[1].track_p == 0.0f && coeffs[1].track_q == 0.0f);

    pidr_resonator_state_t states[2], ws_states[2];
    pidr_instance_storage_t istor = { states, 2U, NULL, 0U };
    pidr_workspace_t ws = { ws_states, NULL, 2U };
    pidr_controller_t ctrl;
    CHECK(pidr_init(&ctrl, &model, &istor, &ws) == PIDR_OK);
    float out = 0.0f;
    for (int k = 0; k < 20; ++k) {
        CHECK(pidr_update(&ctrl, 50.0f, 0.0f, &out) == PIDR_OK);
        CHECK(states[1].p == 0.0f && states[1].q == 0.0f);
    }

    /* ADR-013 strict eligibility: positive explicit weight on kr == 0 -> INVALID_ARG */
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_EXPLICIT;
    cfg.aw_weight_i = 1.0f;
    res_cfg[0].aw_weight = 1.0f;
    res_cfg[1].kr = 0.0f;
    res_cfg[1].aw_weight = 0.5f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_INVALID_ARG);

    /* ADR-013 strict eligibility: positive explicit weight on ki == 0 -> INVALID_ARG */
    res_cfg[1].kr = 25.0f;
    res_cfg[1].aw_weight = 1.0f;
    cfg.ki = 0.0f;
    cfg.aw_weight_i = 0.1f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_INVALID_ARG);

    /* Negative / NaN / Inf explicit weights -> INVALID_ARG */
    cfg.ki = 100.0f;
    cfg.aw_weight_i = -0.1f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_INVALID_ARG);
    cfg.aw_weight_i = (float)NAN;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_INVALID_ARG);
    cfg.aw_weight_i = 1.0f;
    res_cfg[0].aw_weight = -1.0f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_INVALID_ARG);
    res_cfg[0].aw_weight = (float)INFINITY;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_INVALID_ARG);
}

/* 6. Tracking time Tt edge cases and invalid dt_s behavior */
static void test_tt_edge_cases_and_invalid_dt(void)
{
    pidr_config_t cfg = make_base_pid_cfg();
    pidr_model_t model;

    /* Tt = 0 disables AW */
    cfg.anti_windup_tracking_time_s = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.aw_enabled == false);
    CHECK(model.aw_alpha == 0.0f);

    /* Invalid Tt */
    cfg.anti_windup_tracking_time_s = -0.01f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_ERR_INVALID_ARG);
    cfg.anti_windup_tracking_time_s = (float)NAN;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_ERR_INVALID_ARG);
    cfg.anti_windup_tracking_time_s = (float)INFINITY;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_ERR_INVALID_ARG);

    /* Extreme Ts/Tt -> alpha in [0, 1], finite */
    cfg.anti_windup_tracking_time_s = 1e9f; /* Ts/Tt = 1e-12 -> small/0 */
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(isfinite(model.aw_alpha));
    CHECK(model.aw_alpha >= 0.0f && model.aw_alpha <= 1.0f);

    cfg.anti_windup_tracking_time_s = 1e-6f; /* Ts/Tt = 1000 -> alpha = 1.0f */
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.aw_alpha == 1.0f);

    /* Invalid dt_s in variable mode holds state with zero AW correction */
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    cfg.maximum_dt_s = 0.01f;
    cfg.anti_windup_tracking_time_s = 0.005f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);

    pidr_controller_t ctrl;
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    float out = 0.0f;
    CHECK(pidr_update_variable_dt(&ctrl, 2.0f, 0.0f, 0.001f, &out) == PIDR_OK);
    float saved_i = ctrl.integral_state;

    CHECK(pidr_update_variable_dt(&ctrl, 100.0f, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.last_dt_valid == false);
    CHECK(ctrl.diagnostics.aw_correction == 0.0f);
    CHECK(ctrl.integral_state == saved_i);

    CHECK(pidr_update_variable_dt(&ctrl, 100.0f, 0.0f, 0.02f, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.last_dt_valid == false);
    CHECK(ctrl.diagnostics.aw_correction == 0.0f);
    CHECK(ctrl.integral_state == saved_i);
}

/* 7. Transactional atomicity on prepare failure and runtime AW overflow (I and resonators 0, N/2, N-1) */
static void test_transactional_atomicity(void)
{
    /* 7a. Prepare failure must not mutate existing model or coeffs[] */
    pidr_resonator_config_t res_cfg[4];
    for (size_t i = 0U; i < 4U; ++i) {
        res_cfg[i].frequency_hz = 60.0f * (float)(i + 1U);
        res_cfg[i].kr = 40.0f;
        res_cfg[i].damping_hz = 1.0f;
        res_cfg[i].phase_lead_rad = 0.1f;
        res_cfg[i].aw_weight = 1.0f;
    }
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.sample_rate_hz = 10000.0f;
    cfg.resonators = res_cfg;
    cfg.resonator_count = 4U;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_EXPLICIT;
    cfg.aw_weight_i = 1.0f;

    pidr_resonator_coeff_t coeffs[4];
    pidr_model_storage_t mstor = { coeffs, 4U };
    pidr_model_t model;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);

    pidr_model_t model_snap = model;
    pidr_resonator_coeff_t coeffs_snap[4];
    memcpy(coeffs_snap, coeffs, sizeof(coeffs));

    /* Fail on ineligible explicit weight */
    res_cfg[3].kr = 0.0f;
    res_cfg[3].aw_weight = 1.0f;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(&model, &model_snap, sizeof(model)) == 0);
    CHECK(memcmp(coeffs, coeffs_snap, sizeof(coeffs)) == 0);

    /* 7b. Runtime AW overflow in integral state */
    pidr_config_t pid_cfg = make_base_pid_cfg();
    pid_cfg.kp = 0.0f;
    pid_cfg.ki = 1.0f;
    pid_cfg.output_min = -10.0f;
    pid_cfg.output_max = 10.0f;
    pid_cfg.anti_windup_tracking_time_s = 0.001f;
    pidr_model_t pid_model;
    CHECK(pidr_prepare(&pid_model, &pid_cfg, NULL) == PIDR_OK);
    pidr_controller_t pid_ctrl;
    CHECK(pidr_init(&pid_ctrl, &pid_model, NULL, NULL) == PIDR_OK);

    /* Set integral_state = -FLT_MAX with large negative saturation? No: if integral_state is
     * very large negative (-FLT_MAX * 0.99f), u_unsat = -FLT_MAX*0.99 -> sat_err = -10 - u_unsat > 0,
     * which pulls TOWARD zero. To overflow AWAY from zero during AW, inject a case where
     * P dominates with opposite sign so saturation pushes I further toward +FLT_MAX!
     * Wait: P = kp * e. If kp = 1.0, e = -1e38 -> P = -1e38, I = +FLT_MAX * 0.99 -> u_unsat
     * is finite (~+2.4e38). Instead use P = -3.4e38? Better: use kp = 1.0, I = +3.3e38, e = -3.3e38
     * -> u_unsat = 0 (no sat). To get positive sat_err while I = +3.3e38: need u_unsat < output_min
     * while I = +3.3e38 -> impossible in float without P < -3.3e38, which overflows P+I? No:
     * I = +3.3e38, P = -3.4e38 -> P + I = -1e37 < output_min (-10) -> sat_err = +1e37 > 0,
     * corr = alpha * (+1e37) > 0 -> I + corr = 3.3e38 + 6.3e36? Use alpha = 1.0 (Tt=1e-6):
     * I = +3.35e38, P = -3.4e38 -> u_unsat = -5e36, sat_err = +5e36, corr = +5e36 -> I + corr = +3.40e38
     * -> if I = +3.39e38, P = -3.40e38 -> u_unsat = -1e36? Make P = -3.4e38, I = +3.2e38 ->
     * u_unsat = -2e37, sat_err = +2e37 -> 3.2e38 + 2e37 = 3.4e38 -> with I = +3.3e38, P = -3.4e38?
     * Even simpler: kp = 1.0, I = +3.0e38, P = -3.4e38 -> u_unsat = -4e37, sat_err = +4e37,
     * alpha = 1.0 -> 3.0e38 + 4e37 = 3.4e38 (< FLT_MAX = 3.4028235e38).
     * With I = +3.2e38, P = -3.4e38 -> u_unsat = -2e37 -> 3.2e38 + 2e37 = 3.4e38.
     * With I = +3.1e38, P = -3.4e38 -> u_unsat = -3e37 -> 3.1e38 + 3e37 = 3.4e38.
     * Notice I + (output_min - (P + I)) = output_min - P! So when alpha = 1, I + corr = -P = +3.4e38.
     * To overflow I + corr in Euler legacy mode, alpha = dt/Tt = 2.0 > 1.0! Then I + 2*(-P - I) = -2P - I -> +INF! */
    pid_cfg.kp = 1.0f;
    pid_cfg.ki = 1.0f;
    pid_cfg.anti_windup_mode = PIDR_AW_EULER_LEGACY;
    pid_cfg.anti_windup_tracking_time_s = 0.0005f; /* alpha = 2.0 */
    CHECK(pidr_prepare(&pid_model, &pid_cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&pid_ctrl, &pid_model, NULL, NULL) == PIDR_OK);
    pid_ctrl.integral_state = 2.5e38f;
    pidr_controller_t pid_snap = pid_ctrl;
    float out_sentinel = 123.456f;
    CHECK(pidr_update(&pid_ctrl, -3.0e38f, 0.0f, &out_sentinel) == PIDR_ERR_NUMERIC);
    CHECK(memcmp(&pid_ctrl, &pid_snap, sizeof(pid_ctrl)) == 0);
    CHECK(out_sentinel == 123.456f);

    /* 7c. Runtime AW overflow in resonators 0, N/2, and N-1 (exponential mode, N = 5) */
    const size_t N = 5U;
    const size_t targets[3] = { 0U, N / 2U, N - 1U };
    for (size_t t = 0U; t < 3U; ++t) {
        size_t idx = targets[t];
        pidr_resonator_config_t rcfg[5];
        for (size_t i = 0U; i < N; ++i) {
            rcfg[i].frequency_hz = 60.0f * (float)(i + 1U);
            rcfg[i].kr = 10.0f;
            rcfg[i].damping_hz = 1.0f;
            rcfg[i].phase_lead_rad = 0.0f;
            rcfg[i].aw_weight = 1.0f;
        }
        pidr_config_t ucfg = make_base_pid_cfg();
        ucfg.sample_rate_hz = 10000.0f;
        ucfg.kp = 1.0f;
        ucfg.ki = 10.0f;
        ucfg.output_min = -10.0f;
        ucfg.output_max = 10.0f;
        ucfg.anti_windup_tracking_time_s = 1e-6f; /* alpha = 1.0 */
        ucfg.resonators = rcfg;
        ucfg.resonator_count = N;
        ucfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

        pidr_resonator_coeff_t ucoeffs[5];
        pidr_model_storage_t umstor = { ucoeffs, N };
        pidr_model_t umodel;
        CHECK(pidr_prepare(&umodel, &ucfg, &umstor) == PIDR_OK);

        pidr_resonator_state_t ustates[5], uws_states[5];
        float udiag[5], uws_out[5];
        pidr_instance_storage_t uistor = { ustates, N, udiag, N };
        pidr_workspace_t uws = { uws_states, uws_out, N };
        pidr_controller_t uctrl;
        CHECK(pidr_init(&uctrl, &umodel, &uistor, &uws) == PIDR_OK);

        /* Put target resonator p near +FLT_MAX, and feed a large negative error so P is negative
         * enough that u_unsat < output_min -> positive saturation_error -> positive corr ->
         * p_new + track_p * corr overflows +FLT_MAX while earlier resonators & integral succeed!
         * Note: p_prev = 3.35e38f; ke*e with e = -3.4e38f: ke ~ 0.003, so ke*e ~ -1e36 (finite),
         * p_new ~ 3.34e38f (finite), q_new ~ g*(6.69e38) -> wait, g ~ 0.0188 so g*6.69e38 ~ 1.2e37 (finite).
         * u_unsat = P(-3.4e38) + I(-3.4e35) + R(+3.34e38) ~ -6e36 -> sat_err = +6e36,
         * track_p = 0.1 -> track_p * corr = +6e35. To guarantee overflow of p_new (~3.34e38) + track_p*corr:
         * set ustates[idx].p = 3.39e38f and uctrl.integral_state = -2.0e38f with e = -2.0e38f:
         * u_unsat = -2.0e38 - 2.0e38 + 3.38e38 = -6.2e37 -> sat_err = +6.2e37 ->
         * track_p * corr = +6.2e36 -> 3.38e38 + 6.2e36 = 3.442e38 > FLT_MAX -> +INF! */
        uctrl.integral_state = -2.0e38f;
        ustates[idx].p = 3.39e38f;
        ustates[idx].q = 0.0f;

        pidr_controller_t uctrl_snap = uctrl;
        pidr_resonator_state_t ustates_snap[5];
        float udiag_snap[5];
        memcpy(ustates_snap, ustates, sizeof(ustates));
        memcpy(udiag_snap, udiag, sizeof(udiag));
        out_sentinel = -999.0f;

        CHECK(pidr_update(&uctrl, -2.0e38f, 0.0f, &out_sentinel) == PIDR_ERR_NUMERIC);
        CHECK(memcmp(&uctrl, &uctrl_snap, sizeof(uctrl)) == 0);
        CHECK(memcmp(ustates, ustates_snap, sizeof(ustates)) == 0);
        CHECK(memcmp(udiag, udiag_snap, sizeof(udiag)) == 0);
        CHECK(out_sentinel == -999.0f);
    }
}

/* 8. Scalability N = 32 and N = 64 (> 16 resonators) with AW active */
static void test_scalability_aw(void)
{
    const size_t sizes[2] = { 32U, 64U };
    for (size_t s = 0U; s < 2U; ++s) {
        size_t n = sizes[s];
        pidr_resonator_config_t rcfg[64];
        pidr_resonator_coeff_t coeffs[64];
        pidr_resonator_state_t states[64];
        pidr_resonator_state_t ws_states[64];

        for (size_t i = 0U; i < n; ++i) {
            rcfg[i].frequency_hz = 50.0f * (float)(i + 1U);
            rcfg[i].kr = 50.0f / (float)(i + 1U);
            rcfg[i].damping_hz = 1.0f;
            rcfg[i].phase_lead_rad = (s == 1U) ? (0.01f * (float)i) : 0.0f;
            rcfg[i].aw_weight = 1.0f;
        }

        pidr_config_t cfg = make_base_pid_cfg();
        cfg.sample_rate_hz = 20000.0f;
        cfg.kp = 1.0f;
        cfg.ki = 50.0f;
        cfg.output_min = -10.0f;
        cfg.output_max = 10.0f;
        cfg.anti_windup_tracking_time_s = 0.005f;
        cfg.resonators = rcfg;
        cfg.resonator_count = n;
        cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

        pidr_model_storage_t mstor = { coeffs, n };
        pidr_model_t model;
        CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
        CHECK(model.aw_enabled == true);

        pidr_instance_storage_t istor = { states, n, NULL, 0U };
        pidr_workspace_t ws = { ws_states, NULL, n };
        pidr_controller_t ctrl;
        CHECK(pidr_init(&ctrl, &model, &istor, &ws) == PIDR_OK);

        float out = 0.0f;
        int sat_count = 0;
        for (int k = 0; k < 200; ++k) {
            float ref = (k < 80) ? 25.0f : 1.0f;
            CHECK(pidr_update(&ctrl, ref, 0.0f, &out) == PIDR_OK);
            CHECK(isfinite(out));
            CHECK(out >= -10.0f && out <= 10.0f);
            if (ctrl.diagnostics.saturated) {
                sat_count++;
            }
        }
        CHECK(sat_count > 0);
        for (size_t i = 0U; i < n; ++i) {
            CHECK(isfinite(states[i].p));
            CHECK(isfinite(states[i].q));
        }
    }
}

/* 9. Quantify float distribution identity precision: |(Delta I + sum(Delta u_R,j)) - delta| */
static void test_distribution_precision_measurement(void)
{
    pidr_resonator_config_t rcfg[3] = {
        { 60.0f, 100.0f, 1.0f, 0.30f, 0.0f },
        { 180.0f, 10.0f, 1.5f, -0.20f, 0.0f },
        { 300.0f, 1.0f, 2.0f, 0.45f, 0.0f }
    };
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.sample_rate_hz = 10000.0f;
    cfg.kp = 2.0f;
    cfg.ki = 100.0f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.005f;
    cfg.resonators = rcfg;
    cfg.resonator_count = 3U;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

    pidr_resonator_coeff_t coeffs[3];
    pidr_model_storage_t mstor = { coeffs, 3U };
    pidr_model_t model;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);

    pidr_resonator_state_t states[3], ws_states[3];
    pidr_instance_storage_t istor = { states, 3U, NULL, 0U };
    pidr_workspace_t ws = { ws_states, NULL, 3U };
    pidr_controller_t ctrl;
    CHECK(pidr_init(&ctrl, &model, &istor, &ws) == PIDR_OK);

    double max_abs_err = 0.0;
    double max_rel_err = 0.0;
    int sat_steps = 0;

    for (int k = 0; k < 200; ++k) {
        float e = (k < 100) ? 15.0f : -12.0f;
        float e_sum = ctrl.previous_input_valid ? (e + ctrl.previous_error) : e;
        /* Capture pre-AW integral and resonator outputs analytically */
        float i_pre = fmaf(model.ki_dt, e, ctrl.integral_state);
        float u_r_pre[3];
        for (size_t j = 0U; j < 3U; ++j) {
            float dp = fmaf(coeffs[j].k1, states[j].p,
                            fmaf(coeffs[j].k2, states[j].q, coeffs[j].ke * e_sum));
            float p_pre = states[j].p + dp;
            float q_pre = fmaf(coeffs[j].g, p_pre + states[j].p, states[j].q);
            u_r_pre[j] = fmaf(coeffs[j].cp, p_pre, coeffs[j].cq * q_pre);
        }

        float out = 0.0f;
        CHECK(pidr_update(&ctrl, e, 0.0f, &out) == PIDR_OK);

        if (ctrl.diagnostics.saturated && ctrl.diagnostics.aw_correction != 0.0f) {
            sat_steps++;
            double delta = (double)ctrl.diagnostics.aw_correction;
            double delta_i = (double)ctrl.integral_state - (double)i_pre;
            double delta_r = 0.0;
            for (size_t j = 0U; j < 3U; ++j) {
                float u_r_post = fmaf(coeffs[j].cp, states[j].p,
                                      coeffs[j].cq * states[j].q);
                delta_r += (double)u_r_post - (double)u_r_pre[j];
            }
            double err = fabs((delta_i + delta_r) - delta);
            double rel = err / fmax(fabs(delta), 1e-12);
            if (err > max_abs_err) {
                max_abs_err = err;
            }
            if (rel > max_rel_err) {
                max_rel_err = rel;
            }
        }
    }

    printf("  [info] Distribution identity (N=3, phased, 2-decade Kr, %d sat steps): "
           "max_abs=%.3e max_rel=%.3e\n",
           sat_steps, max_abs_err, max_rel_err);
    CHECK(sat_steps > 50);
    /* In IEEE-754 float, adding delta to states of magnitude ~30 has ~2e-6 ULP floor per branch;
     * when delta itself is small (~0.02), relative error reflects that state-ULP floor (~4e-4). */
    CHECK(max_abs_err < 2e-5);
    CHECK(max_rel_err < 1e-3);
}

int main(void)
{
    printf("=== Phase 6B Unit Tests: Centralized Internal Anti-Windup ===\n");
    test_pid_exponential_aw();
    test_pid_euler_legacy_aw();
    test_pr_aw_no_phase_and_phase();
    test_hierarchical_auto_weights();
    test_explicit_weights_and_eligibility();
    test_tt_edge_cases_and_invalid_dt();
    test_transactional_atomicity();
    test_scalability_aw();
    test_distribution_precision_measurement();

    if (g_failures == 0) {
        printf("PASS: test_phase6b_anti_windup\n");
        return 0;
    }
    fprintf(stderr, "FAIL: test_phase6b_anti_windup (%d failures)\n", g_failures);
    return 1;
}
