#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "embedded_pidr.h"

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);  \
            ++g_failures;                                                      \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                      \
    do {                                                                       \
        ++g_checks;                                                            \
        double _a = (double)(actual);                                          \
        double _e = (double)(expected);                                        \
        double _d = fabs(_a - _e);                                             \
        if (!isfinite(_a) || _d > (double)(tol)) {                             \
            fprintf(stderr,                                                    \
                    "FAIL [%s:%d]: %s=%.9g expected=%.9g diff=%.3e tol=%.3e\n",\
                    __FILE__, __LINE__, #actual, _a, _e, _d, (double)(tol));   \
            ++g_failures;                                                      \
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

/* 1. ADR-017: PIDR_AW_EULER_LEGACY rejects both tracking APIs with zero mutation */
static void test_euler_legacy_rejected(void)
{
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.anti_windup_mode = PIDR_AW_EULER_LEGACY;
    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    float out = 0.0f;
    CHECK(pidr_update(&ctrl, 5.0f, 0.0f, &out) == PIDR_OK);
    pidr_controller_t snap = ctrl;
    uint32_t sid = pidr_get_sample_id(&ctrl);
    CHECK(sid == 1U);

    CHECK(pidr_apply_tracking(&ctrl, 2.0f) == PIDR_ERR_UNSUPPORTED);
    CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, sid, 2.0f) == PIDR_ERR_UNSUPPORTED);
    CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
    /* Even NaN is rejected with UNSUPPORTED (or no mutation) */
    CHECK(pidr_apply_tracking(&ctrl, (float)NAN) == PIDR_ERR_UNSUPPORTED);
    CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
}

/* 2. PID fixed & variable dt (including critical Section 6: unsaturated update -> external limit) */
static void test_pid_fixed_and_variable_dt_tracking(void)
{
    /* 2a. Fixed dt: all residual regimes */
    pidr_config_t cfg = make_base_pid_cfg();
    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    float out = 0.0f;
    /* Unsaturated update, no external limit (residual == 0) */
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    float i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, out) == PIDR_OK);
    CHECK(ctrl.integral_state == i_before);
    CHECK(ctrl.diagnostics.external_tracking_applied == true);
    CHECK(ctrl.diagnostics.external_tracking_residual == 0.0f);

    /* Unsaturated update, external positive/negative/asymmetric limit */
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.saturated == false);
    i_before = ctrl.integral_state;
    pidr_diagnostics_t diag_before = ctrl.diagnostics;
    float actual = 1.5f; /* lower than requested out */
    CHECK(pidr_apply_tracking(&ctrl, actual) == PIDR_OK);
    float expected_res = actual - out;
    float expected_corr = model.aw_alpha * expected_res;
    CHECK_NEAR(ctrl.integral_state, i_before + expected_corr, 1e-6f);
    CHECK(ctrl.diagnostics.external_tracking_applied == true);
    CHECK_NEAR(ctrl.diagnostics.external_tracking_residual, expected_res, 1e-6f);
    /* ADR-016: pre-AW diagnostic terms untouched */
    CHECK(ctrl.diagnostics.proportional == diag_before.proportional);
    CHECK(ctrl.diagnostics.integral == diag_before.integral);
    CHECK(ctrl.diagnostics.derivative == diag_before.derivative);
    CHECK(ctrl.diagnostics.unsaturated_output == diag_before.unsaturated_output);
    CHECK(ctrl.diagnostics.output == diag_before.output);
    CHECK(ctrl.diagnostics.saturation_error == diag_before.saturation_error);
    CHECK(ctrl.diagnostics.aw_correction == diag_before.aw_correction);

    /* Internally saturated + additional external limit (no double correction) */
    CHECK(pidr_update(&ctrl, 10.0f, 0.0f, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.saturated == true);
    CHECK_NEAR(out, 10.0f, 1e-6f);
    i_before = ctrl.integral_state; /* already includes internal AW */
    CHECK(pidr_apply_tracking(&ctrl, 6.0f) == PIDR_OK);
    CHECK_NEAR(ctrl.integral_state, i_before + model.aw_alpha * (6.0f - 10.0f), 1e-6f);

    /* actual_output OUTSIDE internal limits [-10, 10] -> NOT clamped (ADR-015) */
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, 25.0f) == PIDR_OK);
    CHECK_NEAR(ctrl.diagnostics.external_tracking_residual, 25.0f - out, 1e-5f);
    CHECK_NEAR(ctrl.integral_state, i_before + model.aw_alpha * (25.0f - out), 1e-5f);

    /* Negative external limit */
    CHECK(pidr_update(&ctrl, -1.0f, 0.0f, &out) == PIDR_OK);
    i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, -15.0f) == PIDR_OK);
    CHECK_NEAR(ctrl.integral_state, i_before + model.aw_alpha * (-15.0f - out), 1e-5f);

    /* 2b. Variable dt — Section 6 critical scenario: unsaturated update (fast-path,
     * last_step_aw_alpha == 0.0f), followed by external actuator limitation! */
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    cfg.maximum_dt_s = 0.05f;
    cfg.anti_windup_tracking_time_s = 0.01f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    const float dt1 = 0.0025f;
    CHECK(pidr_update_variable_dt(&ctrl, 1.0f, 0.0f, dt1, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.saturated == false);
    CHECK(ctrl.last_step_aw_alpha == 0.0f); /* fast-path skipped expm1f during update */
    CHECK_NEAR(ctrl.last_step_dt_s, dt1, 1e-7f);

    i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, 0.5f) == PIDR_OK);
    const float expected_alpha1 = -expm1f(-dt1 / 0.01f);
    CHECK_NEAR(ctrl.last_step_aw_alpha, expected_alpha1, 1e-7f);
    CHECK_NEAR(ctrl.integral_state, i_before + expected_alpha1 * (0.5f - out), 1e-6f);

    /* Variable dt: internally saturated + external limit (reuses already-computed alpha) */
    const float dt2 = 0.004f;
    CHECK(pidr_update_variable_dt(&ctrl, 15.0f, 0.0f, dt2, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.saturated == true);
    const float expected_alpha2 = -expm1f(-dt2 / 0.01f);
    CHECK_NEAR(ctrl.last_step_aw_alpha, expected_alpha2, 1e-7f);
    i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, 4.0f) == PIDR_OK);
    CHECK_NEAR(ctrl.integral_state, i_before + expected_alpha2 * (4.0f - out), 1e-6f);
}

/* 3. PR (no phase & phase), PIR, PIDR, AUTO, EXPLICIT, zero-gain, N > 16 (32 & 64) */
static void test_pr_pir_pidr_and_scalability(void)
{
    for (int mode = 0; mode < 4; ++mode) {
        const bool with_i = (mode >= 2);
        const bool with_d = (mode == 3);
        const bool with_phase = (mode == 1 || mode == 3);
        const bool use_explicit = (mode == 2);

        pidr_resonator_config_t rcfg[3] = {
            { 60.0f,  60.0f, 1.0f, with_phase ? 0.35f : 0.0f, 1.0f },
            { 180.0f, 20.0f, 2.0f, with_phase ? -0.25f : 0.0f, 2.0f },
            { 300.0f,  0.0f, 2.0f, 0.0f, 0.0f } /* zero-gain resonator */
        };
        pidr_config_t cfg = make_base_pid_cfg();
        cfg.sample_rate_hz = 10000.0f;
        cfg.kp = 1.0f;
        cfg.ki = with_i ? 50.0f : 0.0f;
        cfg.kd = with_d ? 0.001f : 0.0f;
        cfg.derivative_filter_tau_s = with_d ? 0.002f : 0.0f;
        cfg.output_min = -8.0f;
        cfg.output_max = 8.0f;
        cfg.anti_windup_tracking_time_s = 0.004f;
        cfg.resonators = rcfg;
        cfg.resonator_count = 3U;
        cfg.aw_weight_mode = use_explicit ? PIDR_AW_WEIGHTS_EXPLICIT : PIDR_AW_WEIGHTS_AUTO;
        cfg.aw_weight_i = use_explicit ? 1.0f : 0.0f;

        pidr_resonator_coeff_t coeffs[3];
        pidr_resonator_state_t states[3], ws_states[3];
        float diag_out[3], ws_out[3];
        pidr_model_storage_t mstor = { coeffs, 3U };
        pidr_instance_storage_t istor = { states, 3U, diag_out, 3U };
        pidr_workspace_t ws = { ws_states, ws_out, 3U };
        pidr_model_t model;
        pidr_controller_t ctrl;
        CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
        CHECK(pidr_init(&ctrl, &model, &istor, &ws) == PIDR_OK);

        float out = 0.0f;
        CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
        float i_before = ctrl.integral_state;
        pidr_resonator_state_t s_before[3];
        float d_before[3];
        memcpy(s_before, states, sizeof(s_before));
        memcpy(d_before, diag_out, sizeof(d_before));

        float actual = 0.5f;
        uint32_t sid = pidr_get_sample_id(&ctrl);
        CHECK(pidr_apply_tracking_for_sample(&ctrl, sid, actual) == PIDR_OK);
        float corr = model.aw_alpha * (actual - out);

        CHECK_NEAR(ctrl.integral_state, fmaf(model.aw_weight_i, corr, i_before), 1e-6f);
        for (size_t j = 0U; j < 2U; ++j) {
            CHECK_NEAR(states[j].p, fmaf(coeffs[j].track_p, corr, s_before[j].p), 1e-6f);
            if (with_phase) {
                CHECK_NEAR(states[j].q, fmaf(coeffs[j].track_q, corr, s_before[j].q), 1e-6f);
            } else {
                CHECK(states[j].q == s_before[j].q);
            }
        }
        /* Zero-gain resonator must remain strictly (0, 0) */
        CHECK(states[2].p == 0.0f && states[2].q == 0.0f);
        /* ADR-016: diag_resonator_outputs[] untouched by external tracking */
        CHECK(memcmp(diag_out, d_before, sizeof(d_before)) == 0);
    }

    /* Scalability N = 32 and N = 64 (> 16 resonators) */
    const size_t ns[2] = { 32U, 64U };
    for (size_t s = 0U; s < 2U; ++s) {
        size_t n = ns[s];
        pidr_resonator_config_t rcfg[64];
        pidr_resonator_coeff_t coeffs[64];
        pidr_resonator_state_t states[64], ws_states[64];
        for (size_t i = 0U; i < n; ++i) {
            rcfg[i].frequency_hz = 50.0f * (float)(i + 1U);
            rcfg[i].kr = 40.0f / (float)(i + 1U);
            rcfg[i].damping_hz = 1.0f;
            rcfg[i].phase_lead_rad = (s == 1U) ? 0.1f : 0.0f;
            rcfg[i].aw_weight = 1.0f;
        }
        pidr_config_t cfg = make_base_pid_cfg();
        cfg.sample_rate_hz = 20000.0f;
        cfg.anti_windup_tracking_time_s = 0.005f;
        cfg.resonators = rcfg;
        cfg.resonator_count = n;

        pidr_model_storage_t mstor = { coeffs, n };
        pidr_instance_storage_t istor = { states, n, NULL, 0U };
        pidr_workspace_t ws = { ws_states, NULL, n };
        pidr_model_t model;
        pidr_controller_t ctrl;
        CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
        CHECK(pidr_init(&ctrl, &model, &istor, &ws) == PIDR_OK);

        float out = 0.0f;
        for (int k = 0; k < 20; ++k) {
            CHECK(pidr_update(&ctrl, 12.0f, 0.0f, &out) == PIDR_OK);
            uint32_t sid = pidr_get_sample_id(&ctrl);
            CHECK(pidr_apply_tracking_for_sample(&ctrl, sid, 4.0f) == PIDR_OK);
        }
        for (size_t i = 0U; i < n; ++i) {
            CHECK(isfinite(states[i].p) && isfinite(states[i].q));
        }
    }
}

/* 4. Lifecycle: pre-update, duplicate, API alternation, bad/delayed/future id, reset,
 *    wrap-around, optional tracking, failed update preserves previous tracking slot */
static void test_lifecycle_and_sample_ids(void)
{
    pidr_config_t cfg = make_base_pid_cfg();
    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    /* Before first update */
    CHECK(pidr_get_sample_id(&ctrl) == 0U);
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, 0U, 0.0f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, 1U, 0.0f) == PIDR_ERR_INVALID_STATE);

    /* Update 1 -> simple tracking succeeds -> duplicate via BOTH APIs fails */
    float out = 0.0f;
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    uint32_t s1 = pidr_get_sample_id(&ctrl);
    CHECK(s1 == 1U);
    CHECK(pidr_apply_tracking(&ctrl, 1.0f) == PIDR_OK);
    CHECK(pidr_apply_tracking(&ctrl, 1.0f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, s1, 1.0f) == PIDR_ERR_INVALID_STATE);

    /* Update 2 -> for_sample succeeds -> reverse order duplicate fails */
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    uint32_t s2 = pidr_get_sample_id(&ctrl);
    CHECK(s2 == 2U);
    /* Wrong IDs (0, delayed s1, future s2+1) fail and do NOT consume slot */
    CHECK(pidr_apply_tracking_for_sample(&ctrl, 0U, 1.0f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, s1, 1.0f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, s2 + 1U, 1.0f) == PIDR_ERR_INVALID_STATE);
    /* Valid ID succeeds */
    CHECK(pidr_apply_tracking_for_sample(&ctrl, s2, 1.0f) == PIDR_OK);
    CHECK(pidr_apply_tracking(&ctrl, 1.0f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, s2, 1.0f) == PIDR_ERR_INVALID_STATE);

    /* Optional tracking: omitting tracking does not block subsequent updates */
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    uint32_t s4 = pidr_get_sample_id(&ctrl);
    CHECK(s4 == 4U);

    /* Failed update (NaN reference) does NOT invalidate previous valid sample's tracking slot */
    CHECK(pidr_update(&ctrl, (float)NAN, 0.0f, &out) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_get_sample_id(&ctrl) == s4);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, s4, 1.0f) == PIDR_OK);

    /* Reset invalidates tracking and clears sample_id */
    CHECK(pidr_reset(&ctrl) == PIDR_OK);
    CHECK(pidr_get_sample_id(&ctrl) == 0U);
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, s4, 0.0f) == PIDR_ERR_INVALID_STATE);

    /* uint32_t wrap-around: UINT32_MAX -> 1 (skips 0) */
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    ctrl.sample_id = UINT32_MAX;
    ctrl.diagnostics.sample_id = UINT32_MAX;
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_get_sample_id(&ctrl) == 1U);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, UINT32_MAX, 0.5f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, 0U, 0.5f) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, 1U, 0.5f) == PIDR_OK);
}

/* 5. Numeric failures, transactional atomicity (I and resonators 0, N/2, N-1), and retry */
static void test_numeric_failures_atomicity_and_retry(void)
{
    const size_t N = 5U;
    pidr_resonator_config_t rcfg[5];
    for (size_t i = 0U; i < N; ++i) {
        rcfg[i].frequency_hz = 60.0f * (float)(i + 1U);
        rcfg[i].kr = 20.0f;
        rcfg[i].damping_hz = 1.0f;
        rcfg[i].phase_lead_rad = 0.0f;
        rcfg[i].aw_weight = 1.0f;
    }
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.sample_rate_hz = 10000.0f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 1e-6f; /* alpha = 1.0 */
    cfg.resonators = rcfg;
    cfg.resonator_count = N;

    pidr_resonator_coeff_t coeffs[5];
    pidr_resonator_state_t states[5], ws_states[5];
    float diag_out[5], ws_out[5];
    pidr_model_storage_t mstor = { coeffs, N };
    pidr_instance_storage_t istor = { states, N, diag_out, N };
    pidr_workspace_t ws = { ws_states, ws_out, N };
    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, &mstor) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, &istor, &ws) == PIDR_OK);

    float out = 0.0f;
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    pidr_controller_t snap = ctrl;
    pidr_resonator_state_t states_snap[5];
    float diag_snap[5];
    memcpy(states_snap, states, sizeof(states));
    memcpy(diag_snap, diag_out, sizeof(diag_out));

    /* NaN / +Inf / -Inf rejected with zero mutation, allowing retry */
    CHECK(pidr_apply_tracking(&ctrl, (float)NAN) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
    CHECK(pidr_apply_tracking(&ctrl, (float)INFINITY) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_apply_tracking(&ctrl, -(float)INFINITY) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);

    /* Overflow in residual (actual_output - u_sat) */
    ctrl.diagnostics.output = -FLT_MAX * 0.5f;
    snap = ctrl;
    CHECK(pidr_apply_tracking(&ctrl, FLT_MAX * 0.8f) == PIDR_ERR_NUMERIC);
    CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
    ctrl.diagnostics.output = out;

    /* Overflow in integral correction -> atomic rollback + retry succeeds */
    ctrl.integral_state = FLT_MAX * 0.9f;
    snap = ctrl;
    CHECK(pidr_apply_tracking(&ctrl, FLT_MAX * 0.5f) == PIDR_ERR_NUMERIC);
    CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
    CHECK(memcmp(states, states_snap, sizeof(states)) == 0);
    CHECK(memcmp(diag_out, diag_snap, sizeof(diag_out)) == 0);
    /* Retry on same sample succeeds! */
    ctrl.integral_state = 0.0f;
    CHECK(pidr_apply_tracking(&ctrl, 0.5f) == PIDR_OK);

    /* Overflow in resonators 0, N/2, and N-1 -> atomic rollback (integral & earlier resonators untouched) + retry */
    const size_t targets[3] = { 0U, N / 2U, N - 1U };
    for (size_t t = 0U; t < 3U; ++t) {
        size_t idx = targets[t];
        CHECK(pidr_reset(&ctrl) == PIDR_OK);
        CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
        states[idx].p = FLT_MAX * 0.95f;
        snap = ctrl;
        memcpy(states_snap, states, sizeof(states));
        memcpy(diag_snap, diag_out, sizeof(diag_out));

        /* track_p = 0.1, alpha = 1.0, actual = FLT_MAX * 0.9f -> track_p * corr ~ 0.09*FLT_MAX -> overflows +INF */
        CHECK(pidr_apply_tracking(&ctrl, FLT_MAX * 0.9f) == PIDR_ERR_NUMERIC);
        CHECK(memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
        CHECK(memcmp(states, states_snap, sizeof(states)) == 0);
        CHECK(memcmp(diag_out, diag_snap, sizeof(diag_out)) == 0);

        /* Retry after fixing state (or with valid smaller actual_output) succeeds on same sample */
        CHECK(pidr_apply_tracking(&ctrl, -5.0f) == PIDR_OK);
    }

    /* Missing workspace fails cleanly and allows retry once reattached */
    CHECK(pidr_reset(&ctrl) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    ctrl.workspace = NULL;
    CHECK(pidr_apply_tracking(&ctrl, 0.2f) == PIDR_ERR_INVALID_STATE);
    ctrl.workspace = &ws;
    CHECK(pidr_apply_tracking(&ctrl, 0.2f) == PIDR_OK);
}

/* 6. Special cases: Tt=0, invalid dt, all-zero explicit weights, P-only, sub-ULP correction */
static void test_special_cases(void)
{
    /* 6a. Tt == 0 -> safe no-op consuming sample slot (ADR-015) */
    pidr_config_t cfg = make_base_pid_cfg();
    cfg.anti_windup_tracking_time_s = 0.0f;
    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    float out = 0.0f;
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    float i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_OK);
    CHECK(ctrl.integral_state == i_before);
    CHECK(ctrl.diagnostics.external_tracking_applied == true);
    /* Consumed slot -> second call rejected */
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_ERR_INVALID_STATE);

    /* 6b. Invalid dt in variable mode -> safe no-op consuming sample slot */
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    cfg.maximum_dt_s = 0.01f;
    cfg.anti_windup_tracking_time_s = 0.005f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update_variable_dt(&ctrl, 2.0f, 0.0f, 0.02f, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.last_dt_valid == false);
    i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_OK);
    CHECK(ctrl.integral_state == i_before);
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_ERR_INVALID_STATE);

    /* 6c. All-zero explicit weights -> safe no-op */
    cfg = make_base_pid_cfg();
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_EXPLICIT;
    cfg.aw_weight_i = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    i_before = ctrl.integral_state;
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_OK);
    CHECK(ctrl.integral_state == i_before);

    /* 6d. Pure P (no eligible dynamic actions) -> safe no-op */
    cfg = make_base_pid_cfg();
    cfg.ki = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_apply_tracking(&ctrl, 0.0f) == PIDR_OK);
    CHECK(ctrl.integral_state == 0.0f);

    /* 6e. Sub-ULP correction (below state resolution) remains finite and succeeds */
    cfg = make_base_pid_cfg();
    cfg.anti_windup_tracking_time_s = 1e6f; /* tiny alpha ~ 1e-9 */
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    ctrl.integral_state = 100.0f;
    CHECK(pidr_apply_tracking(&ctrl, out - 1e-4f) == PIDR_OK);
    CHECK(isfinite(ctrl.integral_state));
}

int main(void)
{
    printf("=== Phase 6C Unit Tests: External Tracking ===\n");
    test_euler_legacy_rejected();
    test_pid_fixed_and_variable_dt_tracking();
    test_pr_pir_pidr_and_scalability();
    test_lifecycle_and_sample_ids();
    test_numeric_failures_atomicity_and_retry();
    test_special_cases();

    if (g_failures == 0) {
        printf("PASS: test_phase6c_external_tracking (%d checks)\n", g_checks);
        return 0;
    }
    fprintf(stderr, "FAIL: test_phase6c_external_tracking (%d failures)\n", g_failures);
    return 1;
}
