/*
 * Phase 6D Integrated Fault Injection, Distribution Policy & Scalability Suite
 *
 * Covers:
 *   - Section 3: Exact 7-step audit of last_step_aw_alpha on-demand atomicity
 *   - Section 8: Complete AUTO & EXPLICIT weight distribution validation + float identity
 *   - Section 14: Scalability N in {0, 1, 3, 5, 16, 17, 32, 64, 128} with active AW +
 *                 external tracking, shared immutable model, independent instances,
 *                 and serialized shared workspace
 *   - Section 15: Integrated fault injection across all 10 update & tracking stages
 *                 (including resonators 0, N/2, N-1) verifying bit-for-bit memcmp
 *                 rollback of the entire pidr_controller_t + buffers + retry
 */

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

/* 1. Section 3: Exact 7-step audit of last_step_aw_alpha on-demand atomicity */
static void test_last_step_aw_alpha_atomicity(void)
{
    pidr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    cfg.kp = 1.0f;
    cfg.ki = 10.0f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.01f;
    cfg.maximum_dt_s = 0.1f;
    cfg.anti_windup_mode = PIDR_AW_EXPONENTIAL;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    /* Step 1: Valid variable-dt update WITHOUT internal saturation */
    const float dt = 0.005f;
    float out = 0.0f;
    CHECK(pidr_update_variable_dt(&ctrl, 2.0f, 0.0f, dt, &out) == PIDR_OK);
    CHECK(ctrl.diagnostics.saturated == false);
    /* Step 2: Confirm tracking alpha was NOT computed during unsaturated update */
    CHECK(ctrl.last_step_aw_alpha == 0.0f);
    CHECK_NEAR(ctrl.last_step_dt_s, dt, 1e-7f);

    /* Inject integral_state near +FLT_MAX so on-demand alpha (~0.3935) succeeds,
     * correction = alpha * residual is finite, and pidr_aw_apply_integral() overflows! */
    ctrl.integral_state = FLT_MAX * 0.9f;
    pidr_controller_t full_snap = ctrl;

    /* Steps 3-5: External tracking with non-zero residual -> on-demand alpha -> numeric overflow */
    CHECK(pidr_apply_tracking(&ctrl, FLT_MAX * 0.5f) == PIDR_ERR_NUMERIC);

    /* Step 6: ENTIRE pidr_controller_t (including last_step_aw_alpha == 0.0f, flags,
     * sample_id, diagnostics, timing info, PID states) must be bit-for-bit untouched! */
    CHECK(memcmp(&ctrl, &full_snap, sizeof(ctrl)) == 0);
    CHECK(ctrl.last_step_aw_alpha == 0.0f);
    CHECK(ctrl.tracking_applied == false);
    CHECK(ctrl.diagnostics.external_tracking_applied == false);

    /* Step 7: Valid retry on the exact same sample succeeds and commits on-demand alpha */
    ctrl.integral_state = 1.0f;
    const float expected_alpha = -expm1f(-dt / 0.01f);
    CHECK(pidr_apply_tracking_for_sample(&ctrl, pidr_get_sample_id(&ctrl), 0.5f) == PIDR_OK);
    CHECK_NEAR(ctrl.last_step_aw_alpha, expected_alpha, 1e-7f);
    CHECK_NEAR(ctrl.integral_state, 1.0f + expected_alpha * (0.5f - out), 1e-6f);
    CHECK(ctrl.tracking_applied == true);
    CHECK(ctrl.diagnostics.external_tracking_applied == true);
}

/* 2. Section 15: Integrated fault injection across ALL update & tracking stages */
static void test_integrated_fault_injection(void)
{
    const size_t N = 5U;
    pidr_resonator_config_t rcfg[5];
    for (size_t i = 0U; i < N; ++i) {
        rcfg[i].frequency_hz = 60.0f * (float)(i + 1U);
        rcfg[i].kr = 20.0f;
        rcfg[i].damping_hz = 1.0f;
        rcfg[i].phase_lead_rad = (i % 2U == 0U) ? 0.2f : -0.15f;
        rcfg[i].aw_weight = 1.0f;
    }

    pidr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = 10000.0f;
    cfg.kp = 1.0f;
    cfg.ki = 10.0f;
    cfg.kd = 0.001f;
    cfg.derivative_filter_tau_s = 0.002f;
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

    /* Establish valid baseline sample */
    float out = 0.0f;
    CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    uint32_t base_sid = pidr_get_sample_id(&ctrl);
    CHECK(base_sid == 1U);

    /* 2a. Failure in PID core (error overflow: FLT_MAX - (-FLT_MAX)) */
    {
        pidr_controller_t csnap = ctrl;
        pidr_resonator_state_t ssnap[5];
        float dsnap[5];
        memcpy(ssnap, states, sizeof(states));
        memcpy(dsnap, diag_out, sizeof(diag_out));
        float sentinel = 777.0f;
        CHECK(pidr_update(&ctrl, FLT_MAX * 0.8f, -FLT_MAX * 0.8f, &sentinel) == PIDR_ERR_NUMERIC);
        CHECK(memcmp(&ctrl, &csnap, sizeof(ctrl)) == 0);
        CHECK(memcmp(states, ssnap, sizeof(states)) == 0);
        CHECK(memcmp(diag_out, dsnap, sizeof(diag_out)) == 0);
        CHECK(sentinel == 777.0f);
    }

    /* 2b. Failure in resonator core at 0, N/2, N-1 during update */
    const size_t idxs[3] = { 0U, N / 2U, N - 1U };
    for (size_t t = 0U; t < 3U; ++t) {
        size_t idx = idxs[t];
        CHECK(pidr_reset(&ctrl) == PIDR_OK);
        CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
        states[idx].p = FLT_MAX * 0.9f;
        states[idx].q = -FLT_MAX * 0.9f;
        pidr_controller_t csnap = ctrl;
        pidr_resonator_state_t ssnap[5];
        float dsnap[5];
        memcpy(ssnap, states, sizeof(states));
        memcpy(dsnap, diag_out, sizeof(diag_out));
        float sentinel = -555.0f;
        /* p_new + p_prev overflows inside resonator eval */
        CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &sentinel) == PIDR_ERR_NUMERIC);
        CHECK(memcmp(&ctrl, &csnap, sizeof(ctrl)) == 0);
        CHECK(memcmp(states, ssnap, sizeof(states)) == 0);
        CHECK(memcmp(diag_out, dsnap, sizeof(diag_out)) == 0);
        CHECK(sentinel == -555.0f);
    }

    /* 2c. Failure in global sum (integral + resonant_total overflow) */
    {
        CHECK(pidr_reset(&ctrl) == PIDR_OK);
        CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
        ctrl.integral_state = FLT_MAX * 0.7f;
        states[0].p = FLT_MAX * 0.45f; /* finite individually, sum overflows */
        pidr_controller_t csnap = ctrl;
        pidr_resonator_state_t ssnap[5];
        float dsnap[5];
        memcpy(ssnap, states, sizeof(states));
        memcpy(dsnap, diag_out, sizeof(diag_out));
        CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_ERR_NUMERIC);
        CHECK(memcmp(&ctrl, &csnap, sizeof(ctrl)) == 0);
        CHECK(memcmp(states, ssnap, sizeof(states)) == 0);
        CHECK(memcmp(diag_out, dsnap, sizeof(diag_out)) == 0);
    }

    /* 2d. Failure in external tracking (resonators 0, N/2, N-1) preserves internal AW
     *     that was already committed during update, and allows valid retry! */
    for (size_t t = 0U; t < 3U; ++t) {
        size_t idx = idxs[t];
        CHECK(pidr_reset(&ctrl) == PIDR_OK);
        /* Internally saturated update (internal AW committed!) */
        CHECK(pidr_update(&ctrl, 25.0f, 0.0f, &out) == PIDR_OK);
        CHECK(ctrl.diagnostics.saturated == true);
        CHECK(ctrl.diagnostics.aw_correction != 0.0f);

        states[idx].p = FLT_MAX * 0.95f;
        pidr_controller_t csnap = ctrl;
        pidr_resonator_state_t ssnap[5];
        float dsnap[5];
        memcpy(ssnap, states, sizeof(states));
        memcpy(dsnap, diag_out, sizeof(diag_out));

        CHECK(pidr_apply_tracking(&ctrl, FLT_MAX * 0.9f) == PIDR_ERR_NUMERIC);
        /* Internal AW and every single field of ctrl/states/diag_out preserved! */
        CHECK(memcmp(&ctrl, &csnap, sizeof(ctrl)) == 0);
        CHECK(memcmp(states, ssnap, sizeof(states)) == 0);
        CHECK(memcmp(diag_out, dsnap, sizeof(diag_out)) == 0);

        /* Retry with valid actual_output succeeds on same sample */
        CHECK(pidr_apply_tracking_for_sample(&ctrl, pidr_get_sample_id(&ctrl), 5.0f) == PIDR_OK);
        CHECK(ctrl.tracking_applied == true);
    }
}

/* 3. Section 14 & Section 8: Scalability N in {0,1,3,5,16,17,32,64,128} with active AW +
 *    tracking, shared immutable model, 2 independent instances, shared serialized workspace,
 *    AUTO & EXPLICIT weight checks (including multi-decade & zero-gain) */
static void test_scalability_and_distribution_policies(void)
{
    const size_t ns[9] = { 0U, 1U, 3U, 5U, 16U, 17U, 32U, 64U, 128U };
    static pidr_resonator_config_t rcfg[128];
    static pidr_resonator_coeff_t coeffs[128];
    static pidr_resonator_state_t s_a[128], s_b[128], ws_s[128];
    static float d_a[128], ws_o[128];

    for (size_t k = 0U; k < 9U; ++k) {
        const size_t n = ns[k];
        const bool with_phase = (k % 2U == 1U);
        const bool use_explicit = (k % 3U == 2U);
        double kr_sum = 0.0;
        double w_sum = 0.0;

        for (size_t i = 0U; i < n; ++i) {
            rcfg[i].frequency_hz = 50.0f * (float)(i + 1U);
            /* Mix zero-gain branch on last resonator when n >= 5 */
            rcfg[i].kr = (n >= 5U && i == n - 1U) ? 0.0f : (100.0f / (float)(i + 1U));
            rcfg[i].damping_hz = 1.0f;
            rcfg[i].phase_lead_rad = with_phase ? (0.005f * (float)(i + 1U)) : 0.0f;
            rcfg[i].aw_weight = (rcfg[i].kr > 0.0f) ? (float)((i % 4U) + 1U) : 0.0f;
            kr_sum += (double)rcfg[i].kr;
            w_sum += (double)rcfg[i].aw_weight;
        }

        pidr_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.sample_rate_hz = 20000.0f; /* Nyquist = 10 kHz > 128*50 = 6400 Hz */
        cfg.kp = 1.0f;
        cfg.ki = 40.0f;
        cfg.kd = 0.0005f;
        cfg.derivative_filter_tau_s = 0.002f;
        cfg.output_min = -8.0f;
        cfg.output_max = 8.0f;
        cfg.anti_windup_tracking_time_s = 0.005f;
        cfg.resonators = (n > 0U) ? rcfg : NULL;
        cfg.resonator_count = n;
        cfg.aw_weight_mode = use_explicit ? PIDR_AW_WEIGHTS_EXPLICIT : PIDR_AW_WEIGHTS_AUTO;
        cfg.aw_weight_i = use_explicit ? 2.0f : 0.0f;
        w_sum += 2.0;

        pidr_model_storage_t mstor = { coeffs, n };
        pidr_model_t model;
        CHECK(pidr_prepare(&model, &cfg, (n > 0U) ? &mstor : NULL) == PIDR_OK);
        CHECK(model.aw_enabled == true);

        /* Verify normalized weight sum == 1.0 */
        double total_w = (double)model.aw_weight_i;
        for (size_t i = 0U; i < n; ++i) {
            double wj = hypot((double)coeffs[i].track_p, (double)coeffs[i].track_q);
            total_w += wj;
            if (rcfg[i].kr == 0.0f) {
                CHECK(coeffs[i].track_p == 0.0f && coeffs[i].track_q == 0.0f);
            }
        }
        CHECK_NEAR(total_w, 1.0, 2e-5);
        if (!use_explicit && n > 0U && kr_sum > 0.0) {
            CHECK_NEAR(model.aw_weight_i, 0.5f, 1e-6f);
        } else if (use_explicit) {
            CHECK_NEAR(model.aw_weight_i, (float)(2.0 / w_sum), 1e-5f);
        }

        /* Share immutable model AND serialized workspace across 2 independent instances:
         * Instance A has optional diagnostics enabled; Instance B omits them. */
        pidr_instance_storage_t is_a = { s_a, n, d_a, n };
        pidr_instance_storage_t is_b = { s_b, n, NULL, 0U };
        pidr_workspace_t ws = { ws_s, ws_o, n };
        pidr_controller_t ctrl_a, ctrl_b;
        CHECK(pidr_init(&ctrl_a, &model, (n > 0U) ? &is_a : NULL, (n > 0U) ? &ws : NULL) == PIDR_OK);
        CHECK(pidr_init(&ctrl_b, &model, (n > 0U) ? &is_b : NULL, (n > 0U) ? &ws : NULL) == PIDR_OK);

        for (int step = 0; step < 30; ++step) {
            float ua = 0.0f, ub = 0.0f;
            /* Different inputs to prove complete state independence */
            CHECK(pidr_update(&ctrl_a, 15.0f, 0.0f, &ua) == PIDR_OK);
            CHECK(pidr_apply_tracking_for_sample(&ctrl_a, pidr_get_sample_id(&ctrl_a), 4.0f) == PIDR_OK);

            CHECK(pidr_update(&ctrl_b, -12.0f, 0.0f, &ub) == PIDR_OK);
            CHECK(pidr_apply_tracking_for_sample(&ctrl_b, pidr_get_sample_id(&ctrl_b), -3.0f) == PIDR_OK);

            CHECK(isfinite(ua) && isfinite(ub));
            CHECK(ua != ub);
        }
        if (n >= 5U) {
            /* Zero-gain last resonator stayed strictly (0, 0) in both instances */
            CHECK(s_a[n - 1U].p == 0.0f && s_a[n - 1U].q == 0.0f);
            CHECK(s_b[n - 1U].p == 0.0f && s_b[n - 1U].q == 0.0f);
        }
    }
}

int main(void)
{
    printf("=== Phase 6D Integrated Faults, Distribution & Scalability Suite ===\n");
    test_last_step_aw_alpha_atomicity();
    test_integrated_fault_injection();
    test_scalability_and_distribution_policies();

    if (g_failures == 0) {
        printf("PASS: test_phase6d_integrated_faults_scalability (%d checks)\n", g_checks);
        return 0;
    }
    fprintf(stderr, "FAIL: test_phase6d_integrated_faults_scalability (%d failures)\n", g_failures);
    return 1;
}
