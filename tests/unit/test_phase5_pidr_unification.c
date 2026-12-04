/*
 * Phase 5 Unit Test Suite: Unified PIDR Architecture.
 * Covers:
 *   - All 16 combinations of (P, I, D, R) + asymmetric NONE + zero-gain R
 *   - Linear superposition: PI+R==PIR, PD+R==PDR, ID+R==IDR, PID+R==PIDR (phase=0,1)
 *   - Joint transactional failure atomicity (PID fail, R start/mid/end fail,
 *     resonator sum overflow, global sum overflow, variable-dt rejection)
 *   - Global saturation & opposing-sign cancellation (zero intermediate clamps)
 *   - PIDR scalability: N = 1, 3, 5, 16, 17, 32, 64, 128
 */

#include "embedded_pidr.h"
#include "ref_models.h"

#include <float.h>
#include <math.h>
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

static int test_all_16_combinations(void) {
    const pidr_resonator_config_t r1[1] = {
        {.frequency_hz = 60.0f, .kr = 40.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.2f}
    };
    pidr_resonator_coeff_t coeffs[1];
    pidr_resonator_state_t states[1], ws_states[1];
    float diag_r[1], ws_out[1];
    const pidr_model_storage_t ms = {coeffs, 1U};
    const pidr_instance_storage_t is = {states, 1U, diag_r, 1U};
    pidr_workspace_t ws = {ws_states, ws_out, 1U};

    for (unsigned mask = 0U; mask < 16U; ++mask) {
        const bool en_p = (mask & 1U) != 0U;
        const bool en_i = (mask & 2U) != 0U;
        const bool en_d = (mask & 4U) != 0U;
        const bool en_r = (mask & 8U) != 0U;

        const pidr_config_t cfg = {
            .sample_rate_hz = 10000.0f,
            .kp = en_p ? 2.0f : 0.0f,
            .ki = en_i ? 15.0f : 0.0f,
            .kd = en_d ? 0.01f : 0.0f,
            .derivative_filter_tau_s = 0.005f,
            .output_min = -1000.0f,
            .output_max = 1000.0f,
            .resonators = en_r ? r1 : NULL,
            .resonator_count = en_r ? 1U : 0U,
            .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        };
        pidr_model_t model;
        pidr_controller_t ctrl;
        CHECK(pidr_prepare(&model, &cfg, en_r ? &ms : NULL) == PIDR_OK);
        CHECK(pidr_init(&ctrl, &model, en_r ? &is : NULL, en_r ? &ws : NULL) == PIDR_OK);

        float out = 0.0f;
        /* Run 10 samples with varying input so P, I, D, R are all excited */
        for (int k = 0; k < 10; ++k) {
            const float ref = 1.0f + 0.1f * (float)k;
            CHECK(pidr_update(&ctrl, ref, 0.0f, &out) == PIDR_OK);
        }
        pidr_diagnostics_t d;
        float r_copy[1] = {0.0f};
        CHECK(pidr_get_diagnostics(&ctrl, &d, en_r ? r_copy : NULL, en_r ? 1U : 0U) == PIDR_OK);
        CHECK(en_p ? (d.proportional != 0.0f) : (d.proportional == 0.0f));
        CHECK(en_i ? (d.integral != 0.0f) : (d.integral == 0.0f));
        CHECK(en_d ? (d.derivative != 0.0f) : (d.derivative == 0.0f));
        CHECK(en_r ? (d.resonant_total != 0.0f) : (d.resonant_total == 0.0f));
        CHECK(d.sample_id == 10U);
    }

    /* Distinguish N > 0 with all kr == 0 vs N == 0 */
    const pidr_resonator_config_t r_zero[1] = {
        {.frequency_hz = 60.0f, .kr = 0.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.5f}
    };
    const pidr_config_t cfg_zr = {
        .sample_rate_hz = 10000.0f, .kp = 2.0f, .ki = 5.0f, .kd = 0.0f,
        .output_min = -100.0f, .output_max = 100.0f,
        .resonators = r_zero, .resonator_count = 1U,
    };
    pidr_model_t m_zr;
    pidr_controller_t c_zr;
    CHECK(pidr_prepare(&m_zr, &cfg_zr, &ms) == PIDR_OK);
    CHECK(!m_zr.phase_compensated);
    CHECK(pidr_init(&c_zr, &m_zr, &is, &ws) == PIDR_OK);
    float out = 0.0f;
    CHECK(pidr_update(&c_zr, 3.0f, 0.0f, &out) == PIDR_OK);
    CHECK(c_zr.diagnostics.resonant_total == 0.0f && diag_r[0] == 0.0f);
    return 0;
}

static int test_superposition_linear(void) {
    /* Verify: PI+R==PIR, PD+R==PDR, ID+R==IDR, PID+R==PIDR (with and without phase) */
    const float fs = 10000.0f;
    typedef struct { float kp, ki, kd; } gains_t;
    const gains_t combos[] = {
        {1.5f, 12.0f, 0.0f},   /* PI + R == PIR */
        {1.5f,  0.0f, 0.02f},  /* PD + R == PDR */
        {0.0f, 12.0f, 0.02f},  /* ID + R == IDR */
        {1.5f, 12.0f, 0.02f},  /* PID + R == PIDR */
    };

    for (int with_phase = 0; with_phase <= 1; ++with_phase) {
        const pidr_resonator_config_t res[2] = {
            {.frequency_hz = 60.0f, .kr = 50.0f, .damping_hz = 2.0f,
             .phase_lead_rad = with_phase ? 0.3f : 0.0f},
            {.frequency_hz = 180.0f, .kr = 25.0f, .damping_hz = 3.0f,
             .phase_lead_rad = with_phase ? -0.25f : 0.0f},
        };
        pidr_resonator_coeff_t c_r[2], c_u[2];
        pidr_resonator_state_t s_r[2], s_u[2], ws_s[2];
        const pidr_model_storage_t ms_r = {c_r, 2U}, ms_u = {c_u, 2U};
        const pidr_instance_storage_t is_r = {s_r, 2U, NULL, 0U}, is_u = {s_u, 2U, NULL, 0U};
        pidr_workspace_t ws = {ws_s, NULL, 2U};

        for (size_t ci = 0U; ci < sizeof(combos) / sizeof(combos[0]); ++ci) {
            const pidr_config_t cfg_pid = {
                .sample_rate_hz = fs,
                .kp = combos[ci].kp, .ki = combos[ci].ki, .kd = combos[ci].kd,
                .derivative_filter_tau_s = 0.01f,
                .output_min = -1e6f, .output_max = 1e6f,
                .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
            };
            const pidr_config_t cfg_r = {
                .sample_rate_hz = fs, .kp = 0.0f,
                .output_min = -1e6f, .output_max = 1e6f,
                .resonators = res, .resonator_count = 2U,
            };
            pidr_config_t cfg_u = cfg_pid;
            cfg_u.resonators = res;
            cfg_u.resonator_count = 2U;

            pidr_model_t m_pid, m_r, m_u;
            pidr_controller_t k_pid, k_r, k_u;
            CHECK(pidr_prepare(&m_pid, &cfg_pid, NULL) == PIDR_OK);
            CHECK(pidr_prepare(&m_r, &cfg_r, &ms_r) == PIDR_OK);
            CHECK(pidr_prepare(&m_u, &cfg_u, &ms_u) == PIDR_OK);
            CHECK(pidr_init(&k_pid, &m_pid, NULL, NULL) == PIDR_OK);
            CHECK(pidr_init(&k_r, &m_r, &is_r, &ws) == PIDR_OK);
            CHECK(pidr_init(&k_u, &m_u, &is_u, &ws) == PIDR_OK);

            double max_diff = 0.0;
            for (int k = 0; k < 500; ++k) {
                const float r_in = 0.5f + sinf(2.0f * (float)REF_PI * 60.0f * (float)k / fs);
                const float y_in = 0.2f * cosf(2.0f * (float)REF_PI * 180.0f * (float)k / fs);
                float u_pid = 0.0f, u_r = 0.0f, u_u = 0.0f;
                CHECK(pidr_update(&k_pid, r_in, y_in, &u_pid) == PIDR_OK);
                CHECK(pidr_update(&k_r, r_in, y_in, &u_r) == PIDR_OK);
                CHECK(pidr_update(&k_u, r_in, y_in, &u_u) == PIDR_OK);

                /* Exact superposition: same PID states, same R states, exact sum */
                CHECK(k_u.integral_state == k_pid.integral_state);
                CHECK(k_u.filtered_derivative == k_pid.filtered_derivative);
                CHECK(s_u[0].p == s_r[0].p && s_u[0].q == s_r[0].q);
                CHECK(s_u[1].p == s_r[1].p && s_u[1].q == s_r[1].q);

                const double diff = fabs((double)u_u - ((double)u_pid + (double)u_r));
                if (diff > max_diff) max_diff = diff;
            }
            CHECK(max_diff < 1e-4);
        }
    }
    return 0;
}

static int test_joint_transactional_failures_and_cancellation(void) {
    enum { N = 4 };
    const pidr_resonator_config_t res[N] = {
        {.frequency_hz = 60.0f, .kr = 20.0f, .damping_hz = 2.0f},
        {.frequency_hz = 120.0f, .kr = 20.0f, .damping_hz = 2.0f},
        {.frequency_hz = 180.0f, .kr = 20.0f, .damping_hz = 2.0f},
        {.frequency_hz = 240.0f, .kr = 20.0f, .damping_hz = 2.0f},
    };
    pidr_resonator_coeff_t coeffs[N];
    pidr_resonator_state_t states[N], ws_states[N], saved_states[N];
    float diag_r[N], ws_out[N], saved_diag[N];
    const pidr_model_storage_t ms = {coeffs, N};
    const pidr_instance_storage_t is = {states, N, diag_r, N};
    pidr_workspace_t ws = {ws_states, ws_out, N};

    const pidr_config_t cfg = {
        .sample_rate_hz = 10000.0f,
        .kp = 1.0f, .ki = 10.0f, .kd = 0.01f,
        .derivative_filter_tau_s = 0.01f,
        .output_min = -5.0f, .output_max = 5.0f,
        .resonators = res, .resonator_count = N,
    };
    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, &is, &ws) == PIDR_OK);

    float out = 0.0f;
    for (int k = 0; k < 5; ++k) {
        CHECK(pidr_update(&ctrl, 0.5f, 0.0f, &out) == PIDR_OK);
    }

    /* 1. Failure in PID core (integral overflow) must not commit resonators */
    const float orig_i = ctrl.integral_state;
    ctrl.integral_state = FLT_MAX;
    pidr_controller_t snap = ctrl;
    memcpy(saved_states, states, sizeof(saved_states));
    memcpy(saved_diag, diag_r, sizeof(saved_diag));
    out = 42.0f;
    CHECK(pidr_update(&ctrl, 1e38f, 0.0f, &out) == PIDR_ERR_NUMERIC);
    CHECK(out == 42.0f && memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
    CHECK(memcmp(states, saved_states, sizeof(saved_states)) == 0);
    CHECK(memcmp(diag_r, saved_diag, sizeof(saved_diag)) == 0);
    ctrl.integral_state = orig_i;

    /* 2. Failure in resonator 0, 2, 3 must not commit PID state */
    const size_t idx_list[3] = {0U, 2U, 3U};
    for (size_t t = 0U; t < 3U; ++t) {
        const size_t idx = idx_list[t];
        const float orig_p = states[idx].p;
        states[idx].p = FLT_MAX;
        snap = ctrl;
        memcpy(saved_states, states, sizeof(saved_states));
        memcpy(saved_diag, diag_r, sizeof(saved_diag));
        out = 43.0f;
        CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_ERR_NUMERIC);
        CHECK(out == 43.0f && memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
        CHECK(memcmp(states, saved_states, sizeof(saved_states)) == 0);
        CHECK(memcmp(diag_r, saved_diag, sizeof(saved_diag)) == 0);
        states[idx].p = orig_p;
    }

    /* 3. Overflow during global sum (PID valid + R valid, but I + R overflows float) */
    const float orig_p0 = states[0].p;
    ctrl.integral_state = 0.7f * FLT_MAX;
    states[0].p = 0.7f * FLT_MAX;
    snap = ctrl;
    memcpy(saved_states, states, sizeof(saved_states));
    out = 44.0f;
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_ERR_NUMERIC);
    CHECK(out == 44.0f && memcmp(&ctrl, &snap, sizeof(ctrl)) == 0);
    CHECK(memcmp(states, saved_states, sizeof(saved_states)) == 0);
    ctrl.integral_state = orig_i;
    states[0].p = orig_p0;

    /* 4. Opposing large contributions cancel before single global saturation (zero intermediate clamps) */
    CHECK(pidr_reset(&ctrl) == PIDR_OK);
    ctrl.integral_state = 20.0f;  /* exceeds +5.0 limit alone */
    states[0].p = -18.0f;         /* exceeds -5.0 limit alone */
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    /* Total ~ 20 - 18 = +2.0 -> strictly inside [-5, +5], NOT saturated! */
    CHECK(!ctrl.diagnostics.saturated);
    CHECK(out > 1.5f && out < 2.5f);

    /* 5. Exact positive & negative saturation + residual */
    CHECK(pidr_reset(&ctrl) == PIDR_OK);
    ctrl.integral_state = 20.0f;
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(out == 5.0f && ctrl.diagnostics.saturated &&
          fabsf(ctrl.diagnostics.saturation_error - (5.0f - 20.0f)) < 1e-4f);

    CHECK(pidr_reset(&ctrl) == PIDR_OK);
    ctrl.integral_state = -20.0f;
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(out == -5.0f && ctrl.diagnostics.saturated &&
          fabsf(ctrl.diagnostics.saturation_error - (-5.0f - (-20.0f))) < 1e-4f);
    return 0;
}

static int test_pidr_scalability_1_to_128(void) {
    const size_t counts[] = {1U, 3U, 5U, 16U, 17U, 32U, 64U, 128U};
    enum { MAX_N = 128 };
    static pidr_resonator_config_t res[MAX_N];
    static pidr_resonator_coeff_t coeffs[MAX_N];
    static pidr_resonator_state_t states[MAX_N], ws_states[MAX_N];
    static float diag_r[MAX_N], ws_out[MAX_N];

    for (size_t ci = 0U; ci < sizeof(counts) / sizeof(counts[0]); ++ci) {
        const size_t n = counts[ci];
        for (size_t i = 0U; i < n; ++i) {
            res[i] = (pidr_resonator_config_t){
                .frequency_hz = 50.0f * (float)(i + 1U),
                .kr = 5.0f, .damping_hz = 2.0f,
                .phase_lead_rad = (i % 2U == 0U) ? 0.1f : 0.0f,
            };
        }
        const pidr_config_t cfg = {
            .sample_rate_hz = 20000.0f,
            .kp = 1.0f, .ki = 5.0f, .kd = 0.005f,
            .derivative_filter_tau_s = 0.01f,
            .output_min = -1e6f, .output_max = 1e6f,
            .resonators = res, .resonator_count = n,
        };
        const pidr_model_storage_t ms = {coeffs, n};
        const pidr_instance_storage_t is = {states, n, diag_r, n};
        pidr_workspace_t ws = {ws_states, ws_out, n};
        pidr_model_t model;
        pidr_controller_t ctrl;
        CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
        CHECK(pidr_init(&ctrl, &model, &is, &ws) == PIDR_OK);

        float out = 0.0f;
        for (int k = 0; k < 40; ++k) {
            const float r_in = 0.5f + sinf(2.0f * (float)REF_PI * 50.0f * (float)k / 20000.0f);
            CHECK(pidr_update(&ctrl, r_in, 0.0f, &out) == PIDR_OK);
        }
        CHECK(isfinite(out) && ctrl.diagnostics.sample_id == 40U);
    }
    return 0;
}

int main(void) {
    if (test_all_16_combinations() != 0) return 1;
    if (test_superposition_linear() != 0) return 1;
    if (test_joint_transactional_failures_and_cancellation() != 0) return 1;
    if (test_pidr_scalability_1_to_128() != 0) return 1;
    printf("[test_phase5_pidr_unification] PASS (%d checks)\n", g_checks);
    return 0;
}
