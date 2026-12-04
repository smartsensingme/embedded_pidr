/*
 * Phase 2 Unit Test Suite: Architecture, API, Memory Contracts, and Lifecycle.
 * Uses CHECK() (never assert()) so all checks remain active in Debug and Release.
 */

#include "embedded_pidr.h"
#include "esp_pid.h"
#include "esp_pr.h"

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

static pidr_config_t make_pure_pid_cfg(void) {
    return (pidr_config_t){
        .sample_rate_hz = 1000.0f,
        .kp = 1.0f,
        .ki = 5.0f,
        .kd = 0.01f,
        .derivative_filter_tau_s = 0.02f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.05f,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };
}

static int test_pure_pid_zero_resonators(void) {
    pidr_config_t cfg = make_pure_pid_cfg();
    pidr_model_t model;
    pidr_controller_t ctrl;

    /* N == 0: NULL storage and NULL workspace are valid */
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_validate_model(&model) == PIDR_OK);
    CHECK(model.resonator_count == 0U);
    CHECK(model.coeffs == NULL);
    CHECK(model.exec_path == PIDR_PATH_PID);

    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(ctrl.initialized);
    CHECK(ctrl.states == NULL);
    CHECK(ctrl.diag_resonator_outputs == NULL);
    CHECK(ctrl.workspace == NULL);
    CHECK(pidr_get_sample_id(&ctrl) == 0U);

    /* Diagnostics work with NULL resonator_outputs */
    pidr_diagnostics_t diag;
    CHECK(pidr_get_diagnostics(&ctrl, &diag, NULL, 0U) == PIDR_OK);
    CHECK(diag.sample_id == 0U);

    /* Pure P, PI, NONE path selection */
    cfg.ki = 0.0f;
    cfg.kd = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_P);

    cfg.ki = 2.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_PI);

    cfg.kp = 0.0f;
    cfg.ki = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_NONE);

    /* Variable dt is valid for N == 0 */
    cfg = make_pure_pid_cfg();
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.timing_mode == PIDR_TIMING_VARIABLE);

    /* Reset and invalidation */
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    ctrl.integral_state = 12.3f;
    ctrl.sample_id = 7U;
    ctrl.has_valid_sample = true;
    CHECK(pidr_get_sample_id(&ctrl) == 7U);
    CHECK(pidr_reset(&ctrl) == PIDR_OK);
    CHECK(ctrl.integral_state == 0.0f && ctrl.sample_id == 0U && !ctrl.has_valid_sample);

    CHECK(pidr_invalidate_controller(&ctrl) == PIDR_OK);
    CHECK(!ctrl.initialized);
    CHECK(pidr_reset(&ctrl) == PIDR_ERR_INVALID_STATE);

    CHECK(pidr_invalidate_model(&model) == PIDR_OK);
    CHECK(pidr_validate_model(&model) == PIDR_ERR_INVALID_STATE);
    return 0;
}

static int test_capacities_overflow_aliasing_and_atomicity(void) {
    /* 1 resonator + exact, excess, insufficient, zero capacity, overflow, aliasing */
    const pidr_resonator_config_t res1[1] = {
        {.frequency_hz = 60.0f, .kr = 100.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.25f}
    };
    pidr_config_t cfg = make_pure_pid_cfg();
    cfg.sample_rate_hz = 10000.0f;
    cfg.ki = 0.0f;
    cfg.kd = 0.0f;
    cfg.resonators = res1;
    cfg.resonator_count = 1U;

    pidr_resonator_coeff_t coeffs[4];
    pidr_model_t model;

    /* Null checks */
    CHECK(pidr_prepare(NULL, &cfg, NULL) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_prepare(&model, NULL, NULL) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_ERR_INVALID_ARG);

    /* Zero capacity & insufficient capacity */
    const pidr_model_storage_t zero_ms = {coeffs, 0U};
    CHECK(pidr_prepare(&model, &cfg, &zero_ms) == PIDR_ERR_INSUFFICIENT_CAPACITY);

    /* Size overflow in capacity */
    const pidr_model_storage_t ovf_ms = {
        coeffs, (SIZE_MAX / sizeof(pidr_resonator_coeff_t)) + 1U
    };
    CHECK(pidr_prepare(&model, &cfg, &ovf_ms) == PIDR_ERR_INVALID_ARG);

    /* Variable dt with resonators must be rejected as unsupported */
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    const pidr_model_storage_t exact_ms = {coeffs, 1U};
    CHECK(pidr_prepare(&model, &cfg, &exact_ms) == PIDR_ERR_UNSUPPORTED);
    cfg.timing_mode = PIDR_TIMING_FIXED;

    /* Valid prepare with exact capacity, then excess capacity */
    CHECK(pidr_prepare(&model, &cfg, &exact_ms) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_PR_PHASE);

    const pidr_model_storage_t excess_ms = {coeffs, 4U};
    CHECK(pidr_prepare(&model, &cfg, &excess_ms) == PIDR_OK);
    CHECK(model.coeffs_capacity == 4U && model.resonator_count == 1U);

    /* Failure atomicity on prepare: bad config must leave model and coeffs untouched */
    coeffs[0].k1 = 123.45f;
    const pidr_model_t model_snap = model;
    pidr_config_t bad_cfg = cfg;
    bad_cfg.output_min = 10.0f;
    bad_cfg.output_max = 10.0f;
    CHECK(pidr_prepare(&model, &bad_cfg, &excess_ms) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(&model, &model_snap, sizeof(model)) == 0);
    CHECK(coeffs[0].k1 == 123.45f);

    /* Instance storage & workspace validations */
    pidr_resonator_state_t states[2];
    pidr_resonator_state_t ws_states[2];
    float diag_out[2];
    float ws_out[2];
    pidr_controller_t ctrl;

    /* Missing states buffer */
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_ERR_INVALID_ARG);

    /* Insufficient state capacity */
    const pidr_instance_storage_t bad_is = {states, 0U, NULL, 0U};
    CHECK(pidr_init(&ctrl, &model, &bad_is, NULL) == PIDR_ERR_INSUFFICIENT_CAPACITY);

    /* Optional diagnostics omitted (diag_resonator_outputs == NULL) */
    const pidr_instance_storage_t no_diag_is = {states, 1U, NULL, 0U};
    pidr_workspace_t ws_no_diag = {ws_states, NULL, 1U};
    CHECK(pidr_init(&ctrl, &model, &no_diag_is, &ws_no_diag) == PIDR_OK);
    pidr_diagnostics_t diag;
    float out_copy[1];
    CHECK(pidr_get_diagnostics(&ctrl, &diag, NULL, 0U) == PIDR_OK);
    CHECK(pidr_get_diagnostics(&ctrl, &diag, out_copy, 1U) == PIDR_ERR_UNSUPPORTED);

    /* Aliasing rejection: workspace->candidate_states == inst->states */
    pidr_workspace_t alias_ws = {states, NULL, 1U};
    const pidr_controller_t ctrl_snap = ctrl;
    CHECK(pidr_attach_workspace(&ctrl, &alias_ws) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(&ctrl, &ctrl_snap, sizeof(ctrl)) == 0);

    /* With diagnostics enabled, workspace must supply candidate_outputs */
    const pidr_instance_storage_t with_diag_is = {states, 1U, diag_out, 1U};
    CHECK(pidr_init(&ctrl, &model, &with_diag_is, &ws_no_diag) == PIDR_ERR_INVALID_ARG);

    pidr_workspace_t full_ws = {ws_states, ws_out, 1U};
    CHECK(pidr_init(&ctrl, &model, &with_diag_is, &full_ws) == PIDR_OK);
    CHECK(pidr_get_diagnostics(&ctrl, &diag, out_copy, 0U) == PIDR_ERR_INSUFFICIENT_CAPACITY);
    CHECK(pidr_get_diagnostics(&ctrl, &diag, diag_out, 1U) == PIDR_ERR_INVALID_ARG); /* aliasing */
    CHECK(pidr_get_diagnostics(&ctrl, &diag, out_copy, 1U) == PIDR_OK);
    return 0;
}

static int test_above_16_resonators_shared_model_and_workspace(void) {
    /* Test 64 resonators (>16) with shared model, 2 independent instances, serialized workspace */
    enum { N = 64 };
    static pidr_resonator_config_t res_cfg[N];
    static unsigned orders[N];
    static float kr[N];
    static float damp[N];
    static float phi[N];

    for (size_t i = 0U; i < N; ++i) {
        orders[i] = (unsigned)(i + 1U);
        kr[i] = 10.0f;
        damp[i] = 1.0f;
        phi[i] = 0.0f;
    }

    /* Two-pass atomicity check on pidr_make_harmonics */
    res_cfg[0].frequency_hz = 999.0f;
    orders[N - 1] = 0U; /* invalid last entry */
    CHECK(pidr_make_harmonics(res_cfg, N, 50.0f, orders, kr, damp, phi, NULL) ==
          PIDR_ERR_INVALID_ARG);
    CHECK(res_cfg[0].frequency_hz == 999.0f);

    orders[N - 1] = (unsigned)N;
    CHECK(pidr_make_harmonics(res_cfg, N, 50.0f, orders, kr, damp, NULL, NULL) == PIDR_OK);
    CHECK(res_cfg[N - 1].frequency_hz == 50.0f * (float)N);

    static pidr_resonator_coeff_t coeffs[N];
    static pidr_resonator_state_t states_a[N];
    static pidr_resonator_state_t states_b[N];
    static pidr_resonator_state_t ws_states[N];

    const pidr_config_t cfg = {
        .sample_rate_hz = 20000.0f, /* Nyquist = 10 kHz > 64*50 = 3200 Hz */
        .kp = 1.0f, .ki = 2.0f, .kd = 0.0f,
        .output_min = -10.0f, .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.01f,
        .resonators = res_cfg,
        .resonator_count = N,
    };
    const pidr_model_storage_t ms = {coeffs, N};
    pidr_model_t model;
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
    CHECK(model.resonator_count == N);
    CHECK(model.exec_path == PIDR_PATH_PIDR_NO_PHASE);

    /* Two independent instances sharing the same immutable model and one serialized workspace */
    const pidr_instance_storage_t is_a = {states_a, N, NULL, 0U};
    const pidr_instance_storage_t is_b = {states_b, N, NULL, 0U};
    pidr_workspace_t shared_ws = {ws_states, NULL, N};
    pidr_controller_t ctrl_a, ctrl_b;
    CHECK(pidr_init(&ctrl_a, &model, &is_a, &shared_ws) == PIDR_OK);
    CHECK(pidr_init(&ctrl_b, &model, &is_b, &shared_ws) == PIDR_OK);

    /* Mutating instance A state must not affect instance B */
    ctrl_a.states[63].p = 7.5f;
    CHECK(ctrl_b.states[63].p == 0.0f);
    CHECK(pidr_reset(&ctrl_a) == PIDR_OK);
    CHECK(ctrl_a.states[63].p == 0.0f);

    /* Convenience macro smoke test */
    PIDR_DECLARE_RESONATOR_BUFFERS(demo, 3);
    CHECK(demo_model_storage.capacity == 3U);
    CHECK(demo_instance_storage.state_capacity == 3U);
    CHECK(demo_workspace.capacity == 3U);
    return 0;
}

static void print_memory_table(void) {
    const size_t counts[] = {0U, 1U, 3U, 5U, 16U, 32U, 64U};
    printf("=== Host Memory Footprint (sizeof on %zu-bit pointers) ===\n",
           sizeof(void *) * 8U);
    printf("sizeof(pidr_model_t)           = %zu B\n", sizeof(pidr_model_t));
    printf("sizeof(pidr_controller_t)      = %zu B\n", sizeof(pidr_controller_t));
    printf("sizeof(pidr_workspace_t)       = %zu B\n", sizeof(pidr_workspace_t));
    printf("sizeof(pidr_diagnostics_t)     = %zu B\n", sizeof(pidr_diagnostics_t));
    printf("sizeof(pidr_resonator_coeff_t) = %zu B\n", sizeof(pidr_resonator_coeff_t));
    printf("sizeof(pidr_resonator_state_t) = %zu B\n", sizeof(pidr_resonator_state_t));
    printf("Reference esp_pid_t            = %zu B\n", sizeof(esp_pid_t));
    printf("Reference esp_pr_model_t       = %zu B\n", sizeof(esp_pr_model_t));
    printf("Reference esp_pr_t             = %zu B\n", sizeof(esp_pr_t));
    printf("|  N | Model(B) | Inst_NoDiag(B) | Inst_WithDiag(B) | WS_NoDiag(B) | WS_WithDiag(B) |\n");
    for (size_t i = 0U; i < sizeof(counts) / sizeof(counts[0]); ++i) {
        const size_t n = counts[i];
        const size_t m_sz = sizeof(pidr_model_t) + n * sizeof(pidr_resonator_coeff_t);
        const size_t i_nd = sizeof(pidr_controller_t) + n * sizeof(pidr_resonator_state_t);
        const size_t i_wd = i_nd + n * sizeof(float);
        const size_t w_nd = (n == 0U) ? 0U : (sizeof(pidr_workspace_t) + n * sizeof(pidr_resonator_state_t));
        const size_t w_wd = (n == 0U) ? 0U : (w_nd + n * sizeof(float));
        printf("| %2zu | %8zu | %14zu | %16zu | %12zu | %14zu |\n",
               n, m_sz, i_nd, i_wd, w_nd, w_wd);
    }
}

int main(void) {
    if (test_pure_pid_zero_resonators() != 0) {
        return 1;
    }
    if (test_capacities_overflow_aliasing_and_atomicity() != 0) {
        return 1;
    }
    if (test_above_16_resonators_shared_model_and_workspace() != 0) {
        return 1;
    }
    print_memory_table();
    printf("[test_phase2_memory_lifecycle] PASS (%d checks)\n", g_checks);
    return 0;
}
