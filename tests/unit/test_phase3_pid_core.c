/*
 * Phase 3 Unit Test Suite: Portable PID Core (P, I, D, PI, PD, ID, PID, NONE).
 * Uses CHECK() so all checks remain active in Debug and Release builds.
 */

#include "embedded_pidr.h"

#include <float.h>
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

static pidr_config_t base_fixed_cfg(float kp, float ki, float kd, float tau) {
    return (pidr_config_t){
        .sample_rate_hz = 1000.0f,
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .derivative_filter_tau_s = tau,
        .output_min = -100.0f,
        .output_max = 100.0f,
        .anti_windup_tracking_time_s = 0.0f,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
    };
}

static int test_all_pid_combinations_and_zero_gains(void) {
    pidr_model_t model;
    pidr_controller_t ctrl;
    pidr_diagnostics_t diag;
    float out = 0.0f;

    /* 1. NONE (all gains 0) */
    pidr_config_t cfg = base_fixed_cfg(0.0f, 0.0f, 0.0f, 0.0f);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_NONE);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 10.0f, 2.0f, &out) == PIDR_OK);
    CHECK(out == 0.0f && ctrl.integral_state == 0.0f && ctrl.filtered_derivative == 0.0f);

    /* NONE with asymmetric positive limits clamps 0 to output_min */
    cfg.output_min = 5.0f;
    cfg.output_max = 20.0f;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 10.0f, 2.0f, &out) == PIDR_OK);
    CHECK(out == 5.0f);

    /* 2. Pure P */
    cfg = base_fixed_cfg(3.0f, 0.0f, 0.0f, 0.0f);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_P);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 10.0f, 4.0f, &out) == PIDR_OK);
    CHECK(fabsf(out - 18.0f) < 1e-6f);
    CHECK(ctrl.integral_state == 0.0f && ctrl.filtered_derivative == 0.0f);

    /* 3. Pure I */
    cfg = base_fixed_cfg(0.0f, 10.0f, 0.0f, 0.0f);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_PI);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    for (int k = 0; k < 100; ++k) {
        CHECK(pidr_update(&ctrl, 2.0f, 0.0f, &out) == PIDR_OK);
    }
    /* I = 10 * 2 * 0.1 = 2.0 */
    CHECK(fabsf(out - 2.0f) < 1e-5f);
    CHECK(ctrl.filtered_derivative == 0.0f);

    /* 4. Pure D (unfiltered, ramp input -> constant derivative) */
    cfg = base_fixed_cfg(0.0f, 0.0f, 0.5f, 0.0f);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_PID);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(out == 0.0f); /* first sample produces no derivative impulse */
    CHECK(pidr_update(&ctrl, 0.004f, 0.0f, &out) == PIDR_OK);
    /* de/dt = 0.004 / 0.001 = 4.0; D = 0.5 * 4.0 = 2.0 */
    CHECK(fabsf(out - 2.0f) < 1e-5f);
    CHECK(ctrl.integral_state == 0.0f);

    /* 5. PI (must not touch derivative filter) */
    cfg = base_fixed_cfg(1.5f, 10.0f, 0.0f, 0.05f);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(model.exec_path == PIDR_PATH_PI);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 4.0f, 0.0f, &out) == PIDR_OK);
    CHECK(fabsf(out - (6.0f + 0.04f)) < 1e-6f);
    CHECK(ctrl.filtered_derivative == 0.0f);

    /* 6. PD (must not touch integral state) */
    cfg = base_fixed_cfg(2.0f, 0.0f, 0.1f, 0.01f);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    CHECK(ctrl.integral_state == 0.0f);
    CHECK(out > 2.0f);

    /* 7. ID (kp == 0, ki != 0, kd != 0) */
    cfg = base_fixed_cfg(0.0f, 5.0f, 0.1f, 0.01f);
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_get_diagnostics(&ctrl, &diag, NULL, 0U) == PIDR_OK);
    CHECK(diag.proportional == 0.0f && diag.integral > 0.0f && diag.derivative > 0.0f);

    /* 8. PID with derivative on measurement: no kick on reference step, reacts on measurement step */
    cfg = base_fixed_cfg(1.0f, 2.0f, 0.2f, 0.01f);
    cfg.derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 10.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_get_diagnostics(&ctrl, &diag, NULL, 0U) == PIDR_OK);
    CHECK(diag.derivative == 0.0f); /* zero derivative kick on reference step */
    CHECK(pidr_update(&ctrl, 10.0f, 1.0f, &out) == PIDR_OK);
    CHECK(pidr_get_diagnostics(&ctrl, &diag, NULL, 0U) == PIDR_OK);
    CHECK(diag.derivative < 0.0f); /* negated measurement derivative */

    return 0;
}

static int test_variable_dt_maximum_dt_and_hold(void) {
    pidr_config_t cfg = base_fixed_cfg(1.0f, 5.0f, 0.1f, 0.02f);
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.sample_rate_hz = 0.0f;
    cfg.maximum_dt_s = 0.05f;

    pidr_model_t model;
    pidr_controller_t ctrl;
    pidr_diagnostics_t diag;
    float out = 0.0f;

    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    /* Calling fixed pidr_update on VARIABLE model fails cleanly without mutating state */
    const pidr_controller_t snap0 = ctrl;
    out = 99.0f;
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_ERR_INVALID_STATE);
    CHECK(memcmp(&ctrl, &snap0, sizeof(ctrl)) == 0 && out == 99.0f);

    /* Normal variable-dt updates */
    CHECK(pidr_update_variable_dt(&ctrl, 0.0f, 0.0f, 0.001f, &out) == PIDR_OK);
    CHECK(pidr_update_variable_dt(&ctrl, 2.0f, 0.0f, 0.005f, &out) == PIDR_OK);
    CHECK(pidr_get_diagnostics(&ctrl, &diag, NULL, 0U) == PIDR_OK);
    CHECK(diag.last_dt_valid && ctrl.last_step_dt_s == 0.005f);

    const float held_i = ctrl.integral_state;
    const float held_d = ctrl.filtered_derivative;

    /* Zero, negative, and >= maximum_dt_s hold I and D filter, update P and history */
    const float invalid_dts[3] = {0.0f, -0.002f, 0.05f};
    for (size_t i = 0U; i < 3U; ++i) {
        CHECK(pidr_update_variable_dt(&ctrl, 5.0f, 1.0f, invalid_dts[i], &out) == PIDR_OK);
        CHECK(ctrl.integral_state == held_i);
        CHECK(ctrl.filtered_derivative == held_d);
        CHECK(pidr_get_diagnostics(&ctrl, &diag, NULL, 0U) == PIDR_OK);
        CHECK(!diag.last_dt_valid && ctrl.last_step_dt_s == 0.0f);
        CHECK(fabsf(diag.proportional - 4.0f) < 1e-6f);
    }

    /* Non-finite dt_s returns PIDR_ERR_INVALID_ARG without mutating state */
    const pidr_controller_t snap1 = ctrl;
    out = -77.0f;
    CHECK(pidr_update_variable_dt(&ctrl, 1.0f, 0.0f, NAN, &out) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_update_variable_dt(&ctrl, 1.0f, 0.0f, INFINITY, &out) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(&ctrl, &snap1, sizeof(ctrl)) == 0 && out == -77.0f);
    return 0;
}

static int test_atomicity_sample_id_shared_model_and_unsupported(void) {
    pidr_config_t cfg = base_fixed_cfg(2.0f, 10.0f, 0.05f, 0.01f);
    pidr_model_t model;
    pidr_controller_t ctrl_a, ctrl_b;
    float out = 0.0f;

    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl_a, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl_b, &model, NULL, NULL) == PIDR_OK);

    /* Calling variable update on FIXED model fails atomically */
    CHECK(pidr_update_variable_dt(&ctrl_a, 1.0f, 0.0f, 0.001f, &out) ==
          PIDR_ERR_INVALID_STATE);

    /* Shared model, independent instances */
    CHECK(pidr_update(&ctrl_a, 5.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_get_sample_id(&ctrl_a) == 1U);
    CHECK(pidr_get_sample_id(&ctrl_b) == 0U);
    CHECK(ctrl_b.integral_state == 0.0f);

    /* NaN, Inf, and numeric overflow preserve entire controller state and *output */
    const pidr_controller_t snap = ctrl_a;
    out = 123.45f;
    CHECK(pidr_update(&ctrl_a, NAN, 0.0f, &out) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_update(&ctrl_a, 0.0f, INFINITY, &out) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_update(&ctrl_a, 1.0f, 0.0f, NULL) == PIDR_ERR_INVALID_ARG);
    CHECK(pidr_update(&ctrl_a, FLT_MAX, -FLT_MAX, &out) == PIDR_ERR_NUMERIC);
    CHECK(pidr_update(&ctrl_a, FLT_MAX, 0.0f, &out) == PIDR_ERR_NUMERIC);
    CHECK(memcmp(&ctrl_a, &snap, sizeof(ctrl_a)) == 0);
    CHECK(out == 123.45f);
    CHECK(pidr_get_sample_id(&ctrl_a) == 1U);

    /* Sample ID wrap-around skips 0 (UINT32_MAX -> 1) */
    ctrl_a.sample_id = UINT32_MAX;
    CHECK(pidr_update(&ctrl_a, 1.0f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_get_sample_id(&ctrl_a) == 1U);

    /* Reset clears state and sample_id */
    CHECK(pidr_reset(&ctrl_a) == PIDR_OK);
    CHECK(pidr_get_sample_id(&ctrl_a) == 0U && ctrl_a.integral_state == 0.0f);

    /* Variable-dt update on a resonator model must be rejected without state mutation */
    const pidr_resonator_config_t r1[1] = {
        {.frequency_hz = 60.0f, .kr = 50.0f, .damping_hz = 2.0f}
    };
    pidr_resonator_coeff_t coeffs[1];
    pidr_resonator_state_t states[1], ws_states[1];
    pidr_model_t pr_model;
    pidr_controller_t pr_ctrl;
    cfg.resonators = r1;
    cfg.resonator_count = 1U;
    const pidr_model_storage_t ms = {coeffs, 1U};
    const pidr_instance_storage_t is = {states, 1U, NULL, 0U};
    pidr_workspace_t ws = {ws_states, NULL, 1U};
    CHECK(pidr_prepare(&pr_model, &cfg, &ms) == PIDR_OK);
    CHECK(pidr_init(&pr_ctrl, &pr_model, &is, &ws) == PIDR_OK);
    const pidr_controller_t pr_snap = pr_ctrl;
    out = 55.0f;
    CHECK(pidr_update_variable_dt(&pr_ctrl, 1.0f, 0.0f, 0.001f, &out) ==
          PIDR_ERR_UNSUPPORTED);
    CHECK(memcmp(&pr_ctrl, &pr_snap, sizeof(pr_ctrl)) == 0 && out == 55.0f);
    return 0;
}

int main(void) {
    if (test_all_pid_combinations_and_zero_gains() != 0) {
        return 1;
    }
    if (test_variable_dt_maximum_dt_and_hold() != 0) {
        return 1;
    }
    if (test_atomicity_sample_id_shared_model_and_unsupported() != 0) {
        return 1;
    }
    printf("[test_phase3_pid_core] PASS (%d checks)\n", g_checks);
    return 0;
}
