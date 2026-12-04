/*
 * Phase 3 Regression Test Suite: embedded_pidr PID Core vs esp_pid (6f0e509).
 *
 * Compares in unsaturated regime (isolating P, I, D and derivative filter from
 * the future Phase 6 anti-windup):
 *   1. esp_pid original (fixed dt) vs embedded_pidr fixed-dt optimized
 *   2. embedded_pidr fixed-dt vs embedded_pidr variable-dt (same fixed dt)
 *   3. esp_pid original vs embedded_pidr variable-dt (varying dt + invalid dt hold)
 */

#include "embedded_pidr.h"
#include "esp_pid.h"

#include <math.h>
#include <stdio.h>

static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            return 1;                                                          \
        }                                                                      \
        ++g_checks;                                                            \
    } while (0)

static int compare_fixed_scenario(const char *label,
                                  float kp,
                                  float ki,
                                  float kd,
                                  float tau,
                                  bool on_meas) {
    const float fs = 1000.0f;
    const float dt = 1.0f / fs;

    const esp_pid_config_t ecfg = {
        .kp = kp, .ki = ki, .kd = kd,
        .output_min = -1000.0f, .output_max = 1000.0f,
        .derivative_filter_tau_s = tau,
        .anti_windup_tracking_time_s = 0.0f,
        .maximum_dt_s = 0.0f,
        .derivative_source = on_meas ? ESP_PID_DERIVATIVE_ON_MEASUREMENT
                                     : ESP_PID_DERIVATIVE_ON_ERROR,
        .tracking_mode = ESP_PID_TRACKING_INTERNAL,
    };
    esp_pid_t ref;
    CHECK(esp_pid_init(&ref, &ecfg) == ESP_OK);

    pidr_config_t pcfg_fix = {
        .sample_rate_hz = fs,
        .kp = kp, .ki = ki, .kd = kd,
        .derivative_filter_tau_s = tau,
        .output_min = -1000.0f, .output_max = 1000.0f,
        .derivative_source = on_meas ? PIDR_DERIVATIVE_ON_MEASUREMENT
                                     : PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
    };
    pidr_config_t pcfg_var = pcfg_fix;
    pcfg_var.timing_mode = PIDR_TIMING_VARIABLE;
    pcfg_var.sample_rate_hz = 0.0f;

    pidr_model_t m_fix, m_var;
    pidr_controller_t c_fix, c_var;
    CHECK(pidr_prepare(&m_fix, &pcfg_fix, NULL) == PIDR_OK);
    CHECK(pidr_prepare(&m_var, &pcfg_var, NULL) == PIDR_OK);
    CHECK(pidr_init(&c_fix, &m_fix, NULL, NULL) == PIDR_OK);
    CHECK(pidr_init(&c_var, &m_var, NULL, NULL) == PIDR_OK);

    double max_ref_vs_fix = 0.0;
    double max_ref_vs_var = 0.0;
    double max_fix_vs_var = 0.0;
    double max_state_diff = 0.0;

    for (int k = 0; k < 2000; ++k) {
        const float r = (k < 200) ? 0.0f
                        : (k < 1000) ? 2.5f + 0.5f * sinf((float)k * 0.03f)
                                     : -1.5f + 0.002f * (float)(k - 1000);
        const float y = 0.4f * cosf((float)k * 0.02f) + 0.001f * (float)k;

        float u_ref = 0.0f, u_fix = 0.0f, u_var = 0.0f;
        CHECK(esp_pid_update(&ref, r, y, dt, &u_ref) == ESP_OK);
        CHECK(pidr_update(&c_fix, r, y, &u_fix) == PIDR_OK);
        CHECK(pidr_update_variable_dt(&c_var, r, y, dt, &u_var) == PIDR_OK);

        const double d_rf = fabs((double)u_ref - (double)u_fix);
        const double d_rv = fabs((double)u_ref - (double)u_var);
        const double d_fv = fabs((double)u_fix - (double)u_var);
        const double d_i = fabs((double)ref.state.integral_term - (double)c_fix.integral_state);
        const double d_d = fabs((double)ref.state.filtered_derivative - (double)c_fix.filtered_derivative);

        if (d_rf > max_ref_vs_fix) max_ref_vs_fix = d_rf;
        if (d_rv > max_ref_vs_var) max_ref_vs_var = d_rv;
        if (d_fv > max_fix_vs_var) max_fix_vs_var = d_fv;
        if (d_i > max_state_diff) max_state_diff = d_i;
        if (d_d > max_state_diff) max_state_diff = d_d;
    }

    /* Variable-dt path uses identical arithmetic to esp_pid -> near 0 diff */
    CHECK(max_ref_vs_var < 1e-6);
    /* Fixed-dt precomputes ki_dt and derivative_alpha in double -> very tight */
    CHECK(max_ref_vs_fix < 2e-4);
    CHECK(max_fix_vs_var < 2e-4);

    printf("[test_phase3_pid_regression] %-18s | ref_vs_fix=%.2e | ref_vs_var=%.2e | fix_vs_var=%.2e | state_diff=%.2e\n",
           label, max_ref_vs_fix, max_ref_vs_var, max_fix_vs_var, max_state_diff);
    return 0;
}

static int compare_truly_variable_dt(void) {
    const esp_pid_config_t ecfg = {
        .kp = 1.2f, .ki = 8.0f, .kd = 0.05f,
        .output_min = -500.0f, .output_max = 500.0f,
        .derivative_filter_tau_s = 0.015f,
        .maximum_dt_s = 0.02f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_MEASUREMENT,
    };
    const pidr_config_t pcfg = {
        .sample_rate_hz = 0.0f,
        .kp = 1.2f, .ki = 8.0f, .kd = 0.05f,
        .output_min = -500.0f, .output_max = 500.0f,
        .derivative_filter_tau_s = 0.015f,
        .maximum_dt_s = 0.02f,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_VARIABLE,
    };

    esp_pid_t ref;
    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(esp_pid_init(&ref, &ecfg) == ESP_OK);
    CHECK(pidr_prepare(&model, &pcfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);

    const float dts[] = {0.001f, 0.0025f, 0.0005f, 0.0f, 0.004f, 0.025f, -0.001f, 0.003f};
    double max_diff = 0.0;
    for (int k = 0; k < 800; ++k) {
        const float dt = dts[(size_t)k % (sizeof(dts) / sizeof(dts[0]))];
        const float r = sinf((float)k * 0.05f) * 3.0f;
        const float y = cosf((float)k * 0.03f) * 1.5f;
        float u_ref = 0.0f, u_pidr = 0.0f;
        CHECK(esp_pid_update(&ref, r, y, dt, &u_ref) == ESP_OK);
        CHECK(pidr_update_variable_dt(&ctrl, r, y, dt, &u_pidr) == PIDR_OK);
        CHECK(ref.state.last_dt_valid == ctrl.diagnostics.last_dt_valid);
        const double d = fabs((double)u_ref - (double)u_pidr);
        if (d > max_diff) {
            max_diff = d;
        }
    }
    CHECK(max_diff < 1e-6);
    printf("[test_phase3_pid_regression] truly_variable_dt  | max_diff=%.2e\n", max_diff);
    return 0;
}

int main(void) {
    if (compare_fixed_scenario("P_only",          2.5f, 0.0f, 0.0f,  0.0f,  false) != 0) return 1;
    if (compare_fixed_scenario("PI_only",         1.2f, 8.0f, 0.0f,  0.0f,  false) != 0) return 1;
    if (compare_fixed_scenario("PD_err_tau0",     1.0f, 0.0f, 0.02f, 0.0f,  false) != 0) return 1;
    if (compare_fixed_scenario("PID_err_filt",    0.8f, 6.0f, 0.05f, 0.01f, false) != 0) return 1;
    if (compare_fixed_scenario("PID_meas_filt",   0.8f, 6.0f, 0.05f, 0.01f, true)  != 0) return 1;
    if (compare_truly_variable_dt() != 0) return 1;
    printf("[test_phase3_pid_regression] PASS (%d checks)\n", g_checks);
    return 0;
}
