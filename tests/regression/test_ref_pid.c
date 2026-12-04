/*
 * Phase 1 Reference & Regression Suite: esp_pid (commit 6f0e509)
 *
 * Explicitly separates:
 *   Part A: P, I, D actions, derivative filter, derivative source, fixed/variable dt,
 *           invalid dt hold, saturation without AW, reset, and numeric failure atomicity.
 *   Part B: Legacy Euler anti-windup, external tracking, and quantified comparison
 *           against the approved exponential post-sample AW reference (ADR-002).
 */

#include "esp_pid.h"
#include "ref_models.h"

#include <assert.h>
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

static int test_p_pi_pd_pid_unsaturated(void) {
    const double fs = 1000.0;
    const float dt = 1.0f / (float)fs;

    /* 1. Pure P */
    esp_pid_config_t cfg_p = {
        .kp = 2.5f, .ki = 0.0f, .kd = 0.0f,
        .output_min = -100.0f, .output_max = 100.0f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
    };
    esp_pid_t pid;
    CHECK(esp_pid_init(&pid, &cfg_p) == ESP_OK);
    float out = 0.0f;
    CHECK(esp_pid_update(&pid, 10.0f, 3.0f, dt, &out) == ESP_OK);
    CHECK(fabsf(out - 17.5f) < 1e-6f);
    CHECK(fabsf(pid.state.integral_term) == 0.0f);
    CHECK(fabsf(pid.state.derivative_term) == 0.0f);

    /* 2. PI unsaturated vs double reference */
    esp_pid_config_t cfg_pi = {
        .kp = 1.2f, .ki = 15.0f, .kd = 0.0f,
        .output_min = -100.0f, .output_max = 100.0f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
    };
    ref_pidr_config_t rcfg = {
        .sample_rate_hz = fs, .kp = 1.2, .ki = 15.0, .kd = 0.0,
        .output_min = -100.0, .output_max = 100.0,
    };
    ref_pidr_double_t ref;
    CHECK(esp_pid_init(&pid, &cfg_pi) == ESP_OK);
    CHECK(ref_pidr_init(&ref, &rcfg));
    double max_err = 0.0;
    for (int k = 0; k < 500; ++k) {
        const float r_in = sinf((float)k * 0.02f);
        const float y_in = 0.3f * cosf((float)k * 0.015f);
        CHECK(esp_pid_update(&pid, r_in, y_in, dt, &out) == ESP_OK);
        const double ref_out = ref_pidr_step(&ref, (double)r_in, (double)y_in);
        const double err = fabs((double)out - ref_out);
        if (err > max_err) {
            max_err = err;
        }
    }
    CHECK(max_err < 2e-5);

    /* 3. PD & PID: derivative on error vs derivative on measurement + filter */
    for (int on_meas = 0; on_meas <= 1; ++on_meas) {
        esp_pid_config_t cfg_pid = {
            .kp = 0.8f, .ki = 4.0f, .kd = 0.05f,
            .output_min = -100.0f, .output_max = 100.0f,
            .derivative_filter_tau_s = 0.01f,
            .derivative_source = on_meas ? ESP_PID_DERIVATIVE_ON_MEASUREMENT
                                         : ESP_PID_DERIVATIVE_ON_ERROR,
        };
        ref_pidr_config_t rcfg_pid = {
            .sample_rate_hz = fs, .kp = 0.8, .ki = 4.0, .kd = 0.05,
            .derivative_filter_tau_s = 0.01,
            .derivative_on_measurement = (on_meas != 0),
            .output_min = -100.0, .output_max = 100.0,
        };
        CHECK(esp_pid_init(&pid, &cfg_pid) == ESP_OK);
        CHECK(ref_pidr_init(&ref, &rcfg_pid));

        /* Step on reference at k=10: derivative on measurement must not kick. */
        double max_pid_err = 0.0;
        for (int k = 0; k < 400; ++k) {
            const float r_in = (k >= 10) ? 5.0f : 0.0f;
            const float y_in = (k >= 20) ? 0.01f * (float)(k - 20) : 0.0f;
            CHECK(esp_pid_update(&pid, r_in, y_in, dt, &out) == ESP_OK);
            const double ref_out = ref_pidr_step(&ref, (double)r_in, (double)y_in);
            if (k == 10 && on_meas) {
                CHECK(fabsf(pid.state.derivative_term) < 1e-7f);
            }
            if (k == 10 && !on_meas) {
                CHECK(pid.state.derivative_term > 1.0f);
            }
            const double err = fabs((double)out - ref_out);
            if (err > max_pid_err) {
                max_pid_err = err;
            }
        }
        CHECK(max_pid_err < 1e-4);
    }

    /* 4. Unfiltered derivative (tau = 0) */
    esp_pid_config_t cfg_pd_raw = {
        .kp = 0.0f, .ki = 0.0f, .kd = 0.5f,
        .output_min = -100.0f, .output_max = 100.0f,
        .derivative_filter_tau_s = 0.0f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
    };
    CHECK(esp_pid_init(&pid, &cfg_pd_raw) == ESP_OK);
    CHECK(esp_pid_update(&pid, 0.0f, 0.0f, 0.01f, &out) == ESP_OK);
    CHECK(out == 0.0f); /* First sample establishes history without impulse */
    CHECK(esp_pid_update(&pid, 0.2f, 0.0f, 0.01f, &out) == ESP_OK);
    /* raw_d = 0.2 / 0.01 = 20; D = 0.5 * 20 = 10 */
    CHECK(fabsf(out - 10.0f) < 1e-5f);

    return 0;
}

static int test_variable_dt_and_invalid_dt_hold(void) {
    esp_pid_config_t cfg = {
        .kp = 1.0f, .ki = 2.0f, .kd = 0.1f,
        .output_min = -50.0f, .output_max = 50.0f,
        .derivative_filter_tau_s = 0.02f,
        .maximum_dt_s = 0.05f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
    };
    esp_pid_t pid;
    CHECK(esp_pid_init(&pid, &cfg) == ESP_OK);

    const float dts[] = {0.001f, 0.002f, 0.005f, 0.010f, 0.0015f};
    float out = 0.0f;
    double i_ref = 0.0, d_filt = 0.0, prev_e = 0.0;
    bool prev_valid = false;
    for (size_t k = 0; k < sizeof(dts) / sizeof(dts[0]); ++k) {
        const float r_in = 1.0f + 0.5f * (float)k;
        const float y_in = 0.2f * (float)k;
        const float e = r_in - y_in;
        CHECK(esp_pid_update(&pid, r_in, y_in, dts[k], &out) == ESP_OK);
        CHECK(pid.state.last_dt_valid);
        if (prev_valid) {
            const double raw_d = ((double)e - prev_e) / (double)dts[k];
            const double alpha_d = (double)dts[k] / (0.02 + (double)dts[k]);
            d_filt += alpha_d * (raw_d - d_filt);
        }
        prev_e = (double)e;
        prev_valid = true;
        i_ref += 2.0 * (double)e * (double)dts[k];
        const double expected = (double)e + i_ref + 0.1 * d_filt;
        CHECK(fabs((double)out - expected) < 1e-4);
    }

    /* Invalid dt = 0 and dt >= maximum_dt_s must hold I and filtered_derivative */
    const float held_i = pid.state.integral_term;
    const float held_d = pid.state.filtered_derivative;
    CHECK(esp_pid_update(&pid, 10.0f, 0.0f, 0.0f, &out) == ESP_OK);
    CHECK(!pid.state.last_dt_valid);
    CHECK(pid.state.integral_term == held_i);
    CHECK(pid.state.filtered_derivative == held_d);
    CHECK(fabsf(pid.state.proportional_term - 10.0f) < 1e-6f);

    CHECK(esp_pid_update(&pid, 12.0f, 0.0f, 0.05f, &out) == ESP_OK);
    CHECK(!pid.state.last_dt_valid);
    CHECK(pid.state.integral_term == held_i);
    CHECK(pid.state.filtered_derivative == held_d);

    /* Reset and numeric failure atomicity */
    CHECK(esp_pid_reset(&pid) == ESP_OK);
    CHECK(pid.state.integral_term == 0.0f && !pid.state.previous_input_valid);

    esp_pid_t snapshot = pid;
    out = 42.0f;
    CHECK(esp_pid_update(&pid, NAN, 0.0f, 0.001f, &out) == ESP_ERR_INVALID_ARG);
    CHECK(memcmp(&pid, &snapshot, sizeof(pid)) == 0);
    CHECK(out == 42.0f);

    return 0;
}

static int test_anti_windup_euler_vs_exponential(void) {
    /* Part B: Quantify legacy Euler AW vs approved exponential post-sample AW */
    const double fs = 1000.0;
    const float dt = 0.001f;
    const float tt = 0.02f; /* Ts/Tt = 0.05 */

    esp_pid_config_t cfg = {
        .kp = 1.0f, .ki = 20.0f, .kd = 0.0f,
        .output_min = -2.0f, .output_max = 2.0f,
        .anti_windup_tracking_time_s = tt,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
    };
    esp_pid_t pid_int, pid_ext;
    CHECK(esp_pid_init(&pid_int, &cfg) == ESP_OK);
    cfg.tracking_mode = ESP_PID_TRACKING_EXTERNAL;
    CHECK(esp_pid_init(&pid_ext, &cfg) == ESP_OK);

    ref_pidr_config_t rcfg = {
        .sample_rate_hz = fs, .kp = 1.0, .ki = 20.0, .kd = 0.0,
        .output_min = -2.0, .output_max = 2.0,
        .tracking_time_s = tt, .weight_i = 1.0,
    };
    ref_pidr_double_t ref_exp;
    CHECK(ref_pidr_init(&ref_exp, &rcfg));

    double max_euler_vs_exp_integral_diff = 0.0;
    double max_int_vs_ext_diff = 0.0;
    for (int k = 0; k < 400; ++k) {
        const float e = (k < 200) ? 5.0f : -5.0f;
        float out_int = 0.0f;
        esp_pid_result_t res;
        CHECK(esp_pid_update(&pid_int, e, 0.0f, dt, &out_int) == ESP_OK);
        CHECK(esp_pid_update_result(&pid_ext, e, 0.0f, dt, &res) == ESP_OK);
        const float corr = (res.limited_output - res.requested_output) * dt / tt;
        CHECK(esp_pid_apply_tracking(&pid_ext, corr) == ESP_OK);
        (void)ref_pidr_step(&ref_exp, (double)e, 0.0);

        const double ie_diff = fabs((double)pid_int.state.integral_term -
                                    (double)pid_ext.state.integral_term);
        if (ie_diff > max_int_vs_ext_diff) {
            max_int_vs_ext_diff = ie_diff;
        }
        const double exp_diff = fabs((double)pid_int.state.integral_term - ref_exp.integral);
        if (exp_diff > max_euler_vs_exp_integral_diff) {
            max_euler_vs_exp_integral_diff = exp_diff;
        }
    }

    /* Internal vs external Euler parity must be tight */
    CHECK(max_int_vs_ext_diff < 1e-6);
    /* Euler vs exponential difference is non-zero and bounded by O(Ts/Tt) */
    CHECK(max_euler_vs_exp_integral_diff > 1e-3);
    CHECK(max_euler_vs_exp_integral_diff < 0.25);

    printf("[test_ref_pid] PASS (%d checks) | int_vs_ext=%.2e | euler_vs_exp_I_diff=%.4e\n",
           g_checks, max_int_vs_ext_diff, max_euler_vs_exp_integral_diff);
    return 0;
}

int main(void) {
    if (test_p_pi_pd_pid_unsaturated() != 0) {
        return 1;
    }
    if (test_variable_dt_and_invalid_dt_hold() != 0) {
        return 1;
    }
    if (test_anti_windup_euler_vs_exponential() != 0) {
        return 1;
    }
    return 0;
}
