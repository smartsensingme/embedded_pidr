#include "pidr_bench_common.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * Embedded Numerical Validation Suite (§12).
 *
 * Strictly separated from performance benchmarks. Verifies embedded_pidr on
 * target MCUs and host against independent double-precision golden reference
 * values precomputed from tests/references/ref_models.c (Ref B / Ref PIDR+AW).
 *
 * Covers:
 *   V1: Pure PID (fixed dt)
 *   V2: PR without phase compensation (3 harmonics)
 *   V3: PR with phase compensation (3 harmonics + individual contributions)
 *   V4: Unified PIDR unsaturated
 *   V5: Internal anti-windup (saturated)
 *   V6: External tracking (simultaneous internal + external limits)
 *   V7: Saturation clamp & diagnostics invariants
 *   V8: Numeric faults (NaN/Inf injection + transactional memcmp atomicity)
 *   V9: Extreme precision (100kHz/60Hz Q=100 and 100kHz/1Hz Q=5000) + FMA check
 */

#define VAL_PI_D 3.14159265358979323846

static void val_emit(const pidr_bench_platform_t *plat, const char *line) {
    if (plat != NULL && plat->print_line != NULL) {
        plat->print_line(line);
    } else {
        puts(line);
    }
}

static float val_ref_sig(int k, double amp) {
    return (float)(amp * (0.7 * sin(2.0 * VAL_PI_D * 60.0 * (double)k / 10000.0) +
                          0.3 * sin(2.0 * VAL_PI_D * 180.0 * (double)k / 10000.0) +
                          0.15 * cos(2.0 * VAL_PI_D * 300.0 * (double)k / 10000.0)));
}

static float val_meas_sig(int k) {
    return (float)(0.1 * cos(2.0 * VAL_PI_D * 60.0 * (double)k / 10000.0));
}

static void record_check(pidr_bench_validation_summary_t *sum,
                         double actual,
                         double expected,
                         double tol_abs,
                         double scale) {
    const double abs_err = fabs(actual - expected);
    const double denom = (scale > 1.0e-12) ? scale : 1.0;
    const double norm_err = abs_err / denom;

    ++sum->total_checks;
    if (abs_err > sum->worst_abs_err) {
        sum->worst_abs_err = abs_err;
    }
    if (norm_err > sum->worst_norm_err) {
        sum->worst_norm_err = norm_err;
    }
    if (isfinite(actual) && abs_err <= tol_abs) {
        ++sum->passed_checks;
    } else {
        ++sum->failed_checks;
    }
}

static void record_bool(pidr_bench_validation_summary_t *sum, bool cond) {
    ++sum->total_checks;
    if (cond) {
        ++sum->passed_checks;
    } else {
        ++sum->failed_checks;
    }
}

static void report_vector(const pidr_bench_platform_t *plat,
                          const char *name,
                          uint32_t fails_before,
                          const pidr_bench_validation_summary_t *sum,
                          double max_err,
                          double norm_err,
                          uint32_t coeff_hash) {
    char buf[224];
    const bool ok = (sum->failed_checks == fails_before);
    snprintf(buf, sizeof(buf),
             "# VAL_VEC name=%s status=%s abs_err=%.3e norm_err=%.3e coeff_hash=0x%08" PRIx32,
             name, ok ? "PASS" : "FAIL", max_err, norm_err, coeff_hash);
    val_emit(plat, buf);
}

bool pidr_bench_run_numerical_validation(const pidr_bench_platform_t *plat,
                                         pidr_bench_storage_t *st,
                                         pidr_bench_validation_summary_t *summary) {
    if (st == NULL || st->capacity < 3U || summary == NULL) {
        return false;
    }
    *summary = (pidr_bench_validation_summary_t){0};
    uint32_t combined_digest = 2166136261U;

    const pidr_model_storage_t ms3 = {st->coeffs, 3U};
    const pidr_instance_storage_t is3_diag = {st->states, 3U, st->diag_outputs, 3U};
    st->workspace = (pidr_workspace_t){st->ws_states, st->ws_outputs, 3U};

    /* ---- V1: Pure PID fixed 10 kHz, 200 samples ---- */
    {
        const uint32_t fb = summary->failed_checks;
        const pidr_config_t cfg = {
            .sample_rate_hz = 10000.0f, .kp = 1.5f, .ki = 30.0f, .kd = 0.002f,
            .derivative_filter_tau_s = 0.005f, .output_min = -1.0e5f, .output_max = 1.0e5f,
            .derivative_source = PIDR_DERIVATIVE_ON_ERROR, .timing_mode = PIDR_TIMING_FIXED,
            .anti_windup_mode = PIDR_AW_EXPONENTIAL, .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
        };
        record_bool(summary, pidr_prepare(&st->model, &cfg, NULL) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, NULL, NULL) == PIDR_OK);
        const uint32_t ch = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch;
        float out = 0.0f;
        for (int k = 0; k < 200; ++k) {
            record_bool(summary, pidr_update(&st->ctrl, val_ref_sig(k, 1.0), val_meas_sig(k), &out) == PIDR_OK);
        }
        const double exp_out = 1.2070133853511855;
        const double exp_i = 0.044461345382267571;
        const double exp_df = 114.64531714615735;
        record_check(summary, (double)out, exp_out, 5.0e-5, fabs(exp_out));
        record_check(summary, (double)st->ctrl.integral_state, exp_i, 1.0e-5, 1.0);
        record_check(summary, (double)st->ctrl.filtered_derivative, exp_df, 5.0e-3, fabs(exp_df));
        report_vector(plat, "V1_PID_PURE", fb, summary,
                      fabs((double)out - exp_out), fabs((double)out - exp_out) / fabs(exp_out), ch);
    }

    /* ---- V2: PR without phase compensation, 20 kHz, 3 harmonics ---- */
    {
        const uint32_t fb = summary->failed_checks;
        st->res_configs[0] = (pidr_resonator_config_t){60.0f, 20.0f, 2.0f, 0.0f, 0.0f};
        st->res_configs[1] = (pidr_resonator_config_t){180.0f, 10.0f, 2.0f, 0.0f, 0.0f};
        st->res_configs[2] = (pidr_resonator_config_t){300.0f, 5.0f, 2.0f, 0.0f, 0.0f};
        const pidr_config_t cfg = {
            .sample_rate_hz = 20000.0f, .kp = 1.0f, .output_min = -1.0e5f, .output_max = 1.0e5f,
            .resonators = st->res_configs, .resonator_count = 3U,
            .timing_mode = PIDR_TIMING_FIXED, .anti_windup_mode = PIDR_AW_EXPONENTIAL,
            .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
        };
        record_bool(summary, pidr_prepare(&st->model, &cfg, &ms3) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, &is3_diag, &st->workspace) == PIDR_OK);
        const uint32_t ch = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch;
        float out = 0.0f;
        for (int k = 0; k < 200; ++k) {
            record_bool(summary, pidr_update(&st->ctrl, val_ref_sig(k, 1.0), val_meas_sig(k), &out) == PIDR_OK);
        }
        const double exp_out = 0.1255871847981424;
        const double exp_p[3] = {-0.72257531724879265, 0.14057932087200678, 0.085408910723859408};
        const double exp_q[3] = {-0.60754461416550232, 0.3846810099693142, 0.078666953821311933};
        record_check(summary, (double)out, exp_out, 5.0e-5, 1.0);
        for (size_t i = 0U; i < 3U; ++i) {
            record_check(summary, (double)st->states[i].p, exp_p[i], 5.0e-5, 1.0);
            record_check(summary, (double)st->states[i].q, exp_q[i], 5.0e-5, 1.0);
        }
        report_vector(plat, "V2_PR_NOPHASE", fb, summary,
                      fabs((double)out - exp_out), fabs((double)out - exp_out), ch);
    }

    /* ---- V3: PR with phase compensation + individual contributions ---- */
    {
        const uint32_t fb = summary->failed_checks;
        st->res_configs[0] = (pidr_resonator_config_t){60.0f, 20.0f, 2.0f, 0.2f, 0.0f};
        st->res_configs[1] = (pidr_resonator_config_t){180.0f, 10.0f, 2.0f, 0.4f, 0.0f};
        st->res_configs[2] = (pidr_resonator_config_t){300.0f, 5.0f, 2.0f, 0.6f, 0.0f};
        const pidr_config_t cfg = {
            .sample_rate_hz = 20000.0f, .kp = 1.0f, .output_min = -1.0e5f, .output_max = 1.0e5f,
            .resonators = st->res_configs, .resonator_count = 3U,
            .timing_mode = PIDR_TIMING_FIXED, .anti_windup_mode = PIDR_AW_EXPONENTIAL,
            .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
        };
        record_bool(summary, pidr_prepare(&st->model, &cfg, &ms3) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, &is3_diag, &st->workspace) == PIDR_OK);
        const uint32_t ch = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch;
        float out = 0.0f;
        for (int k = 0; k < 200; ++k) {
            record_bool(summary, pidr_update(&st->ctrl, val_ref_sig(k, 1.0), val_meas_sig(k), &out) == PIDR_OK);
        }
        pidr_diagnostics_t diag;
        float contrib[3] = {0.0f, 0.0f, 0.0f};
        record_bool(summary, pidr_get_diagnostics(&st->ctrl, &diag, contrib, 3U) == PIDR_OK);
        const double exp_out = 0.040455434236576229;
        const double exp_c[3] = {-0.58747143648416966, -0.020319712201246714, 0.026072312470923724};
        record_check(summary, (double)out, exp_out, 5.0e-5, 1.0);
        for (size_t i = 0U; i < 3U; ++i) {
            record_check(summary, (double)contrib[i], exp_c[i], 5.0e-5, 1.0);
        }
        report_vector(plat, "V3_PR_PHASE", fb, summary,
                      fabs((double)out - exp_out), fabs((double)out - exp_out), ch);
    }

    /* ---- V4: PIDR unsaturated ---- */
    {
        const uint32_t fb = summary->failed_checks;
        const pidr_config_t cfg = {
            .sample_rate_hz = 20000.0f, .kp = 1.25f, .ki = 40.0f, .kd = 0.0004f,
            .derivative_filter_tau_s = 0.002f, .output_min = -1.0e5f, .output_max = 1.0e5f,
            .anti_windup_tracking_time_s = 0.005f,
            .resonators = st->res_configs, .resonator_count = 3U,
            .derivative_source = PIDR_DERIVATIVE_ON_ERROR, .timing_mode = PIDR_TIMING_FIXED,
            .anti_windup_mode = PIDR_AW_EXPONENTIAL, .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
        };
        record_bool(summary, pidr_prepare(&st->model, &cfg, &ms3) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, &is3_diag, &st->workspace) == PIDR_OK);
        const uint32_t ch = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch;
        float out = 0.0f;
        for (int k = 0; k < 200; ++k) {
            record_bool(summary, pidr_update(&st->ctrl, val_ref_sig(k, 1.0), val_meas_sig(k), &out) == PIDR_OK);
        }
        const double exp_out = 0.33210911686362293;
        const double exp_i = 0.029640896921511797;
        record_check(summary, (double)out, exp_out, 5.0e-5, 1.0);
        record_check(summary, (double)st->ctrl.integral_state, exp_i, 1.0e-5, 1.0);
        report_vector(plat, "V4_PIDR_UNSAT", fb, summary,
                      fabs((double)out - exp_out), fabs((double)out - exp_out), ch);
    }

    /* ---- V5: Internal anti-windup saturated (10 kHz, limits [-4, 4]) ---- */
    {
        const uint32_t fb = summary->failed_checks;
        const pidr_config_t cfg = {
            .sample_rate_hz = 10000.0f, .kp = 1.25f, .ki = 40.0f, .kd = 0.0004f,
            .derivative_filter_tau_s = 0.002f, .output_min = -4.0f, .output_max = 4.0f,
            .anti_windup_tracking_time_s = 0.005f,
            .resonators = st->res_configs, .resonator_count = 3U,
            .derivative_source = PIDR_DERIVATIVE_ON_ERROR, .timing_mode = PIDR_TIMING_FIXED,
            .anti_windup_mode = PIDR_AW_EXPONENTIAL, .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
        };
        record_bool(summary, pidr_prepare(&st->model, &cfg, &ms3) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, &is3_diag, &st->workspace) == PIDR_OK);
        const uint32_t ch = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch;
        float out = 0.0f;
        for (int k = 0; k < 200; ++k) {
            record_bool(summary, pidr_update(&st->ctrl, 4.0f + val_ref_sig(k, 6.0), val_meas_sig(k), &out) == PIDR_OK);
        }
        const double exp_unsat = 20.636400077674217;
        const double exp_i = -2.3980241012978532;
        const double exp_p0 = 16.051477719041937;
        record_check(summary, (double)out, 4.0, 1.0e-6, 4.0);
        record_check(summary, (double)st->ctrl.diagnostics.unsaturated_output, exp_unsat, 5.0e-4, fabs(exp_unsat));
        record_check(summary, (double)st->ctrl.integral_state, exp_i, 2.0e-4, fabs(exp_i));
        record_check(summary, (double)st->states[0].p, exp_p0, 5.0e-4, fabs(exp_p0));
        report_vector(plat, "V5_AW_INTERNAL", fb, summary,
                      fabs((double)st->states[0].p - exp_p0),
                      fabs((double)st->states[0].p - exp_p0) / fabs(exp_p0), ch);
    }

    /* ---- V6: External tracking (internal [-6, 6], external [-3, 3]) ---- */
    {
        const uint32_t fb = summary->failed_checks;
        const pidr_config_t cfg = {
            .sample_rate_hz = 10000.0f, .kp = 1.25f, .ki = 40.0f, .kd = 0.0004f,
            .derivative_filter_tau_s = 0.002f, .output_min = -6.0f, .output_max = 6.0f,
            .anti_windup_tracking_time_s = 0.005f,
            .resonators = st->res_configs, .resonator_count = 3U,
            .derivative_source = PIDR_DERIVATIVE_ON_ERROR, .timing_mode = PIDR_TIMING_FIXED,
            .anti_windup_mode = PIDR_AW_EXPONENTIAL, .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
        };
        record_bool(summary, pidr_prepare(&st->model, &cfg, &ms3) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, &is3_diag, &st->workspace) == PIDR_OK);
        const uint32_t ch = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch;
        float out = 0.0f;
        for (int k = 0; k < 200; ++k) {
            record_bool(summary, pidr_update(&st->ctrl, 4.0f + val_ref_sig(k, 6.0), val_meas_sig(k), &out) == PIDR_OK);
            float act = out;
            if (act > 3.0f) { act = 3.0f; }
            if (act < -3.0f) { act = -3.0f; }
            record_bool(summary, pidr_apply_tracking(&st->ctrl, act) == PIDR_OK);
        }
        const double exp_i = -2.4768529604057674;
        const double exp_p0 = 15.559209829980485;
        record_check(summary, (double)out, 6.0, 1.0e-6, 6.0);
        record_check(summary, (double)st->ctrl.integral_state, exp_i, 2.0e-4, fabs(exp_i));
        record_check(summary, (double)st->states[0].p, exp_p0, 5.0e-4, fabs(exp_p0));
        report_vector(plat, "V6_EXT_TRACKING", fb, summary,
                      fabs((double)st->states[0].p - exp_p0),
                      fabs((double)st->states[0].p - exp_p0) / fabs(exp_p0), ch);

        /* ---- V7: Saturation invariants & V8: Numeric faults + atomicity ---- */
        const uint32_t fb7 = summary->failed_checks;
        const pidr_diagnostics_t *d = &st->ctrl.diagnostics;
        record_bool(summary, d->saturated == true);
        record_bool(summary, d->external_tracking_applied == true);
        record_check(summary, (double)d->saturation_error,
                     (double)(d->output - d->unsaturated_output), 1.0e-5, 1.0);
        record_check(summary, (double)d->external_tracking_residual,
                     (double)(3.0f - d->output), 1.0e-5, 1.0);
        report_vector(plat, "V7_SATURATION", fb7, summary, 0.0, 0.0, ch);

        const uint32_t fb8 = summary->failed_checks;
        pidr_controller_t snap_ctrl = st->ctrl;
        pidr_resonator_state_t snap_states[3];
        float snap_diag[3];
        memcpy(snap_states, st->states, sizeof(snap_states));
        memcpy(snap_diag, st->diag_outputs, sizeof(snap_diag));

        float dummy_out = 123.456f;
        const float nan_val = (float)NAN;
        const float inf_val = (float)INFINITY;
        record_bool(summary, pidr_update(&st->ctrl, nan_val, 0.0f, &dummy_out) == PIDR_ERR_INVALID_ARG);
        record_bool(summary, pidr_update(&st->ctrl, 0.0f, inf_val, &dummy_out) == PIDR_ERR_INVALID_ARG);
        record_bool(summary, pidr_apply_tracking(&st->ctrl, nan_val) == PIDR_ERR_INVALID_ARG);
        record_bool(summary, dummy_out == 123.456f);
        record_bool(summary, memcmp(&st->ctrl, &snap_ctrl, sizeof(snap_ctrl)) == 0);
        record_bool(summary, memcmp(st->states, snap_states, sizeof(snap_states)) == 0);
        record_bool(summary, memcmp(st->diag_outputs, snap_diag, sizeof(snap_diag)) == 0);
        report_vector(plat, "V8_FAULT_ATOMICITY", fb8, summary, 0.0, 0.0, ch);
    }

    /* ---- V9: Extreme precision (100 kHz / 60 Hz Q=100 & 100 kHz / 1 Hz Q=5000) + FMA ---- */
    {
        const uint32_t fb = summary->failed_checks;
        const pidr_model_storage_t ms1 = {st->coeffs, 1U};
        const pidr_instance_storage_t is1 = {st->states, 1U, NULL, 0U};
        st->workspace = (pidr_workspace_t){st->ws_states, NULL, 1U};

        /* V9a: 100 kHz / 60 Hz / Q=100 */
        st->res_configs[0] = (pidr_resonator_config_t){60.0f, 50.0f, 0.3f, 0.0f, 0.0f};
        pidr_config_t cfg = {
            .sample_rate_hz = 100000.0f, .kp = 0.0f, .output_min = -1.0e5f, .output_max = 1.0e5f,
            .resonators = st->res_configs, .resonator_count = 1U,
            .timing_mode = PIDR_TIMING_FIXED, .anti_windup_mode = PIDR_AW_EXPONENTIAL,
            .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
        };
        record_bool(summary, pidr_prepare(&st->model, &cfg, &ms1) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, &is1, &st->workspace) == PIDR_OK);
        const uint32_t ch9a = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch9a;
        float out = 0.0f;
        for (int k = 0; k < 500; ++k) {
            const float e = (float)sin(2.0 * VAL_PI_D * 60.0 * (double)k / 100000.0);
            record_bool(summary, pidr_update(&st->ctrl, e, 0.0f, &out) == PIDR_OK);
        }
        const double exp_9a = 0.44477730778393026;
        record_check(summary, (double)out, exp_9a, 1.0e-5, fabs(exp_9a));

        /* V9b: 100 kHz / 1 Hz / Q=5000 */
        st->res_configs[0] = (pidr_resonator_config_t){1.0f, 10.0f, 0.0001f, 0.0f, 0.0f};
        record_bool(summary, pidr_prepare(&st->model, &cfg, &ms1) == PIDR_OK);
        record_bool(summary, pidr_init(&st->ctrl, &st->model, &is1, &st->workspace) == PIDR_OK);
        const uint32_t ch9b = pidr_bench_hash_model(&st->model);
        combined_digest ^= ch9b;
        for (int k = 0; k < 500; ++k) {
            const float e = (float)sin(2.0 * VAL_PI_D * 1.0 * (double)k / 100000.0);
            record_bool(summary, pidr_update(&st->ctrl, e, 0.0f, &out) == PIDR_OK);
        }
        const double exp_9b = 9.8285344551660957e-07;
        record_check(summary, (double)out, exp_9b, 1.0e-10, fabs(exp_9b));

        /* Single-rounding FMA probe (informational; §12: presence of FMA alone != full equivalence). */
        volatile float fa = 1.0f + 1.0e-4f;
        volatile float fb_v = 1.0f - 1.0e-4f;
        volatile float fc = -1.0f;
        const float fma_res = fmaf(fa, fb_v, fc);
        const bool fma_single_round = (fabsf(fma_res - (-1.0e-8f)) < 1.0e-10f);

        char fbuf[192];
        snprintf(fbuf, sizeof(fbuf),
                 "# VAL_FMA probe_res=%.9e single_rounding=%s note=informational_only",
                 (double)fma_res, fma_single_round ? "true" : "false");
        val_emit(plat, fbuf);

        report_vector(plat, "V9_EXTREME_PRECISION", fb, summary,
                      fabs((double)out - exp_9b), fabs((double)out - exp_9b) / fabs(exp_9b), ch9b);
    }

    summary->coeff_digest = combined_digest;
    summary->all_passed = (summary->failed_checks == 0U && summary->total_checks > 0U);

    char sbuf[224];
    snprintf(sbuf, sizeof(sbuf),
             "# VAL_SUMMARY status=%s passed=%" PRIu32 "/%" PRIu32 " worst_abs=%.3e worst_norm=%.3e coeff_digest=0x%08" PRIx32,
             summary->all_passed ? "PASS" : "FAIL",
             summary->passed_checks,
             summary->total_checks,
             summary->worst_abs_err,
             summary->worst_norm_err,
             summary->coeff_digest);
    val_emit(plat, sbuf);
    return summary->all_passed;
}
