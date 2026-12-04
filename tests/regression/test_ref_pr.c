/*
 * Phase 1 Reference & Regression Suite: esp_pr (commit 9203077)
 *
 * Compares:
 *   Ref A: Unmodified esp_pr (float incremental SOGI-Tustin, fmaf, phase lead)
 *   Ref B: Incremental SOGI-Tustin in double precision
 *   Ref C: Independent Tustin 2nd-order transfer function R(z) in double precision
 */

#include "esp_pr.h"
#include "ref_models.h"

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

static int test_ref_b_vs_ref_c_equivalence(void) {
    /* Verify that incremental SOGI-Tustin (Ref B) and independent Tustin TF (Ref C)
     * agree to near machine epsilon in double precision, with and without phase lead. */
    const double fs = 20000.0;
    const double phases[] = {0.0, REF_PI / 6.0, -REF_PI / 4.0, REF_PI / 3.0};
    double worst_rel = 0.0;

    for (size_t p_idx = 0; p_idx < sizeof(phases) / sizeof(phases[0]); ++p_idx) {
        const ref_resonator_params_t params = {
            .frequency_hz = 60.0,
            .kr = 100.0,
            .damping_hz = 2.0,
            .phase_lead_rad = phases[p_idx],
        };
        ref_sogi_inc_double_t ref_b;
        ref_sogi_tf_double_t ref_c;
        CHECK(ref_sogi_inc_init(&ref_b, fs, &params, 1.0));
        CHECK(ref_sogi_tf_init(&ref_c, fs, &params));

        /* Check analytical frequency response at f0 = 60 Hz */
        double mag = 0.0, phase = 0.0;
        ref_sogi_tf_freq_response(&ref_c, fs, 60.0, &mag, &phase);
        CHECK(fabs(mag - 100.0) < 1e-10);
        CHECK(fabs(phase - phases[p_idx]) < 1e-10);

        double max_abs = 0.0, max_sig = 0.0;
        for (int k = 0; k < 5000; ++k) {
            const double t = (double)k / fs;
            const double e = sin(2.0 * REF_PI * 60.0 * t) +
                             0.4 * cos(2.0 * REF_PI * 180.0 * t);
            const double ub = ref_sogi_inc_step(&ref_b, e);
            const double uc = ref_sogi_tf_step(&ref_c, e);
            const double diff = fabs(ub - uc);
            if (diff > max_abs) {
                max_abs = diff;
            }
            if (fabs(uc) > max_sig) {
                max_sig = fabs(uc);
            }
        }
        const double rel = max_abs / max_sig;
        if (rel > worst_rel) {
            worst_rel = rel;
        }
        CHECK(rel < 1e-9);
    }

    printf("[test_ref_pr] Ref B vs Ref C max rel diff = %.3e\n", worst_rel);
    return 0;
}

static int test_ref_a_vs_b_and_c_multi_harmonic(void) {
    /* Multi-harmonic PR (1, 3, 5, 7 of 60 Hz at 14.4 kHz), both without and with phase lead */
    const double fs = 14400.0;
    const unsigned orders[4] = {1U, 3U, 5U, 7U};
    const float kr[4] = {500.0f, 150.0f, 100.0f, 80.0f};
    const float damp[4] = {2.0f, 3.0f, 4.0f, 5.0f};
    const float phi[4] = {0.15f, 0.30f, -0.20f, 0.45f};

    for (int with_phase = 0; with_phase <= 1; ++with_phase) {
        esp_pr_resonator_config_t branches[4];
        CHECK(esp_pr_make_harmonics(branches, 4, 60.0f, orders, kr, damp,
                                    with_phase ? phi : NULL) == ESP_OK);

        esp_pr_config_t cfg = {
            .sample_rate_hz = (float)fs,
            .kp = 2.0f,
            .output_min = -1e6f,
            .output_max = 1e6f,
            .anti_windup_tracking_time_s = 0.0f,
            .resonators = branches,
            .resonator_count = 4,
            .tracking_mode = ESP_PR_TRACKING_INTERNAL,
        };
        esp_pr_model_t model;
        esp_pr_t ctrl;
        CHECK(esp_pr_prepare(&model, &cfg) == ESP_OK);
        CHECK(model.phase_compensated == (with_phase != 0));
        CHECK(esp_pr_init(&ctrl, &model) == ESP_OK);

        ref_sogi_inc_double_t ref_b[4];
        ref_sogi_tf_double_t ref_c[4];
        for (size_t i = 0; i < 4; ++i) {
            const ref_resonator_params_t p = {
                .frequency_hz = (double)branches[i].frequency_hz,
                .kr = (double)branches[i].kr,
                .damping_hz = (double)branches[i].damping_hz,
                .phase_lead_rad = (double)branches[i].phase_lead_rad,
            };
            CHECK(ref_sogi_inc_init(&ref_b[i], fs, &p, 0.25));
            CHECK(ref_sogi_tf_init(&ref_c[i], fs, &p));
            /* Verify coefficients match float-cast double values within 1 ULP */
            CHECK(fabsf(model.branches[i].k1 - (float)ref_b[i].k1) <= 1e-7f);
            CHECK(fabsf(model.branches[i].k2 - (float)ref_b[i].k2) <= 1e-7f);
            CHECK(fabsf(model.branches[i].ke - (float)ref_b[i].ke) <= 1e-5f);
            CHECK(fabsf(model.branches[i].g - (float)ref_b[i].g) <= 1e-7f);
            CHECK(fabsf(model.branches[i].cp - (float)ref_b[i].cp) <= 1e-7f);
            CHECK(fabsf(model.branches[i].cq - (float)ref_b[i].cq) <= 1e-7f);
        }

        double sum_sq_err_ab = 0.0;
        double sum_sq_err_ac = 0.0;
        double sum_sq_sig = 0.0;
        for (int k = 0; k < 4800; ++k) {
            const double t = (double)k / fs;
            const float e = (float)(sin(2.0 * REF_PI * 60.0 * t) +
                                    0.3 * sin(2.0 * REF_PI * 180.0 * t) +
                                    0.2 * cos(2.0 * REF_PI * 300.0 * t) +
                                    0.1 * sin(2.0 * REF_PI * 420.0 * t));
            float ua = 0.0f;
            CHECK(esp_pr_update(&ctrl, e, 0.0f, &ua) == ESP_OK);

            double ub = 2.0 * (double)e;
            double uc = 2.0 * (double)e;
            for (size_t i = 0; i < 4; ++i) {
                ub += ref_sogi_inc_step(&ref_b[i], (double)e);
                uc += ref_sogi_tf_step(&ref_c[i], (double)e);
            }
            const double dab = (double)ua - ub;
            const double dac = (double)ua - uc;
            sum_sq_err_ab += dab * dab;
            sum_sq_err_ac += dac * dac;
            sum_sq_sig += ub * ub;
        }
        const double rel_rms_ab = sqrt(sum_sq_err_ab / sum_sq_sig);
        const double rel_rms_ac = sqrt(sum_sq_err_ac / sum_sq_sig);
        CHECK(rel_rms_ab < 5e-5);
        CHECK(rel_rms_ac < 5e-5);
        printf("[test_ref_pr] multi-harmonic (phase=%d): rel_rms(A,B)=%.3e rel_rms(A,C)=%.3e\n",
               with_phase, rel_rms_ab, rel_rms_ac);
    }
    return 0;
}

static int test_phase_tracking_projection_and_fast_path(void) {
    /* Verify orthogonal projection (track_p, track_q) alters branch output by exact share,
     * and verify internal/external tracking parity + zero-correction fast-path. */
    const esp_pr_resonator_config_t branches[2] = {
        {.frequency_hz = 60.0f, .kr = 100.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.5f},
        {.frequency_hz = 180.0f, .kr = 300.0f, .damping_hz = 2.0f, .phase_lead_rad = -0.3f},
    };
    esp_pr_config_t cfg_int = {
        .sample_rate_hz = 10000.0f, .kp = 1.0f,
        .output_min = -5.0f, .output_max = 5.0f,
        .anti_windup_tracking_time_s = 0.01f,
        .resonators = branches, .resonator_count = 2,
        .tracking_mode = ESP_PR_TRACKING_INTERNAL,
    };
    esp_pr_config_t cfg_ext = cfg_int;
    cfg_ext.tracking_mode = ESP_PR_TRACKING_EXTERNAL;

    esp_pr_model_t m_int, m_ext;
    esp_pr_t c_int, c_ext;
    CHECK(esp_pr_prepare(&m_int, &cfg_int) == ESP_OK);
    CHECK(esp_pr_prepare(&m_ext, &cfg_ext) == ESP_OK);
    CHECK(esp_pr_init(&c_int, &m_int) == ESP_OK);
    CHECK(esp_pr_init(&c_ext, &m_ext) == ESP_OK);

    /* Verify projection property: cp*track_p + cq*track_q == share_i */
    for (size_t i = 0; i < 2; ++i) {
        const float expected_share = (i == 0) ? 0.25f : 0.75f;
        const float proj = m_int.branches[i].cp * m_int.branches[i].track_p +
                           m_int.branches[i].cq * m_int.branches[i].track_q;
        CHECK(fabsf(proj - expected_share) < 1e-6f);
    }

    for (int k = 0; k < 2000; ++k) {
        const float e = (k < 1000) ? 0.5f * sinf(2.0f * (float)REF_PI * 60.0f * (float)k / 10000.0f)
                                   : 0.01f * sinf(2.0f * (float)REF_PI * 60.0f * (float)k / 10000.0f);
        float out_int = 0.0f;
        esp_pr_result_t res;
        CHECK(esp_pr_update(&c_int, e, 0.0f, &out_int) == ESP_OK);
        CHECK(esp_pr_update_result(&c_ext, e, 0.0f, &res) == ESP_OK);
        const float corr = m_int.correction_alpha * (res.limited_output - res.requested_output);
        CHECK(esp_pr_apply_tracking(&c_ext, corr) == ESP_OK);
        CHECK(fabsf(out_int - res.limited_output) < 1e-6f);
        CHECK(fabsf(c_int.branches[0].p - c_ext.branches[0].p) < 1e-5f);
        CHECK(fabsf(c_int.branches[0].q - c_ext.branches[0].q) < 1e-5f);
    }

    printf("[test_ref_pr] PASS (%d checks)\n", g_checks);
    return 0;
}

int main(void) {
    if (test_ref_b_vs_ref_c_equivalence() != 0) {
        return 1;
    }
    if (test_ref_a_vs_b_and_c_multi_harmonic() != 0) {
        return 1;
    }
    if (test_phase_tracking_projection_and_fast_path() != 0) {
        return 1;
    }
    return 0;
}
