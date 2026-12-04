/*
 * Phase 1 Numerical Precision Suite:
 * Evaluates Ref A (esp_pr float incremental SOGI-Tustin, commit 9203077)
 * against Ref B (incremental SOGI-Tustin in double) and Ref C (independent
 * Tustin 2nd-order transfer function in double) across sampling/resonance
 * ratios from 10 kHz/60 Hz up to 100 kHz/1 Hz, with and without phase lead.
 *
 * Build with -DPIDR_BUILD_LONG_TESTS=ON for prolonged multi-million-sample runs
 * scaled by resonator time constant tau = 1 / (2*pi*damping_hz).
 */

#include "esp_pr.h"
#include "ref_models.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct {
    const char *name;
    double fs_hz;
    double f0_hz;
    double fc_hz;
    double kr;
    double phi_rad;
    bool expect_viable_float;
    double max_rel_rms_ab;
    double max_gain_err_pct;
    double max_phase_err_deg;
} num_case_t;

static double wrap_angle_rad(double a) {
    while (a > REF_PI) {
        a -= 2.0 * REF_PI;
    }
    while (a < -REF_PI) {
        a += 2.0 * REF_PI;
    }
    return a;
}

static int run_case(const num_case_t *tc) {
    const esp_pr_resonator_config_t branch = {
        .frequency_hz = (float)tc->f0_hz,
        .kr = (float)tc->kr,
        .damping_hz = (float)tc->fc_hz,
        .phase_lead_rad = (float)tc->phi_rad,
    };
    const esp_pr_config_t cfg = {
        .sample_rate_hz = (float)tc->fs_hz,
        .kp = 0.0f,
        .output_min = -1e9f,
        .output_max = 1e9f,
        .anti_windup_tracking_time_s = 0.0f,
        .resonators = &branch,
        .resonator_count = 1,
        .tracking_mode = ESP_PR_TRACKING_INTERNAL,
    };

    esp_pr_model_t model;
    esp_pr_t ctrl;
    const esp_err_t prep_err = esp_pr_prepare(&model, &cfg);
    if (prep_err != ESP_OK) {
        printf("| %-24s | %8.0f | %5.1f | %6.3f | %6.1f | %5.2f | JURY_REJECTED (float) |\n",
               tc->name, tc->fs_hz, tc->f0_hz, tc->fc_hz, tc->f0_hz / (2.0 * tc->fc_hz), tc->phi_rad);
        return tc->expect_viable_float ? 1 : 0;
    }
    if (esp_pr_init(&ctrl, &model) != ESP_OK) {
        fprintf(stderr, "FAIL: esp_pr_init failed for %s\n", tc->name);
        return 1;
    }

    const ref_resonator_params_t params = {
        .frequency_hz = tc->f0_hz,
        .kr = tc->kr,
        .damping_hz = tc->fc_hz,
        .phase_lead_rad = tc->phi_rad,
    };
    ref_sogi_inc_double_t ref_b;
    ref_sogi_tf_double_t ref_c;
    if (!ref_sogi_inc_init(&ref_b, tc->fs_hz, &params, 1.0) ||
        !ref_sogi_tf_init(&ref_c, tc->fs_hz, &params)) {
        fprintf(stderr, "FAIL: double reference init failed for %s\n", tc->name);
        return 1;
    }

    /* Duration scaled by resonator time constant tau = 1 / (2*pi*fc) */
    const double tau_s = 1.0 / (2.0 * REF_PI * tc->fc_hz);
    const double cycles_per_tau = tau_s * tc->f0_hz;
    double settle_cycles = ceil(8.0 * cycles_per_tau);
    if (settle_cycles < 4.0) {
        settle_cycles = 4.0;
    }

#ifdef PIDR_LONG_TESTS
    const double meas_cycles = 10.0;
    const unsigned long long max_total_samples = 2500000ULL;
#else
    const double meas_cycles = 4.0;
    const unsigned long long max_total_samples = 250000ULL;
#endif

    unsigned long long samples_per_cycle = (unsigned long long)llround(tc->fs_hz / tc->f0_hz);
    if (samples_per_cycle < 10ULL) {
        samples_per_cycle = 10ULL;
    }
    unsigned long long settle_samples = (unsigned long long)llround(settle_cycles) * samples_per_cycle;
    unsigned long long meas_samples = (unsigned long long)llround(meas_cycles) * samples_per_cycle;

    /* Bound sample count in fast mode while preserving exact integer cycles for demodulation */
    if (settle_samples + meas_samples > max_total_samples) {
        unsigned long long avail_cycles = max_total_samples / samples_per_cycle;
        if (avail_cycles < 2ULL) {
            avail_cycles = 2ULL;
        }
        const unsigned long long m_cyc = (avail_cycles >= 4ULL) ? 2ULL : 1ULL;
        meas_samples = m_cyc * samples_per_cycle;
        settle_samples = (avail_cycles - m_cyc) * samples_per_cycle;
    }
    const unsigned long long total_samples = settle_samples + meas_samples;
    const double omega = 2.0 * REF_PI * tc->f0_hz / tc->fs_hz;

    double sum_sq_ab = 0.0, sum_sq_bc = 0.0, sum_sq_b = 0.0;
    double max_abs_ab = 0.0;
    double mean_abs_ab = 0.0;
    double max_state = 0.0;

    /* Single-frequency quadrature demodulation over exact integer cycles in steady state */
    double corr_sin_a = 0.0, corr_cos_a = 0.0;
    double corr_sin_b = 0.0, corr_cos_b = 0.0;

    for (unsigned long long k = 0; k < total_samples; ++k) {
        const double ang = omega * (double)k;
        const double s = sin(ang);
        const double c = cos(ang);
        const float e_f = (float)s;

        float ua_f = 0.0f;
        if (esp_pr_update(&ctrl, e_f, 0.0f, &ua_f) != ESP_OK) {
            fprintf(stderr, "FAIL: esp_pr_update failed at k=%llu for %s\n", k, tc->name);
            return 1;
        }
        const double ua = (double)ua_f;
        const double ub = ref_sogi_inc_step(&ref_b, (double)e_f);
        const double uc = ref_sogi_tf_step(&ref_c, (double)e_f);

        const double st = fmax(fabs((double)ctrl.branches[0].p), fabs((double)ctrl.branches[0].q));
        if (st > max_state) {
            max_state = st;
        }

        if (k >= settle_samples) {
            const double dab = ua - ub;
            const double dbc = ub - uc;
            sum_sq_ab += dab * dab;
            sum_sq_bc += dbc * dbc;
            sum_sq_b += ub * ub;
            if (fabs(dab) > max_abs_ab) {
                max_abs_ab = fabs(dab);
            }
            mean_abs_ab += fabs(dab);
            corr_sin_a += ua * s;
            corr_cos_a += ua * c;
            corr_sin_b += ub * s;
            corr_cos_b += ub * c;
        }
    }

    const double inv_n = 2.0 / (double)meas_samples;
    const double gain_a = hypot(corr_sin_a * inv_n, corr_cos_a * inv_n);
    const double phase_a = atan2(corr_cos_a, corr_sin_a);
    const double gain_b = hypot(corr_sin_b * inv_n, corr_cos_b * inv_n);
    const double phase_b = atan2(corr_cos_b, corr_sin_b);

    const double gain_err_pct = 100.0 * fabs(gain_a - gain_b) / gain_b;
    const double phase_err_deg = fabs(wrap_angle_rad(phase_a - phase_b)) * (180.0 / REF_PI);
    const double rel_rms_ab = sqrt(sum_sq_ab / sum_sq_b);
    const double rel_rms_bc = sqrt(sum_sq_bc / sum_sq_b);
    mean_abs_ab /= (double)meas_samples;

    printf("| %-24s | %7.0f | %4.0f | %5.2f | %5.1f | %5.2f | %7llu | %8.2e | %8.2e | %7.4f%% | %7.4f | %8.2e |\n",
           tc->name, tc->fs_hz, tc->f0_hz, tc->fc_hz, tc->f0_hz / (2.0 * tc->fc_hz),
           tc->phi_rad, total_samples, rel_rms_ab, rel_rms_bc,
           gain_err_pct, phase_err_deg, mean_abs_ab);

    if (!isfinite(max_state) || max_state > 1e8 * tc->kr) {
        fprintf(stderr, "FAIL: unstable state in %s (max_state=%g)\n", tc->name, max_state);
        return 1;
    }

    /* Independent double models Ref B and Ref C agree tightly in well-conditioned regimes;
     * for ultra-extreme fs/f0 = 10^5, Direct-Form I (Ref C) itself loses ~10 digits even in double! */
    const double max_bc_lim = tc->expect_viable_float ? 1e-6 : 5e-5;
    if (rel_rms_bc > max_bc_lim) {
        fprintf(stderr, "FAIL: Ref B vs Ref C mismatch in %s: %.3e (lim %.3e)\n",
                tc->name, rel_rms_bc, max_bc_lim);
        return 1;
    }

    if (tc->expect_viable_float) {
        if (rel_rms_ab > tc->max_rel_rms_ab ||
            gain_err_pct > tc->max_gain_err_pct ||
            phase_err_deg > tc->max_phase_err_deg) {
            fprintf(stderr,
                    "FAIL: %s exceeded float tolerance: rel_rms=%.3e (lim %.3e), "
                    "gain_err=%.4f%% (lim %.4f%%), phase_err=%.4f deg (lim %.4f deg)\n",
                    tc->name, rel_rms_ab, tc->max_rel_rms_ab,
                    gain_err_pct, tc->max_gain_err_pct,
                    phase_err_deg, tc->max_phase_err_deg);
            return 1;
        }
    }
    return 0;
}

int main(void) {
    const num_case_t cases[] = {
        /* Required sampling/resonance frequency matrix (no phase & with phase) */
        {"10k_60Hz_Q15_nophase",   10000.0, 60.0, 2.0,  100.0, 0.0,          true, 5e-4,  0.05, 0.05},
        {"10k_60Hz_Q15_phase30",   10000.0, 60.0, 2.0,  100.0, REF_PI / 6.0, true, 5e-4,  0.05, 0.05},
        {"20k_60Hz_Q15_nophase",   20000.0, 60.0, 2.0,  100.0, 0.0,          true, 1e-3,  0.10, 0.10},
        {"20k_60Hz_Q15_phase45",   20000.0, 60.0, 2.0,  100.0, REF_PI / 4.0, true, 1e-3,  0.10, 0.10},
        {"50k_60Hz_Q15_nophase",   50000.0, 60.0, 2.0,  100.0, 0.0,          true, 5e-3,  0.50, 0.50},
        {"50k_60Hz_Q15_phase30",   50000.0, 60.0, 2.0,  100.0, REF_PI / 6.0, true, 5e-3,  0.50, 0.50},
        {"100k_60Hz_Q15_nophase", 100000.0, 60.0, 2.0,  100.0, 0.0,          true, 2e-2,  2.00, 1.00},
        {"100k_60Hz_Q15_phase30", 100000.0, 60.0, 2.0,  100.0, REF_PI / 6.0, true, 2e-2,  2.00, 1.00},
        {"100k_60Hz_Q100_highKr", 100000.0, 60.0, 0.3, 1000.0, 0.0,          true, 5e-2,  5.00, 3.00},
        /* Extreme fs/f0 ratios: characterized honestly without assuming float perfection */
        {"100k_10Hz_Q10_nophase", 100000.0, 10.0, 0.5,   50.0, 0.0,         false, 1.0, 100.0, 180.0},
        {"100k_10Hz_Q10_phase30", 100000.0, 10.0, 0.5,   50.0, REF_PI / 6.0,false, 1.0, 100.0, 180.0},
        {"100k_1Hz_Q5_nophase",   100000.0,  1.0, 0.1,   20.0, 0.0,         false, 1.0, 100.0, 180.0},
        {"100k_1Hz_Q50_extreme",  100000.0,  1.0, 0.01,  20.0, 0.0,         false, 1.0, 100.0, 180.0},
        {"100k_1Hz_Q5000_ultra",  100000.0,  1.0, 0.0001,20.0, 0.0,         false, 1.0, 100.0, 180.0},
        {"100k_1Hz_Q50000_jury",  100000.0,  1.0, 1e-5,  20.0, 0.0,         false, 1.0, 100.0, 180.0},
        {"100k_1Hz_fc1e-13_rej",  100000.0,  1.0, 1e-13, 20.0, 0.0,         false, 1.0, 100.0, 180.0},
    };

#ifdef PIDR_LONG_TESTS
    printf("=== Numerical Precision Suite (PROLONGED MODE) ===\n");
#else
    printf("=== Numerical Precision Suite (FAST MODE) ===\n");
#endif
    printf("| %-24s | %7s | %4s | %5s | %5s | %5s | %7s | %8s | %8s | %8s | %7s | %8s |\n",
           "Case", "fs(Hz)", "f0", "fc", "Q", "phi", "N_samp",
           "relRMS_AB", "relRMS_BC", "gainErr%", "phErr_d", "meanAbs");

    int failures = 0;
    const size_t n = sizeof(cases) / sizeof(cases[0]);
    for (size_t i = 0; i < n; ++i) {
        failures += run_case(&cases[i]);
    }
    if (failures == 0) {
        printf("[test_numerical_precision] PASS (%zu cases evaluated)\n", n);
    }
    return failures == 0 ? 0 : 1;
}
