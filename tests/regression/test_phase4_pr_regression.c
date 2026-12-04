/*
 * Phase 4 Strict Regression & Stationary Frequency-Response Suite:
 *   1. Strict bit-exact (0 ULP) coefficient, state (p, q), and individual
 *      contribution regression of embedded_pidr vs esp_pr (commit 9203077).
 *   2. Analytical discrete frequency response H_float(e^(j*w*Ts)) evaluated
 *      directly from the quantized float incremental coefficients (k1,k2,ke,g,cp,cq).
 *   3. Steady-state phasor initialization + float simulation for extreme Q = 5000
 *      at 100 kHz / 1 Hz (resolving Phase 1's 25 s transient limitation).
 *   4. Precision comparison across all 6 required (fs, f0) pairs vs Ref A, B, C.
 */

#include "embedded_pidr.h"
#include "esp_pr.h"
#include "ref_models.h"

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

static uint32_t float_bits(float x) {
    uint32_t u = 0U;
    memcpy(&u, &x, sizeof(u));
    return u;
}

static uint32_t ulp_diff(float a, float b) {
    if (a == b) {
        return 0U;
    }
    const uint32_t ua = float_bits(a);
    const uint32_t ub = float_bits(b);
    const int32_t ia = (ua & 0x80000000U) ? (int32_t)(0x80000000U - ua) : (int32_t)ua;
    const int32_t ib = (ub & 0x80000000U) ? (int32_t)(0x80000000U - ub) : (int32_t)ub;
    const int64_t diff = (int64_t)ia - (int64_t)ib;
    return (uint32_t)(diff < 0 ? -diff : diff);
}

/* Exact discrete frequency response H(e^(j*w*Ts)) of the quantized float incremental
 * SOGI-Tustin state-space equations:
 *   p[k] = (1 + k1)*p[k-1] + k2*q[k-1] + ke*(e[k] + e[k-1])
 *   q[k] = g*(p[k] + p[k-1]) + q[k-1]
 *   u[k] = cp*p[k] + cq*q[k]
 * Evaluates (P/E)(z) and (Q/E)(z) at z = e^(j*w) in double without catastrophic
 * cancellation by using (z - 1) directly! */
static void eval_quantized_freq_response(const pidr_resonator_coeff_t *c,
                                         double fs_hz,
                                         double eval_freq_hz,
                                         double *out_hr,
                                         double *out_hi,
                                         double *out_pr,
                                         double *out_pi,
                                         double *out_qr,
                                         double *out_qi) {
    const double w = 2.0 * REF_PI * eval_freq_hz / fs_hz;
    /* Use exact half-angle identities so (z - 1) = -2*sin^2(w/2) + j*sin(w)
     * avoids 1 - cos(w) cancellation at small w! */
    const double s_half = sin(0.5 * w);
    const double zm1_r = -2.0 * s_half * s_half;
    const double zm1_i = sin(w);
    const double zp1_r = 2.0 * cos(0.5 * w) * cos(0.5 * w); /* 1 + cos(w) */
    const double zp1_i = sin(w);

    /* From (z - 1)*Q = g*(z + 1)*P  =>  Q/P = g * (z + 1)/(z - 1) = -j * g / tan(w/2) */
    const double t_half = tan(0.5 * w);
    const double qp_i = -(double)c->g / t_half; /* purely imaginary! */

    /* Substitute Q = (j * qp_i)*P into (z - 1 - k1)*P - k2*Q = ke*(z + 1)*E:
     *   [(zm1_r - k1) + j*(zm1_i - k2*qp_i)] * P = ke * (zp1_r + j*zp1_i) * E */
    const double dr = zm1_r - (double)c->k1;
    const double di = zm1_i - (double)c->k2 * qp_i;
    const double d2 = dr * dr + di * di;

    const double nr = (double)c->ke * zp1_r;
    const double ni = (double)c->ke * zp1_i;
    const double pr = (nr * dr + ni * di) / d2;
    const double pi = (ni * dr - nr * di) / d2;

    /* Q = (j * qp_i) * (pr + j*pi) = (-qp_i * pi) + j*(qp_i * pr) */
    const double qr = -qp_i * pi;
    const double qi = qp_i * pr;

    const double hr = (double)c->cp * pr + (double)c->cq * qr;
    const double hi = (double)c->cp * pi + (double)c->cq * qi;

    if (out_hr) *out_hr = hr;
    if (out_hi) *out_hi = hi;
    if (out_pr) *out_pr = pr;
    if (out_pi) *out_pi = pi;
    if (out_qr) *out_qr = qr;
    if (out_qi) *out_qi = qi;
}

static int test_strict_bit_exact_regression_vs_esp_pr(void) {
    const float fs = 14400.0f;
    const unsigned orders[4] = {1U, 3U, 5U, 7U};
    const float kr[4] = {500.0f, 150.0f, 100.0f, 80.0f};
    const float damp[4] = {2.0f, 3.0f, 4.0f, 5.0f};
    const float phi[4] = {0.15f, 0.30f, -0.20f, 0.45f};

    for (int with_phase = 0; with_phase <= 1; ++with_phase) {
        esp_pr_resonator_config_t e_res[4];
        pidr_resonator_config_t p_res[4];
        CHECK(esp_pr_make_harmonics(e_res, 4U, 60.0f, orders, kr, damp,
                                    with_phase ? phi : NULL) == ESP_OK);
        CHECK(pidr_make_harmonics(p_res, 4U, 60.0f, orders, kr, damp,
                                  with_phase ? phi : NULL, NULL) == ESP_OK);

        const esp_pr_config_t ecfg = {
            .sample_rate_hz = fs, .kp = 2.0f,
            .output_min = -1e6f, .output_max = 1e6f,
            .anti_windup_tracking_time_s = 0.0f,
            .resonators = e_res, .resonator_count = 4U,
            .tracking_mode = ESP_PR_TRACKING_INTERNAL,
        };
        const pidr_config_t pcfg = {
            .sample_rate_hz = fs, .kp = 2.0f,
            .output_min = -1e6f, .output_max = 1e6f,
            .anti_windup_tracking_time_s = 0.0f,
            .resonators = p_res, .resonator_count = 4U,
        };

        esp_pr_model_t emodel;
        esp_pr_t ectrl;
        CHECK(esp_pr_prepare(&emodel, &ecfg) == ESP_OK);
        CHECK(esp_pr_init(&ectrl, &emodel) == ESP_OK);

        pidr_resonator_coeff_t pcoeffs[4];
        pidr_resonator_state_t pstates[4], ws_states[4];
        float pdiag[4], ws_out[4];
        const pidr_model_storage_t ms = {pcoeffs, 4U};
        const pidr_instance_storage_t is = {pstates, 4U, pdiag, 4U};
        pidr_workspace_t ws = {ws_states, ws_out, 4U};
        pidr_model_t pmodel;
        pidr_controller_t pctrl;
        CHECK(pidr_prepare(&pmodel, &pcfg, &ms) == PIDR_OK);
        CHECK(pidr_init(&pctrl, &pmodel, &is, &ws) == PIDR_OK);

        /* 1. All 8 prepared coefficients must be BIT-EXACT (0 ULP) */
        for (size_t i = 0U; i < 4U; ++i) {
            CHECK(ulp_diff(pcoeffs[i].k1, emodel.branches[i].k1) == 0U);
            CHECK(ulp_diff(pcoeffs[i].k2, emodel.branches[i].k2) == 0U);
            CHECK(ulp_diff(pcoeffs[i].ke, emodel.branches[i].ke) == 0U);
            CHECK(ulp_diff(pcoeffs[i].g, emodel.branches[i].g) == 0U);
            CHECK(ulp_diff(pcoeffs[i].cp, emodel.branches[i].cp) == 0U);
            CHECK(ulp_diff(pcoeffs[i].cq, emodel.branches[i].cq) == 0U);
            CHECK(ulp_diff(pcoeffs[i].track_p, emodel.branches[i].track_p) == 0U);
            CHECK(ulp_diff(pcoeffs[i].track_q, emodel.branches[i].track_q) == 0U);
        }

        /* 2. Run 4800 samples: states p, q and individual contributions must be BIT-EXACT (0 ULP)! */
        uint32_t max_state_ulp = 0U;
        uint32_t max_contrib_ulp = 0U;
        double max_out_abs = 0.0;
        double max_out_sig = 0.0;

        for (int k = 0; k < 4800; ++k) {
            const double t = (double)k / (double)fs;
            const float e = (float)(sin(2.0 * REF_PI * 60.0 * t) +
                                    0.3 * sin(2.0 * REF_PI * 180.0 * t) +
                                    0.2 * cos(2.0 * REF_PI * 300.0 * t) +
                                    0.1 * sin(2.0 * REF_PI * 420.0 * t));
            float ue = 0.0f, up = 0.0f;
            CHECK(esp_pr_update(&ectrl, e, 0.0f, &ue) == ESP_OK);
            CHECK(pidr_update(&pctrl, e, 0.0f, &up) == PIDR_OK);

            const double oa = fabs((double)ue - (double)up);
            if (oa > max_out_abs) max_out_abs = oa;
            if (fabs((double)ue) > max_out_sig) max_out_sig = fabs((double)ue);

            for (size_t i = 0U; i < 4U; ++i) {
                const uint32_t up_ulp = ulp_diff(pstates[i].p, ectrl.branches[i].p);
                const uint32_t uq_ulp = ulp_diff(pstates[i].q, ectrl.branches[i].q);
                const uint32_t uc_ulp = ulp_diff(pdiag[i], ectrl.diagnostics.resonant_output[i]);
                if (up_ulp > max_state_ulp) max_state_ulp = up_ulp;
                if (uq_ulp > max_state_ulp) max_state_ulp = uq_ulp;
                if (uc_ulp > max_contrib_ulp) max_contrib_ulp = uc_ulp;
            }
        }

        CHECK(max_state_ulp == 0U);
        CHECK(max_contrib_ulp == 0U);
        /* Sum associativity: (kp*e) + sum(r_i) vs (((kp*e)+r0)+r1)... -> <= 2*FLT_EPS * peak */
        CHECK(max_out_abs / max_out_sig < 5e-7);

        printf("[test_phase4_pr_regression] strict_esp_pr (phase=%d): "
               "coeff=0 ULP | states=%u ULP | contrib=%u ULP | total_rel=%.2e (abs=%.2e)\n",
               with_phase, max_state_ulp, max_contrib_ulp, max_out_abs / max_out_sig, max_out_abs);
    }
    return 0;
}

static int test_stationary_and_freq_response_validation(void) {
    /* Evaluates quantized linear H_float(e^(j*w*Ts)) AND steady-state initialized
     * float simulation across all 6 required (fs, f0) pairs + Q=5000 extreme case! */
    typedef struct {
        const char *name;
        double fs;
        double f0;
        double fc;
        double kr;
        double phi;
    } st_case_t;

    const st_case_t cases[] = {
        {"10k_60Hz_Q15",          10000.0, 60.0, 2.0,    100.0, 0.0},
        {"20k_60Hz_Q15_ph30",     20000.0, 60.0, 2.0,    100.0, REF_PI / 6.0},
        {"50k_60Hz_Q15",          50000.0, 60.0, 2.0,    100.0, 0.0},
        {"100k_60Hz_Q15_ph30",   100000.0, 60.0, 2.0,    100.0, REF_PI / 6.0},
        {"100k_10Hz_Q10",        100000.0, 10.0, 0.5,     50.0, 0.0},
        {"100k_1Hz_Q5",          100000.0,  1.0, 0.1,     20.0, 0.0},
        {"100k_1Hz_Q5000_ss",    100000.0,  1.0, 0.0001,  20.0, 0.0},
    };

    printf("=== Phase 4 Stationary & Quantized Frequency Response Validation ===\n");
    printf("| %-20s | H_gainErr%% | H_phErr_d | SS_relRMS_AB | SS_gainErr%% | SS_phErr_d |\n",
           "Case");

    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        const st_case_t *tc = &cases[i];
        const pidr_resonator_config_t r = {
            .frequency_hz = (float)tc->f0,
            .kr = (float)tc->kr,
            .damping_hz = (float)tc->fc,
            .phase_lead_rad = (float)tc->phi,
        };
        const pidr_config_t cfg = {
            .sample_rate_hz = (float)tc->fs, .kp = 0.0f,
            .output_min = -1e9f, .output_max = 1e9f,
            .resonators = &r, .resonator_count = 1U,
        };
        pidr_resonator_coeff_t coeffs[1];
        pidr_resonator_state_t states[1], ws_states[1];
        const pidr_model_storage_t ms = {coeffs, 1U};
        const pidr_instance_storage_t is = {states, 1U, NULL, 0U};
        pidr_workspace_t ws = {ws_states, NULL, 1U};
        pidr_model_t model;
        pidr_controller_t ctrl;
        CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
        CHECK(pidr_init(&ctrl, &model, &is, &ws) == PIDR_OK);

        /* 1. Direct discrete frequency response of the quantized float coefficients */
        double hr = 0.0, hi = 0.0, pr = 0.0, pi = 0.0, qr = 0.0, qi = 0.0;
        eval_quantized_freq_response(&coeffs[0], tc->fs, tc->f0,
                                     &hr, &hi, &pr, &pi, &qr, &qi);
        const double h_mag = hypot(hr, hi);
        const double h_ph = atan2(hi, hr);
        const double h_gain_err_pct = 100.0 * fabs(h_mag - tc->kr) / tc->kr;
        const double h_ph_err_deg = fabs(h_ph - tc->phi) * (180.0 / REF_PI);

        /* 2. Steady-state phasor initialization for e[k] = sin(w*k) = Im(e^(j*w*k)):
         *    At k = -1 (state before k = 0):
         *      e[-1] = sin(-w)
         *      p[-1] = Im(P * e^(-j*w)) = pr*(-sin(w)) + pi*cos(w)
         *      q[-1] = Im(Q * e^(-j*w)) = qr*(-sin(w)) + qi*cos(w) */
        const double w = 2.0 * REF_PI * tc->f0 / tc->fs;
        const double cw = cos(w), sw = sin(w);
        const double p_init = -pr * sw + pi * cw;
        const double q_init = -qr * sw + qi * cw;
        const double e_init = -sw;

        ctrl.states[0].p = (float)p_init;
        ctrl.states[0].q = (float)q_init;
        ctrl.previous_error = (float)e_init;

        const ref_resonator_params_t rp = {tc->f0, tc->kr, tc->fc, tc->phi};
        ref_sogi_inc_double_t ref_b;
        CHECK(ref_sogi_inc_init(&ref_b, tc->fs, &rp, 1.0));
        ref_b.p = p_init;
        ref_b.q = q_init;
        ref_b.prev_error = e_init;

        /* Simulate 3 exact cycles from stationary state (up to 300k samples for 1 Hz) */
        const unsigned long long n_cyc = 3ULL;
        const unsigned long long spc = (unsigned long long)llround(tc->fs / tc->f0);
        const unsigned long long total = n_cyc * spc;

        double sum_sq_err = 0.0, sum_sq_ref = 0.0;
        double cs_a = 0.0, cc_a = 0.0, cs_b = 0.0, cc_b = 0.0;
        for (unsigned long long k = 0ULL; k < total; ++k) {
            const double ang = w * (double)k;
            const double s = sin(ang), c_v = cos(ang);
            const float ef = (float)s;
            float ua = 0.0f;
            CHECK(pidr_update(&ctrl, ef, 0.0f, &ua) == PIDR_OK);
            const double ub = ref_sogi_inc_step(&ref_b, (double)ef);
            const double d = (double)ua - ub;
            sum_sq_err += d * d;
            sum_sq_ref += ub * ub;
            cs_a += (double)ua * s;
            cc_a += (double)ua * c_v;
            cs_b += ub * s;
            cc_b += ub * c_v;
        }
        const double inv_n = 2.0 / (double)total;
        const double ga = hypot(cs_a * inv_n, cc_a * inv_n);
        const double pa = atan2(cc_a, cs_a);
        const double gb = hypot(cs_b * inv_n, cc_b * inv_n);
        const double pb = atan2(cc_b, cs_b);
        const double ss_rel = sqrt(sum_sq_err / sum_sq_ref);
        const double ss_gerr = 100.0 * fabs(ga - gb) / gb;
        const double ss_perr = fabs(pa - pb) * (180.0 / REF_PI);

        printf("| %-20s | %9.5f%% | %9.5f | %12.3e | %10.5f%% | %10.5f |\n",
               tc->name, h_gain_err_pct, h_ph_err_deg, ss_rel, ss_gerr, ss_perr);

        CHECK(h_gain_err_pct < 0.05);
        CHECK(h_ph_err_deg < 0.05);
        CHECK(ss_rel < 5e-4);
    }
    return 0;
}

int main(void) {
    if (test_strict_bit_exact_regression_vs_esp_pr() != 0) return 1;
    if (test_stationary_and_freq_response_validation() != 0) return 1;
    printf("[test_phase4_pr_regression] PASS (%d checks)\n", g_checks);
    return 0;
}
