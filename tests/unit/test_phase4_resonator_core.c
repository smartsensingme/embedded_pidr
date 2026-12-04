/*
 * Phase 4 Unit & Scalability Test Suite: Portable Resonator Core.
 * Covers:
 *   - Scalability: N = 0, 1, 3, 5, 16, 17, 32, 64, 128 resonators
 *   - Linear superposition vs independent Ref B (double) for N > 16
 *   - Transactional rollback on failure at start (0), middle (N/2), end (N-1)
 *   - Two-pass prepare atomicity on invalid params and Jury instability
 *   - Zero-gain branch with nonzero phase does not activate phase path
 *   - Optional diagnostics, shared model, serialized workspace reuse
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

static int test_prepare_validation_jury_and_atomicity(void) {
    pidr_resonator_config_t res[2] = {
        {.frequency_hz = 60.0f, .kr = 100.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.0f},
        {.frequency_hz = 180.0f, .kr = 50.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.2f},
    };
    pidr_resonator_coeff_t coeffs[2];
    const pidr_model_storage_t ms = {coeffs, 2U};
    pidr_config_t cfg = {
        .sample_rate_hz = 10000.0f, .kp = 1.0f,
        .output_min = -100.0f, .output_max = 100.0f,
        .resonators = res, .resonator_count = 2U,
    };
    pidr_model_t model;
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
    CHECK(model.phase_compensated);

    const pidr_model_t saved_model = model;
    pidr_resonator_coeff_t saved_coeffs[2];
    memcpy(saved_coeffs, coeffs, sizeof(saved_coeffs));

    /* Invalid second branch: frequency = 0, negative, at Nyquist, damping = 0, kr < 0, NaN */
    const float bad_freqs[] = {0.0f, -60.0f, 5000.0f, 6000.0f, NAN, INFINITY};
    for (size_t i = 0U; i < sizeof(bad_freqs) / sizeof(bad_freqs[0]); ++i) {
        res[1].frequency_hz = bad_freqs[i];
        CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_ERR_INVALID_ARG);
        CHECK(memcmp(&model, &saved_model, sizeof(model)) == 0);
        CHECK(memcmp(coeffs, saved_coeffs, sizeof(saved_coeffs)) == 0);
    }
    res[1].frequency_hz = 180.0f;

    res[1].damping_hz = 0.0f;
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(coeffs, saved_coeffs, sizeof(saved_coeffs)) == 0);
    res[1].damping_hz = 2.0f;

    res[1].kr = -1.0f;
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_ERR_INVALID_ARG);
    CHECK(memcmp(coeffs, saved_coeffs, sizeof(saved_coeffs)) == 0);
    res[1].kr = 50.0f;

    /* Jury instability rejection on 2nd branch (100 kHz / 1 Hz / fc = 1e-13) leaves 1st branch intact */
    cfg.sample_rate_hz = 100000.0f;
    res[1] = (pidr_resonator_config_t){.frequency_hz = 1.0f, .kr = 20.0f, .damping_hz = 1e-13f};
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_ERR_UNSTABLE);
    CHECK(memcmp(&model, &saved_model, sizeof(model)) == 0);
    CHECK(memcmp(coeffs, saved_coeffs, sizeof(saved_coeffs)) == 0);

    /* Zero-gain branch with nonzero phase_lead_rad must NOT activate phase_compensated */
    cfg.sample_rate_hz = 10000.0f;
    res[0] = (pidr_resonator_config_t){.frequency_hz = 60.0f, .kr = 100.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.0f};
    res[1] = (pidr_resonator_config_t){.frequency_hz = 180.0f, .kr = 0.0f, .damping_hz = 2.0f, .phase_lead_rad = 0.7f};
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
    CHECK(!model.phase_compensated);
    CHECK(model.exec_path == PIDR_PATH_PR_NO_PHASE);
    CHECK(coeffs[1].ke == 0.0f && coeffs[1].track_p == 0.0f && coeffs[1].track_q == 0.0f);
    return 0;
}

static int test_transactional_failure_start_middle_end(void) {
    enum { N = 16 };
    pidr_resonator_config_t res[N];
    pidr_resonator_coeff_t coeffs[N];
    pidr_resonator_state_t states[N], ws_states[N], saved_states[N];
    float diag_out[N], ws_out[N], saved_diag[N];

    for (size_t i = 0U; i < N; ++i) {
        res[i] = (pidr_resonator_config_t){
            .frequency_hz = 60.0f * (float)(i + 1U),
            .kr = 20.0f,
            .damping_hz = 2.0f,
            .phase_lead_rad = (i % 2U == 0U) ? 0.0f : 0.25f,
        };
    }

    const pidr_config_t cfg = {
        .sample_rate_hz = 10000.0f, .kp = 1.0f,
        .output_min = -1000.0f, .output_max = 1000.0f,
        .resonators = res, .resonator_count = N,
    };
    const pidr_model_storage_t ms = {coeffs, N};
    const pidr_instance_storage_t is = {states, N, diag_out, N};
    pidr_workspace_t ws = {ws_states, ws_out, N};
    pidr_model_t model;
    pidr_controller_t ctrl;

    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, &is, &ws) == PIDR_OK);

    /* Advance 5 valid steps */
    float out = 0.0f;
    for (int k = 0; k < 5; ++k) {
        CHECK(pidr_update(&ctrl, 0.5f, 0.0f, &out) == PIDR_OK);
    }
    CHECK(pidr_get_sample_id(&ctrl) == 5U);

    /* Inject overflow at start (0), middle (N/2), and end (N-1) */
    const size_t fail_indices[3] = {0U, N / 2U, N - 1U};
    for (size_t t = 0U; t < 3U; ++t) {
        const size_t idx = fail_indices[t];
        const float orig_p = states[idx].p;
        states[idx].p = FLT_MAX;
        memcpy(saved_states, states, sizeof(saved_states));
        memcpy(saved_diag, diag_out, sizeof(saved_diag));
        const pidr_controller_t saved_ctrl = ctrl;

        out = 777.0f;
        CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_ERR_NUMERIC);
        CHECK(out == 777.0f);
        CHECK(memcmp(&ctrl, &saved_ctrl, sizeof(ctrl)) == 0);
        CHECK(memcmp(states, saved_states, sizeof(saved_states)) == 0);
        CHECK(memcmp(diag_out, saved_diag, sizeof(saved_diag)) == 0);
        CHECK(pidr_get_sample_id(&ctrl) == 5U);

        /* Restore state and confirm subsequent valid update succeeds */
        states[idx].p = orig_p;
    }

    /* Missing workspace fails cleanly without mutating state */
    ctrl.workspace = NULL;
    CHECK(pidr_update(&ctrl, 0.5f, 0.0f, &out) == PIDR_ERR_INVALID_STATE);
    CHECK(pidr_attach_workspace(&ctrl, &ws) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 0.5f, 0.0f, &out) == PIDR_OK);
    CHECK(pidr_get_sample_id(&ctrl) == 6U);
    return 0;
}

static int test_scalability_0_to_128_resonators(void) {
    /* Test N = 0, 1, 3, 5, 16, 17, 32, 64, 128 with linear superposition check vs Ref B */
    const size_t counts[] = {0U, 1U, 3U, 5U, 16U, 17U, 32U, 64U, 128U};
    enum { MAX_N = 128 };
    static pidr_resonator_config_t res[MAX_N];
    static pidr_resonator_coeff_t coeffs[MAX_N];
    static pidr_resonator_state_t states_a[MAX_N], states_b[MAX_N], ws_states[MAX_N];
    static float diag_a[MAX_N], ws_out[MAX_N], diag_copy[MAX_N];
    static ref_sogi_inc_double_t ref_b[MAX_N];

    const double fs = 20000.0; /* Nyquist = 10 kHz > 128 * 50 Hz = 6400 Hz */

    for (size_t ci = 0U; ci < sizeof(counts) / sizeof(counts[0]); ++ci) {
        const size_t n = counts[ci];
        for (size_t i = 0U; i < n; ++i) {
            res[i] = (pidr_resonator_config_t){
                .frequency_hz = 50.0f * (float)(i + 1U),
                .kr = 10.0f,
                .damping_hz = 2.0f,
                .phase_lead_rad = (i % 3U == 0U) ? 0.2f : 0.0f,
            };
            const ref_resonator_params_t rp = {
                .frequency_hz = (double)res[i].frequency_hz,
                .kr = (double)res[i].kr,
                .damping_hz = (double)res[i].damping_hz,
                .phase_lead_rad = (double)res[i].phase_lead_rad,
            };
            CHECK(ref_sogi_inc_init(&ref_b[i], fs, &rp, 1.0));
        }

        const pidr_config_t cfg = {
            .sample_rate_hz = (float)fs,
            .kp = 1.5f,
            .output_min = -1e6f,
            .output_max = 1e6f,
            .resonators = (n > 0U) ? res : NULL,
            .resonator_count = n,
        };
        const pidr_model_storage_t ms = {coeffs, n};
        const pidr_instance_storage_t is_a = {states_a, n, diag_a, n};
        const pidr_instance_storage_t is_b = {states_b, n, NULL, 0U}; /* no diag */
        pidr_workspace_t ws = {ws_states, ws_out, n};

        pidr_model_t model;
        pidr_controller_t ctrl_a, ctrl_b;
        CHECK(pidr_prepare(&model, &cfg, (n > 0U) ? &ms : NULL) == PIDR_OK);
        CHECK(pidr_init(&ctrl_a, &model, (n > 0U) ? &is_a : NULL, (n > 0U) ? &ws : NULL) == PIDR_OK);
        CHECK(pidr_init(&ctrl_b, &model, (n > 0U) ? &is_b : NULL, (n > 0U) ? &ws : NULL) == PIDR_OK);

        /* Run 120 samples; verify ctrl_a == ctrl_b (shared model & serialized workspace)
         * and verify linear superposition against double Ref B! */
        double max_rel = 0.0;
        for (int k = 0; k < 120; ++k) {
            const float e = sinf(2.0f * (float)REF_PI * 50.0f * (float)k / (float)fs) +
                            0.3f * cosf(2.0f * (float)REF_PI * 350.0f * (float)k / (float)fs);
            float ua = 0.0f, ub = 0.0f;
            CHECK(pidr_update(&ctrl_a, e, 0.0f, &ua) == PIDR_OK);
            CHECK(pidr_update(&ctrl_b, e, 0.0f, &ub) == PIDR_OK);
            CHECK(ua == ub); /* bit-exact between diag and no-diag instances */

            double u_ref = 1.5 * (double)e;
            for (size_t i = 0U; i < n; ++i) {
                u_ref += ref_sogi_inc_step(&ref_b[i], (double)e);
            }
            const double err = fabs((double)ua - u_ref);
            const double denom = fmax(1.0, fabs(u_ref));
            if (err / denom > max_rel) {
                max_rel = err / denom;
            }
        }
        CHECK(max_rel < 5e-5);

        if (n > 0U) {
            pidr_diagnostics_t d;
            CHECK(pidr_get_diagnostics(&ctrl_a, &d, diag_copy, n) == PIDR_OK);
            double sum_ind = 0.0;
            for (size_t i = 0U; i < n; ++i) {
                sum_ind += (double)diag_copy[i];
            }
            CHECK(fabs(sum_ind - (double)d.resonant_total) < 1e-3);
            /* ctrl_b has no diag_resonator_outputs -> must return UNSUPPORTED */
            CHECK(pidr_get_diagnostics(&ctrl_b, &d, diag_copy, n) == PIDR_ERR_UNSUPPORTED);
            CHECK(pidr_get_diagnostics(&ctrl_b, &d, NULL, 0U) == PIDR_OK);
        }
    }
    return 0;
}

int main(void) {
    if (test_prepare_validation_jury_and_atomicity() != 0) return 1;
    if (test_transactional_failure_start_middle_end() != 0) return 1;
    if (test_scalability_0_to_128_resonators() != 0) return 1;
    printf("[test_phase4_resonator_core] PASS (%d checks, N=0..128 verified)\n", g_checks);
    return 0;
}
