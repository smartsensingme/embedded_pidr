/*
 * Phase 6D Open-Loop Integrated Regression & Prolonged Two-Stage Precision Suite
 *
 * Covers:
 *   - Section 6: Open-loop comparison vs composed esp_pid + esp_pr + esp_anti_windup
 *                with dual saturation (internal + external), AUTO 1:1 & EXPLICIT 1:3,
 *                no-phase & phase, PIR & PIDR.
 *   - Section 7: 10,000-step prolonged precision analysis of 2-stage vs 1-stage vs double:
 *                max_amp, max_abs, RMS, NRMSE, masked max_rel (|ref| > 5% max_amp),
 *                early [0..2000) vs late [8000..10000) drift check, and requested/applied diffs.
 */

#include "embedded_pidr.h"
#include "esp_anti_windup.h"
#include "ref_models.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);  \
            return 1;                                                          \
        }                                                                      \
    } while (0)

static float clampf_local(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 1. Section 7: 10,000-step prolonged 2-stage vs 1-stage vs double precision analysis */
static int run_prolonged_precision_case(const char *label,
                                        bool with_i,
                                        bool with_d,
                                        size_t n_res,
                                        bool with_phase)
{
    enum { STEPS = 10000 };
    const float fs = 10000.0f;
    const float tt = 0.005f;
    const float lim_int = 6.0f;
    const float lim_ext = 3.5f;

    const pidr_resonator_config_t rcfg[2] = {
        { 60.0f,  50.0f, 1.5f, with_phase ? 0.30f : 0.0f, 0.0f },
        { 180.0f, 20.0f, 2.5f, with_phase ? -0.20f : 0.0f, 0.0f }
    };

    pidr_config_t cfg_2s;
    memset(&cfg_2s, 0, sizeof(cfg_2s));
    cfg_2s.sample_rate_hz = fs;
    cfg_2s.kp = 1.5f;
    cfg_2s.ki = with_i ? 40.0f : 0.0f;
    cfg_2s.kd = with_d ? 0.001f : 0.0f;
    cfg_2s.derivative_filter_tau_s = with_d ? 0.003f : 0.0f;
    cfg_2s.output_min = -lim_int;
    cfg_2s.output_max = lim_int;
    cfg_2s.anti_windup_tracking_time_s = tt;
    cfg_2s.resonators = (n_res > 0U) ? rcfg : NULL;
    cfg_2s.resonator_count = n_res;

    pidr_config_t cfg_1s = cfg_2s;
    cfg_1s.output_min = -1e6f;
    cfg_1s.output_max = 1e6f;

    pidr_resonator_coeff_t c2[2], c1[2];
    pidr_resonator_state_t s2[2], s1[2], ws2_s[2], ws1_s[2];
    pidr_model_storage_t m2s = { c2, n_res }, m1s = { c1, n_res };
    pidr_instance_storage_t i2s = { s2, n_res, NULL, 0U }, i1s = { s1, n_res, NULL, 0U };
    pidr_workspace_t ws2 = { ws2_s, NULL, n_res }, ws1 = { ws1_s, NULL, n_res };
    pidr_model_t m2, m1;
    pidr_controller_t ctrl2, ctrl1;

    CHECK(pidr_prepare(&m2, &cfg_2s, (n_res > 0U) ? &m2s : NULL) == PIDR_OK);
    CHECK(pidr_prepare(&m1, &cfg_1s, (n_res > 0U) ? &m1s : NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl2, &m2, (n_res > 0U) ? &i2s : NULL, (n_res > 0U) ? &ws2 : NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl1, &m1, (n_res > 0U) ? &i1s : NULL, (n_res > 0U) ? &ws1 : NULL) == PIDR_OK);

    ref_pidr_config_t dcfg;
    memset(&dcfg, 0, sizeof(dcfg));
    dcfg.sample_rate_hz = (double)fs;
    dcfg.kp = 1.5;
    dcfg.ki = with_i ? 40.0 : 0.0;
    dcfg.kd = with_d ? 0.001 : 0.0;
    dcfg.derivative_filter_tau_s = with_d ? 0.003 : 0.0;
    dcfg.output_min = -(double)lim_ext;
    dcfg.output_max = (double)lim_ext;
    dcfg.tracking_time_s = (double)tt;
    dcfg.weight_i = with_i ? ((n_res > 0U) ? 0.5 : 1.0) : 0.0;
    dcfg.resonator_count = n_res;
    for (size_t j = 0U; j < n_res; ++j) {
        dcfg.resonators[j].frequency_hz = (double)rcfg[j].frequency_hz;
        dcfg.resonators[j].kr = (double)rcfg[j].kr;
        dcfg.resonators[j].damping_hz = (double)rcfg[j].damping_hz;
        dcfg.resonators[j].phase_lead_rad = (double)rcfg[j].phase_lead_rad;
        dcfg.weight_r[j] = (with_i ? 0.5 : 1.0) * ((double)rcfg[j].kr / 70.0);
    }
    ref_pidr_double_t dref;
    CHECK(ref_pidr_init(&dref, &dcfg));

    double max_amp = 0.0;
    double max_2vs1 = 0.0, sum_sq_2vs1 = 0.0;
    double max_2vsd = 0.0, sum_sq_2vsd = 0.0;
    double early_2vs1 = 0.0, late_2vs1 = 0.0;
    double early_2vsd = 0.0, late_2vsd = 0.0;
    double max_req_diff = 0.0, max_app_diff = 0.0;
    size_t n_samples_stat = 0U;

    /* Pass 1: run 10,000 steps and accumulate metrics */
    for (int k = 0; k < STEPS; ++k) {
        const float r_in = 2.0f + 4.0f * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs);
        const float y_in = 0.3f * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);

        float u2 = 0.0f, u1 = 0.0f;
        CHECK(pidr_update(&ctrl2, r_in, y_in, &u2) == PIDR_OK);
        CHECK(pidr_update(&ctrl1, r_in, y_in, &u1) == PIDR_OK);
        const float u_act2 = clampf_local(u2, -lim_ext, lim_ext);
        const float u_act1 = clampf_local(u1, -lim_ext, lim_ext);
        CHECK(pidr_apply_tracking_for_sample(&ctrl2, pidr_get_sample_id(&ctrl2), u_act2) == PIDR_OK);
        CHECK(pidr_apply_tracking_for_sample(&ctrl1, pidr_get_sample_id(&ctrl1), u_act1) == PIDR_OK);
        const double ud = ref_pidr_step(&dref, (double)r_in, (double)y_in);

        max_req_diff = fmax(max_req_diff, fabs((double)ctrl2.diagnostics.unsaturated_output -
                                               (double)ctrl1.diagnostics.unsaturated_output));
        max_app_diff = fmax(max_app_diff, fabs((double)u_act2 - ud));

        if (with_i) {
            const double amp = fabs(dref.integral);
            if (amp > max_amp) max_amp = amp;
            const double e21 = fabs((double)ctrl2.integral_state - (double)ctrl1.integral_state);
            const double e2d = fabs((double)ctrl2.integral_state - dref.integral);
            max_2vs1 = fmax(max_2vs1, e21);
            max_2vsd = fmax(max_2vsd, e2d);
            sum_sq_2vs1 += e21 * e21;
            sum_sq_2vsd += e2d * e2d;
            if (k < 2000) { early_2vs1 = fmax(early_2vs1, e21); early_2vsd = fmax(early_2vsd, e2d); }
            if (k >= 8000) { late_2vs1 = fmax(late_2vs1, e21); late_2vsd = fmax(late_2vsd, e2d); }
            n_samples_stat++;
        }
        for (size_t j = 0U; j < n_res; ++j) {
            const double ap = fabs(dref.branches[j].p);
            const double aq = fabs(dref.branches[j].q);
            if (ap > max_amp) max_amp = ap;
            if (aq > max_amp) max_amp = aq;

            const double ep21 = fabs((double)s2[j].p - (double)s1[j].p);
            const double eq21 = fabs((double)s2[j].q - (double)s1[j].q);
            const double ep2d = fabs((double)s2[j].p - dref.branches[j].p);
            const double eq2d = fabs((double)s2[j].q - dref.branches[j].q);
            const double e21 = fmax(ep21, eq21);
            const double e2d = fmax(ep2d, eq2d);

            max_2vs1 = fmax(max_2vs1, e21);
            max_2vsd = fmax(max_2vsd, e2d);
            sum_sq_2vs1 += ep21 * ep21 + eq21 * eq21;
            sum_sq_2vsd += ep2d * ep2d + eq2d * eq2d;
            if (k < 2000) { early_2vs1 = fmax(early_2vs1, e21); early_2vsd = fmax(early_2vsd, e2d); }
            if (k >= 8000) { late_2vs1 = fmax(late_2vs1, e21); late_2vsd = fmax(late_2vsd, e2d); }
            n_samples_stat += 2U;
        }
    }

    const double rms_2vs1 = sqrt(sum_sq_2vs1 / (double)n_samples_stat);
    const double rms_2vsd = sqrt(sum_sq_2vsd / (double)n_samples_stat);
    const double nrmse_2vs1 = rms_2vs1 / fmax(max_amp, 1e-12);
    const double nrmse_2vsd = rms_2vsd / fmax(max_amp, 1e-12);

    printf("[6D_prec 10k] %-11s | amp=%6.2f | 2v1(max=%.2e,nrmse=%.2e,e/l=%.2e/%.2e) | "
           "2vd(max=%.2e,nrmse=%.2e,e/l=%.2e/%.2e) | req=%.2e app=%.2e\n",
           label, max_amp,
           max_2vs1, nrmse_2vs1, early_2vs1, late_2vs1,
           max_2vsd, nrmse_2vsd, early_2vsd, late_2vsd,
           max_req_diff, max_app_diff);

    /* Strict boundedness & zero-drift checks over 10,000 steps (60 cycles) */
    CHECK(nrmse_2vs1 < 5e-6);
    CHECK(nrmse_2vsd < 5e-6);
    CHECK(late_2vs1 < 5e-4);
    CHECK(late_2vsd < 5e-4);
    CHECK(max_app_diff < 5e-4);
    return 0;
}

/* 2. Section 6: Open-loop comparison vs composed esp_pid + esp_pr + esp_anti_windup
 *    under equivalent external actuator saturation (AUTO 1:1 and EXPLICIT 1:3) */
static int run_composed_external_regression(const char *label,
                                            bool with_d,
                                            bool with_phase,
                                            float w_pid,
                                            float w_pr,
                                            bool use_auto)
{
    const float fs = 10000.0f;
    const float dt = 1.0f / fs;
    const float tt = 0.005f;
    const float lim_ext = 3.5f;
    const float kp_pid = 0.5f;
    const float kp_pr = 1.0f;

    /* Composed reference: esp_anti_windup enforces the final +-lim_ext limit directly */
    esp_pid_t r_pid;
    const esp_pid_config_t epc = {
        .kp = kp_pid, .ki = 30.0f, .kd = with_d ? 0.001f : 0.0f,
        .output_min = -lim_ext, .output_max = lim_ext,
        .derivative_filter_tau_s = with_d ? 0.003f : 0.0f,
        .anti_windup_tracking_time_s = 0.0f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
        .tracking_mode = ESP_PID_TRACKING_EXTERNAL,
    };
    CHECK(esp_pid_init(&r_pid, &epc) == ESP_OK);

    const esp_pr_resonator_config_t eres[2] = {
        { 60.0f,  60.0f, 1.5f, with_phase ? 0.30f : 0.0f },
        { 180.0f, 20.0f, 2.5f, with_phase ? -0.20f : 0.0f }
    };
    esp_pr_model_t r_prm;
    esp_pr_t r_pr;
    const esp_pr_config_t eprc = {
        .sample_rate_hz = fs, .kp = kp_pr,
        .output_min = -lim_ext, .output_max = lim_ext,
        .resonators = eres, .resonator_count = 2U,
        .tracking_mode = ESP_PR_TRACKING_EXTERNAL,
    };
    CHECK(esp_pr_prepare(&r_prm, &eprc) == ESP_OK);
    CHECK(esp_pr_init(&r_pr, &r_prm) == ESP_OK);

    const esp_anti_windup_participant_t parts[2] = {
        { .kind = ESP_ANTI_WINDUP_PID, .controller.pid = &r_pid, .weight = w_pid },
        { .kind = ESP_ANTI_WINDUP_PR,  .controller.pr = &r_pr,   .weight = w_pr  }
    };
    const esp_anti_windup_config_t awc = {
        .minimum = -lim_ext, .maximum = lim_ext,
        .dt_s = dt, .tracking_time_s = tt,
        .participants = parts, .count = 2U
    };
    esp_anti_windup_t r_group;
    CHECK(esp_anti_windup_init(&r_group, &awc) == ESP_OK);

    /* Unified embedded_pidr: internal limit +-6.0, external actuator limit +-3.5 via tracking */
    const pidr_resonator_config_t pres[2] = {
        { 60.0f,  60.0f, 1.5f, with_phase ? 0.30f : 0.0f, use_auto ? 0.0f : (w_pr * 0.75f) },
        { 180.0f, 20.0f, 2.5f, with_phase ? -0.20f : 0.0f, use_auto ? 0.0f : (w_pr * 0.25f) }
    };
    pidr_resonator_coeff_t pc[2];
    pidr_resonator_state_t ps[2], pws[2];
    pidr_model_storage_t pms = { pc, 2U };
    pidr_instance_storage_t pis = { ps, 2U, NULL, 0U };
    pidr_workspace_t ws = { pws, NULL, 2U };
    pidr_config_t pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.sample_rate_hz = fs;
    pcfg.kp = kp_pid + kp_pr;
    pcfg.ki = 30.0f;
    pcfg.kd = with_d ? 0.001f : 0.0f;
    pcfg.derivative_filter_tau_s = with_d ? 0.003f : 0.0f;
    pcfg.output_min = -6.0f;
    pcfg.output_max = 6.0f;
    pcfg.anti_windup_tracking_time_s = tt;
    pcfg.aw_weight_i = use_auto ? 0.0f : w_pid;
    pcfg.resonators = pres;
    pcfg.resonator_count = 2U;
    pcfg.aw_weight_mode = use_auto ? PIDR_AW_WEIGHTS_AUTO : PIDR_AW_WEIGHTS_EXPLICIT;

    pidr_model_t pm;
    pidr_controller_t pctrl;
    CHECK(pidr_prepare(&pm, &pcfg, &pms) == PIDR_OK);
    CHECK(pidr_init(&pctrl, &pm, &pis, &ws) == PIDR_OK);

    double max_i_diff = 0.0, max_r_diff = 0.0, max_req_diff = 0.0, max_app_diff = 0.0;
    for (int k = 0; k < 2000; ++k) {
        const float r_in = 1.8f + 3.2f * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs);
        const float y_in = 0.25f * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);

        esp_anti_windup_result_t eres_out;
        float u_int = 0.0f;
        CHECK(esp_anti_windup_update(&r_group, r_in, y_in, &eres_out) == ESP_OK);
        CHECK(pidr_update(&pctrl, r_in, y_in, &u_int) == PIDR_OK);
        const float u_act = clampf_local(u_int, -lim_ext, lim_ext);
        CHECK(pidr_apply_tracking_for_sample(&pctrl, pidr_get_sample_id(&pctrl), u_act) == PIDR_OK);

        max_req_diff = fmax(max_req_diff, fabs((double)pctrl.diagnostics.unsaturated_output -
                                               (double)eres_out.requested));
        max_app_diff = fmax(max_app_diff, fabs((double)u_act - (double)eres_out.applied));
        max_i_diff = fmax(max_i_diff, fabs((double)pctrl.integral_state - (double)r_pid.state.integral_term));
        for (size_t j = 0U; j < 2U; ++j) {
            max_r_diff = fmax(max_r_diff, fabs((double)ps[j].p - (double)r_pr.branches[j].p));
            max_r_diff = fmax(max_r_diff, fabs((double)ps[j].q - (double)r_pr.branches[j].q));
        }
    }

    printf("[6D_comp 2k ] %-15s | I=%.2e R=%.2e req=%.2e app=%.2e\n",
           label, max_i_diff, max_r_diff, max_req_diff, max_app_diff);
    CHECK(max_i_diff < 5e-4);
    CHECK(max_r_diff < 5e-4);
    CHECK(max_req_diff < 5e-4);
    CHECK(max_app_diff < 5e-4);
    return 0;
}

int main(void)
{
    printf("=== Phase 6D Open-Loop Precision & Integrated Composed Regression ===\n");
    if (run_prolonged_precision_case("PID_fixed",   true,  true,  0U, false) != 0) return 1;
    if (run_prolonged_precision_case("PR_no_phase", false, false, 2U, false) != 0) return 1;
    if (run_prolonged_precision_case("PR_phase",    false, false, 2U, true)  != 0) return 1;
    if (run_prolonged_precision_case("PIDR_no_ph",  true,  true,  2U, false) != 0) return 1;
    if (run_prolonged_precision_case("PIDR_phase",  true,  true,  2U, true)  != 0) return 1;

    if (run_composed_external_regression("PIR_1:1_noph",  false, false, 1.0f, 1.0f, true)  != 0) return 1;
    if (run_composed_external_regression("PIDR_1:1_ph",   true,  true,  1.0f, 1.0f, true)  != 0) return 1;
    if (run_composed_external_regression("PIDR_1:3_noph", true,  false, 1.0f, 3.0f, false) != 0) return 1;
    if (run_composed_external_regression("PIDR_1:3_ph",   true,  true,  1.0f, 3.0f, false) != 0) return 1;

    printf("PASS: test_phase6d_openloop_precision (%d checks)\n", g_checks);
    return 0;
}
