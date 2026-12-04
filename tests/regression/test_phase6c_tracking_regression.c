/*
 * Phase 6C Regression, Mathematical Equivalence, and Preliminary Closed-Loop Suite
 *
 * 1. Two-stage (internal AW + external residual tracking) vs single-stage
 *    (alpha * (u_actual - v)) in float and vs independent double reference.
 * 2. Regression vs esp_pr (9203077) external tracking API (esp_pr_apply_tracking).
 * 3. Preliminary closed-loop simulations (1st-order & 2nd-order plants, static &
 *    dynamic external actuator limits, prolonged saturation, reference reversal),
 *    comparing WITH vs WITHOUT external tracking.
 */

#include "embedded_pidr.h"
#include "esp_pr.h"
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

/* 1. Two-stage vs single-stage equivalence (float & double) */
static int run_two_stage_equivalence(const char *label,
                                     bool with_i,
                                     bool with_d,
                                     size_t n_res,
                                     bool with_phase)
{
    const float fs = 10000.0f;
    const float tt = 0.005f;
    const float lim_int = 6.0f;
    const float lim_ext = 3.5f; /* tighter external actuator limit */

    pidr_resonator_config_t rcfg[2] = {
        { 60.0f,  50.0f, 1.5f, with_phase ? 0.30f : 0.0f, 0.0f },
        { 180.0f, 20.0f, 2.5f, with_phase ? -0.20f : 0.0f, 0.0f }
    };

    /* Controller A: two-stage (internal clamp +-6.0, then external clamp +-3.5 via tracking) */
    pidr_config_t cfg_a;
    memset(&cfg_a, 0, sizeof(cfg_a));
    cfg_a.sample_rate_hz = fs;
    cfg_a.kp = 1.5f;
    cfg_a.ki = with_i ? 40.0f : 0.0f;
    cfg_a.kd = with_d ? 0.001f : 0.0f;
    cfg_a.derivative_filter_tau_s = with_d ? 0.003f : 0.0f;
    cfg_a.output_min = -lim_int;
    cfg_a.output_max = lim_int;
    cfg_a.anti_windup_tracking_time_s = tt;
    cfg_a.resonators = (n_res > 0U) ? rcfg : NULL;
    cfg_a.resonator_count = n_res;

    /* Controller B: single-stage (internal limits wide +-1e6, all AW applied via tracking at +-3.5) */
    pidr_config_t cfg_b = cfg_a;
    cfg_b.output_min = -1e6f;
    cfg_b.output_max = 1e6f;

    pidr_resonator_coeff_t ca[2], cb[2];
    pidr_resonator_state_t sa[2], sb[2], wsa[2], wsb[2];
    pidr_model_storage_t msa = { ca, n_res }, msb = { cb, n_res };
    pidr_instance_storage_t isa = { sa, n_res, NULL, 0U }, isb = { sb, n_res, NULL, 0U };
    pidr_workspace_t ws_a = { wsa, NULL, n_res }, ws_b = { wsb, NULL, n_res };
    pidr_model_t ma, mb;
    pidr_controller_t ctrla, ctrlb;

    CHECK(pidr_prepare(&ma, &cfg_a, (n_res > 0U) ? &msa : NULL) == PIDR_OK);
    CHECK(pidr_prepare(&mb, &cfg_b, (n_res > 0U) ? &msb : NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrla, &ma, (n_res > 0U) ? &isa : NULL, (n_res > 0U) ? &ws_a : NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrlb, &mb, (n_res > 0U) ? &isb : NULL, (n_res > 0U) ? &ws_b : NULL) == PIDR_OK);

    /* Independent double-precision single-stage reference at +-lim_ext */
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
        double r_share = with_i ? 0.5 : 1.0;
        dcfg.weight_r[j] = r_share * ((double)rcfg[j].kr / 70.0);
    }
    ref_pidr_double_t dref;
    CHECK(ref_pidr_init(&dref, &dcfg));

    double max_2vs1_i = 0.0;
    double max_2vs1_r = 0.0;
    double max_2vsd_i = 0.0;
    double max_2vsd_r = 0.0;
    int both_sat_steps = 0;

    for (int k = 0; k < 1200; ++k) {
        const float r_in = 2.0f + 4.0f * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs);
        const float y_in = 0.3f * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);

        float ua = 0.0f, ub = 0.0f;
        CHECK(pidr_update(&ctrla, r_in, y_in, &ua) == PIDR_OK);
        CHECK(pidr_update(&ctrlb, r_in, y_in, &ub) == PIDR_OK);
        const float u_act_a = clampf_local(ua, -lim_ext, lim_ext);
        const float u_act_b = clampf_local(ub, -lim_ext, lim_ext);
        if (ctrla.diagnostics.saturated && fabsf(u_act_a - ua) > 0.0f) {
            both_sat_steps++;
        }
        CHECK(pidr_apply_tracking_for_sample(&ctrla, pidr_get_sample_id(&ctrla), u_act_a) == PIDR_OK);
        CHECK(pidr_apply_tracking_for_sample(&ctrlb, pidr_get_sample_id(&ctrlb), u_act_b) == PIDR_OK);
        (void)ref_pidr_step(&dref, (double)r_in, (double)y_in);

        max_2vs1_i = fmax(max_2vs1_i, fabs((double)ctrla.integral_state - (double)ctrlb.integral_state));
        max_2vsd_i = fmax(max_2vsd_i, fabs((double)ctrla.integral_state - dref.integral));
        for (size_t j = 0U; j < n_res; ++j) {
            max_2vs1_r = fmax(max_2vs1_r, fabs((double)sa[j].p - (double)sb[j].p));
            max_2vs1_r = fmax(max_2vs1_r, fabs((double)sa[j].q - (double)sb[j].q));
            max_2vsd_r = fmax(max_2vsd_r, fabs((double)sa[j].p - dref.branches[j].p));
            max_2vsd_r = fmax(max_2vsd_r, fabs((double)sa[j].q - dref.branches[j].q));
        }
    }

    printf("[test_phase6c_regression] eq %-12s | dual_sat=%4d | 2st_vs_1st(I=%.2e,R=%.2e) | vs_dbl(I=%.2e,R=%.2e)\n",
           label, both_sat_steps, max_2vs1_i, max_2vs1_r, max_2vsd_i, max_2vsd_r);
    CHECK(both_sat_steps > 200);
    /* Two-stage vs single-stage FMA rounding over 1200 coupled steps tracks
     * the natural float-vs-double precision floor (~1e-4 for Q=20 PIDR). */
    CHECK(max_2vs1_i < 2e-4);
    CHECK(max_2vs1_r < 3e-4);
    CHECK(max_2vsd_i < 2e-4);
    CHECK(max_2vsd_r < 3e-4);
    return 0;
}

/* 2. Regression vs esp_pr (9203077) external tracking API */
static int run_esp_pr_external_regression(const char *label, bool with_phase)
{
    const float fs = 10000.0f;
    const float tt = 0.005f;
    const float lim_ext = 3.5f;

    const esp_pr_resonator_config_t eres[2] = {
        { 60.0f,  50.0f, 1.5f, with_phase ? 0.30f : 0.0f },
        { 180.0f, 20.0f, 2.5f, with_phase ? -0.20f : 0.0f }
    };
    const esp_pr_config_t ecfg = {
        .sample_rate_hz = fs, .kp = 1.2f,
        .output_min = -1e6f, .output_max = 1e6f,
        .anti_windup_tracking_time_s = tt,
        .resonators = eres, .resonator_count = 2U,
        .tracking_mode = ESP_PR_TRACKING_EXTERNAL
    };
    esp_pr_model_t emodel;
    esp_pr_t ectrl;
    CHECK(esp_pr_prepare(&emodel, &ecfg) == ESP_OK);
    CHECK(esp_pr_init(&ectrl, &emodel) == ESP_OK);

    const pidr_resonator_config_t pres[2] = {
        { 60.0f,  50.0f, 1.5f, with_phase ? 0.30f : 0.0f, 0.0f },
        { 180.0f, 20.0f, 2.5f, with_phase ? -0.20f : 0.0f, 0.0f }
    };
    pidr_resonator_coeff_t pcoeffs[2];
    pidr_resonator_state_t pstates[2], pws[2];
    pidr_model_storage_t pms = { pcoeffs, 2U };
    pidr_instance_storage_t pis = { pstates, 2U, NULL, 0U };
    pidr_workspace_t ws = { pws, NULL, 2U };
    pidr_config_t pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.sample_rate_hz = fs;
    pcfg.kp = 1.2f;
    pcfg.output_min = -1e6f;
    pcfg.output_max = 1e6f;
    pcfg.anti_windup_tracking_time_s = tt;
    pcfg.resonators = pres;
    pcfg.resonator_count = 2U;

    pidr_model_t pmodel;
    pidr_controller_t pctrl;
    CHECK(pidr_prepare(&pmodel, &pcfg, &pms) == PIDR_OK);
    CHECK(pidr_init(&pctrl, &pmodel, &pis, &ws) == PIDR_OK);

    double max_state_diff = 0.0;
    double max_out_diff = 0.0;
    for (int k = 0; k < 1000; ++k) {
        const float r_in = 3.5f * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs);
        const float y_in = 0.2f * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);
        float ue = 0.0f, up = 0.0f;
        CHECK(esp_pr_update(&ectrl, r_in, y_in, &ue) == ESP_OK);
        CHECK(pidr_update(&pctrl, r_in, y_in, &up) == PIDR_OK);

        const float u_act_e = clampf_local(ue, -lim_ext, lim_ext);
        const float u_act_p = clampf_local(up, -lim_ext, lim_ext);
        /* Note: in ESP_PR_TRACKING_EXTERNAL, esp_pr sets correction_alpha=0 because
         * the external coordinator supplies alpha*(u_act - u_req) directly. */
        const float corr_e = pmodel.aw_alpha * (u_act_e - ue);
        CHECK(esp_pr_apply_tracking(&ectrl, corr_e) == ESP_OK);
        CHECK(pidr_apply_tracking(&pctrl, u_act_p) == PIDR_OK);

        max_out_diff = fmax(max_out_diff, fabs((double)up - (double)ue));
        for (size_t j = 0U; j < 2U; ++j) {
            max_state_diff = fmax(max_state_diff, fabs((double)pstates[j].p - (double)ectrl.branches[j].p));
            max_state_diff = fmax(max_state_diff, fabs((double)pstates[j].q - (double)ectrl.branches[j].q));
        }
    }
    CHECK(max_out_diff < 1e-5);
    CHECK(max_state_diff < 1e-5);
    printf("[test_phase6c_regression] vs esp_pr %-8s | max_state=%.2e | max_out=%.2e\n",
           label, max_state_diff, max_out_diff);
    return 0;
}

/* 3. Preliminary closed-loop simulations (1st-order & 2nd-order plants, WITH vs WITHOUT tracking) */
typedef struct {
    double ise;
    double max_abs_i;
    double max_overshoot;
} sim_metrics_t;

static sim_metrics_t run_closed_loop_plant(bool second_order, bool use_ext_tracking)
{
    const float fs = 2000.0f;
    const double dt = 1.0 / (double)fs;
    const pidr_resonator_config_t rcfg[2] = {
        { 60.0f,  30.0f, 1.5f, 0.15f, 0.0f },
        { 180.0f, 10.0f, 2.0f, 0.0f,  0.0f }
    };
    pidr_resonator_coeff_t coeffs[2];
    pidr_resonator_state_t states[2], ws_states[2];
    pidr_model_storage_t ms = { coeffs, 2U };
    pidr_instance_storage_t is = { states, 2U, NULL, 0U };
    pidr_workspace_t ws = { ws_states, NULL, 2U };

    pidr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = fs;
    cfg.kp = 1.5f;
    cfg.ki = 60.0f;
    cfg.kd = second_order ? 0.008f : 0.0f;
    cfg.derivative_filter_tau_s = second_order ? 0.005f : 0.0f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.015f;
    cfg.resonators = rcfg;
    cfg.resonator_count = 2U;
    cfg.derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT;

    pidr_model_t model;
    pidr_controller_t ctrl;
    pidr_prepare(&model, &cfg, &ms);
    pidr_init(&ctrl, &model, &is, &ws);

    double y = 0.0;
    double dy = 0.0;
    sim_metrics_t m = { 0.0, 0.0, 0.0 };

    /* 2000 steps (1.0 s):
     *   0..699:    high step ref = +6.0 (prolonged external actuator saturation at +-3.0 / dynamic +-2.2)
     *   700..1399: reversal to ref = -1.0 (measures recovery & overshoot)
     *   1400..1999: settle at ref = +1.0 + 0.5*sin(60Hz) */
    for (int k = 0; k < 2000; ++k) {
        double ref = 1.0 + 0.3 * sin(2.0 * 3.14159265358979323846 * 60.0 * (double)k * dt);
        if (k < 700) {
            ref = 6.0;
        } else if (k < 1400) {
            ref = -1.0;
        }

        float u_cmd = 0.0f;
        pidr_update(&ctrl, (float)ref, (float)y, &u_cmd);

        /* Dynamic external actuator limit: tighter during k in [200, 600] */
        const float ext_lim = (k >= 200 && k < 600) ? 2.2f : 3.2f;
        const float u_act = clampf_local(u_cmd, -ext_lim, ext_lim);

        if (use_ext_tracking) {
            pidr_apply_tracking_for_sample(&ctrl, pidr_get_sample_id(&ctrl), u_act);
        }

        /* Plant update */
        if (!second_order) {
            /* 1st order: tau * dy/dt + y = 1.5 * u, tau = 0.08 s */
            y += dt * ((-y + 1.5 * (double)u_act) / 0.08);
        } else {
            /* 2nd order: wn = 35 rad/s, zeta = 0.45, DC gain = 1.5 */
            const double wn = 35.0;
            const double zeta = 0.45;
            const double ddy = wn * wn * (1.5 * (double)u_act - y) - 2.0 * zeta * wn * dy;
            dy += dt * ddy;
            y += dt * dy;
        }

        const double err = ref - y;
        if (k >= 700) {
            m.ise += err * err * dt;
        }
        if (fabs((double)ctrl.integral_state) > m.max_abs_i) {
            m.max_abs_i = fabs((double)ctrl.integral_state);
        }
        if (k >= 700 && k < 1400 && y > 0.0) {
            /* Positive hang-over after negative reversal */
            if (y > m.max_overshoot) m.max_overshoot = y;
        }
    }
    return m;
}

int main(void)
{
    printf("=== Phase 6C Regression, Equivalence & Closed-Loop Suite ===\n");
    if (run_two_stage_equivalence("PID_fixed",    true,  true,  0U, false) != 0) return 1;
    if (run_two_stage_equivalence("PR_no_phase",  false, false, 2U, false) != 0) return 1;
    if (run_two_stage_equivalence("PR_phase",     false, false, 2U, true)  != 0) return 1;
    if (run_two_stage_equivalence("PIDR_no_ph",   true,  true,  2U, false) != 0) return 1;
    if (run_two_stage_equivalence("PIDR_phase",   true,  true,  2U, true)  != 0) return 1;

    if (run_esp_pr_external_regression("no_phase", false) != 0) return 1;
    if (run_esp_pr_external_regression("phase",    true)  != 0) return 1;

    const sim_metrics_t p1_no = run_closed_loop_plant(false, false);
    const sim_metrics_t p1_tr = run_closed_loop_plant(false, true);
    printf("[test_phase6c_closed_loop] Plant1_1stOrd | NO_TRK(ISE=%.4f, max|I|=%.2f) vs TRK(ISE=%.4f, max|I|=%.2f)\n",
           p1_no.ise, p1_no.max_abs_i, p1_tr.ise, p1_tr.max_abs_i);
    CHECK(p1_tr.ise < p1_no.ise * 0.85);
    CHECK(p1_tr.max_abs_i < p1_no.max_abs_i * 0.5);

    const sim_metrics_t p2_no = run_closed_loop_plant(true, false);
    const sim_metrics_t p2_tr = run_closed_loop_plant(true, true);
    printf("[test_phase6c_closed_loop] Plant2_2ndOrd | NO_TRK(ISE=%.4f, max|I|=%.2f) vs TRK(ISE=%.4f, max|I|=%.2f)\n",
           p2_no.ise, p2_no.max_abs_i, p2_tr.ise, p2_tr.max_abs_i);
    CHECK(p2_tr.ise < p2_no.ise * 0.92);
    CHECK(p2_tr.max_abs_i < p2_no.max_abs_i * 0.5);

    printf("PASS: test_phase6c_tracking_regression (%d checks)\n", g_checks);
    return 0;
}
