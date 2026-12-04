/*
 * Phase 6D Reproducible Closed-Loop Validation, Harmonic Recovery & Cancellation Suite
 *
 * Plants (exact ZOH discretization at fs = 6000 Hz, 100 samples per 60 Hz cycle):
 *   - Plant 1 (1st order): G1(s) = 1.5 / (0.05*s + 1)
 *       a = exp(-Ts/0.05), b = 1.5*(1 - a)
 *   - Plant 2 (2nd order): G2(s) = 1.5 * 120^2 / (s^2 + 2*0.5*120*s + 120^2)
 *       Exact analytical matrix-exponential ZOH (wn = 120 rad/s, zeta = 0.5)
 *
 * Compares 4 AW configurations:
 *   A: No anti-windup (Tt = 0)
 *   B: Internal AW only (Tt > 0, no external tracking)
 *   C: Internal AW + External tracking (Tt > 0 + pidr_apply_tracking_for_sample)
 *   D: Composed esp_pid + esp_pr + esp_anti_windup (ba7b730)
 *
 * Optional CLI flag: --csv <path> to write summary metrics in CSV format.
 */

#include "embedded_pidr.h"
#include "esp_anti_windup.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CL_PI 3.14159265358979323846
#define FS_HZ 6000.0
#define DT_S  (1.0 / FS_HZ)

static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);  \
            return 1;                                                          \
        }                                                                      \
    } while (0)

static double clampd(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Exact ZOH 2nd-order plant state & coefficients */
typedef struct {
    double a11, a12, a21, a22;
    double b1, b2;
    double x1, x2;
} plant2_zoh_t;

static void plant2_init(plant2_zoh_t *p, double K, double wn, double zeta, double dt)
{
    const double wd = wn * sqrt(1.0 - zeta * zeta);
    const double e = exp(-zeta * wn * dt);
    const double c = cos(wd * dt);
    const double s = sin(wd * dt);
    const double z_ratio = zeta / sqrt(1.0 - zeta * zeta);

    /* x1 = y, x2 = dy/dt */
    p->a11 = e * (c + z_ratio * s);
    p->a12 = e * (s / wd);
    p->a21 = -e * (wn * wn / wd) * s;
    p->a22 = e * (c - z_ratio * s);
    p->b1 = K * (1.0 - p->a11);
    p->b2 = K * (-p->a21);
    p->x1 = 0.0;
    p->x2 = 0.0;
}

static double plant2_step(plant2_zoh_t *p, double u)
{
    const double nx1 = p->a11 * p->x1 + p->a12 * p->x2 + p->b1 * u;
    const double nx2 = p->a21 * p->x1 + p->a22 * p->x2 + p->b2 * u;
    p->x1 = nx1;
    p->x2 = nx2;
    return p->x1;
}

/* Exact integer-cycle DFT amplitude at harmonic frequency f_hz (zero spectral leakage) */
static double dft_amp(const double *sig, int start, int len, double f_hz)
{
    double re = 0.0, im = 0.0;
    for (int i = 0; i < len; ++i) {
        const double ang = 2.0 * CL_PI * f_hz * (double)(start + i) * DT_S;
        re += sig[start + i] * cos(ang);
        im -= sig[start + i] * sin(ang);
    }
    return (2.0 / (double)len) * hypot(re, im);
}

typedef struct {
    double iae;
    double ise;
    double itae;
    double rms;
    double ss_err;
    double overshoot;
    double t_rec_s;
    double t_sat_s;
    double max_abs_i;
    double max_abs_r;
    double max_int_corr;
    double max_ext_corr;
    double pre_h[4];  /* 60, 180, 300, 420 Hz before sat */
    double post_h[4]; /* 60, 180, 300, 420 Hz after sat */
} cl_metrics_t;

/* Scenario S1: Plant 1 (1st-order) PIDR (60/180/300/420 Hz) + Multi-Harmonic Disturbance +
 * Prolonged Asymmetric Saturation + Dynamic Actuator Limit + Reference Reversal
 * Mode: 0 = A (No AW), 1 = B (Int AW only), 2 = C (Int AW + Ext Tracking), 3 = D (Composed) */
static int run_scenario_s1(int mode, float tt, cl_metrics_t *m)
{
    enum { TOTAL_STEPS = 7200 }; /* 1.20 s at 6000 Hz */
    static double y_hist[TOTAL_STEPS];
    static double e_hist[TOTAL_STEPS];
    memset(m, 0, sizeof(*m));

    const double a1 = exp(-DT_S / 0.05);
    const double b1 = 1.5 * (1.0 - a1);
    const float freqs[4] = { 60.0f, 180.0f, 300.0f, 420.0f };
    const float krs[4]   = { 40.0f,  25.0f,  15.0f,  10.0f };
    const float phs[4]   = { 0.25f,  0.40f,  0.50f,  0.55f };

    pidr_resonator_config_t pres[4];
    esp_pr_resonator_config_t eres[4];
    for (int j = 0; j < 4; ++j) {
        pres[j] = (pidr_resonator_config_t){ freqs[j], krs[j], 1.5f, phs[j], 0.0f };
        eres[j] = (esp_pr_resonator_config_t){ freqs[j], krs[j], 1.5f, phs[j] };
    }

    pidr_resonator_coeff_t pc[4];
    pidr_resonator_state_t ps[4], pws[4];
    pidr_model_storage_t pms = { pc, 4U };
    pidr_instance_storage_t pis = { ps, 4U, NULL, 0U };
    pidr_workspace_t ws = { pws, NULL, 4U };
    pidr_config_t pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.sample_rate_hz = (float)FS_HZ;
    pcfg.kp = 1.8f;
    pcfg.ki = 65.0f;
    pcfg.output_min = -8.0f;
    pcfg.output_max = 10.0f;
    pcfg.anti_windup_tracking_time_s = (mode == 0) ? 0.0f : tt;
    pcfg.resonators = pres;
    pcfg.resonator_count = 4U;

    pidr_model_t pmodel;
    pidr_controller_t pctrl;
    CHECK(pidr_prepare(&pmodel, &pcfg, &pms) == PIDR_OK);
    CHECK(pidr_init(&pctrl, &pmodel, &pis, &ws) == PIDR_OK);

    /* Composed reference (Mode D): uses external limits directly in esp_anti_windup */
    esp_pid_t r_pid;
    esp_pr_model_t r_prm;
    esp_pr_t r_pr;
    esp_anti_windup_t r_grp;
    if (mode == 3) {
        const esp_pid_config_t epc = {
            .kp = 0.8f, .ki = 65.0f, .output_min = -3.0f, .output_max = 3.5f,
            .tracking_mode = ESP_PID_TRACKING_EXTERNAL
        };
        CHECK(esp_pid_init(&r_pid, &epc) == ESP_OK);
        const esp_pr_config_t eprc = {
            .sample_rate_hz = (float)FS_HZ, .kp = 1.0f,
            .output_min = -3.0f, .output_max = 3.5f,
            .resonators = eres, .resonator_count = 4U,
            .tracking_mode = ESP_PR_TRACKING_EXTERNAL
        };
        CHECK(esp_pr_prepare(&r_prm, &eprc) == ESP_OK);
        CHECK(esp_pr_init(&r_pr, &r_prm) == ESP_OK);
        const esp_anti_windup_participant_t parts[2] = {
            { .kind = ESP_ANTI_WINDUP_PID, .controller.pid = &r_pid, .weight = 1.0f },
            { .kind = ESP_ANTI_WINDUP_PR,  .controller.pr  = &r_pr,  .weight = 1.0f }
        };
        const esp_anti_windup_config_t awc = {
            .minimum = -3.0f, .maximum = 3.5f, .dt_s = (float)DT_S,
            .tracking_time_s = tt, .participants = parts, .count = 2U
        };
        CHECK(esp_anti_windup_init(&r_grp, &awc) == ESP_OK);
    }

    double y = 0.0;
    int sat_steps = 0;
    /* Pre-defined recovery criterion: first time after t=0.70s (step 4200) where
     * |e(t)| < 0.05 sustained for 60 consecutive samples (10 ms). */
    int sustain_cnt = 0;
    m->t_rec_s = 0.50; /* cap if not recovered within [0.70..1.20s) */

    for (int k = 0; k < TOTAL_STEPS; ++k) {
        const double t = (double)k * DT_S;
        /* Reference: +1.0 pre-sat [0..0.40s), +6.0 sat [0.40..0.70s), +1.0 recovery [0.70..1.20s) */
        const double ref = (k >= 2400 && k < 4200) ? 6.0 : 1.0;
        /* Multi-harmonic input disturbance at 60, 180, 300, 420 Hz */
        const double dist = 0.35 * sin(2.0 * CL_PI * 60.0  * t)
                          + 0.20 * sin(2.0 * CL_PI * 180.0 * t + 0.4)
                          + 0.12 * sin(2.0 * CL_PI * 300.0 * t - 0.3)
                          + 0.08 * sin(2.0 * CL_PI * 420.0 * t + 0.8);

        /* Dynamic asymmetric external actuator limit (collapses during [0.50..0.65s) for modes A/B/C) */
        const double ext_lo = (mode != 3 && k >= 3000 && k < 3900) ? -2.0 : -3.0;
        const double ext_hi = (mode != 3 && k >= 3000 && k < 3900) ?  2.2 :  3.5;

        double u_act = 0.0;
        if (mode < 3) {
            float u_cmd = 0.0f;
            CHECK(pidr_update(&pctrl, (float)ref, (float)y, &u_cmd) == PIDR_OK);
            u_act = clampd((double)u_cmd, ext_lo, ext_hi);
            if (fabs(u_act - (double)pctrl.diagnostics.unsaturated_output) > 1e-5) {
                sat_steps++;
            }
            if (mode == 2) {
                CHECK(pidr_apply_tracking_for_sample(&pctrl, pidr_get_sample_id(&pctrl), (float)u_act) == PIDR_OK);
            }
            m->max_abs_i = fmax(m->max_abs_i, fabs((double)pctrl.integral_state));
            for (int j = 0; j < 4; ++j) {
                m->max_abs_r = fmax(m->max_abs_r, hypot((double)ps[j].p, (double)ps[j].q));
            }
            m->max_int_corr = fmax(m->max_int_corr, fabs((double)pctrl.diagnostics.aw_correction));
            m->max_ext_corr = fmax(m->max_ext_corr, fabs((double)pctrl.diagnostics.external_tracking_residual));
        } else {
            esp_anti_windup_result_t res;
            CHECK(esp_anti_windup_update(&r_grp, (float)ref, (float)y, &res) == ESP_OK);
            u_act = (double)res.applied;
            if (fabs(u_act - (double)res.requested) > 1e-5) sat_steps++;
            m->max_abs_i = fmax(m->max_abs_i, fabs((double)r_pid.state.integral_term));
            for (int j = 0; j < 4; ++j) {
                m->max_abs_r = fmax(m->max_abs_r, hypot((double)r_pr.branches[j].p, (double)r_pr.branches[j].q));
            }
        }

        const double err = ref - y;
        y_hist[k] = y;
        e_hist[k] = err;

        /* Recovery window [0.70s..1.20s) -> k in [4200..7200) */
        if (k >= 4200) {
            const double tr = (double)(k - 4200) * DT_S;
            m->iae += fabs(err) * DT_S;
            m->ise += err * err * DT_S;
            m->itae += tr * fabs(err) * DT_S;
            if (y < 1.0 && (1.0 - y) > m->overshoot) {
                m->overshoot = 1.0 - y; /* undershoot below +1.0 after downward step */
            }
            if (m->t_rec_s >= 0.4999) {
                if (fabs(err) < 0.05) {
                    sustain_cnt++;
                    if (sustain_cnt >= 60) {
                        m->t_rec_s = (double)(k - 4200 - 59) * DT_S;
                    }
                } else {
                    sustain_cnt = 0;
                }
            }
        }

        y = a1 * y + b1 * (u_act + dist);
    }

    m->rms = sqrt(m->ise / 0.50);
    m->t_sat_s = (double)sat_steps * DT_S;
    m->ss_err = fabs(e_hist[TOTAL_STEPS - 1]);
    /* Exact 6-cycle DFT (600 samples = 0.10 s) before sat [1800..2400) and after recovery [6600..7200) */
    for (int j = 0; j < 4; ++j) {
        m->pre_h[j]  = dft_amp(y_hist, 1800, 600, (double)freqs[j]);
        m->post_h[j] = dft_amp(y_hist, 6600, 600, (double)freqs[j]);
    }
    return 0;
}

/* Scenario S2: Plant 2 (2nd-order exact ZOH) + Slew-Rate Limited & Quantized Actuator +
 * Optional Omitted Tracking (skip_mod > 0 skips tracking every skip_mod-th sample) */
static int run_scenario_s2(bool use_aw, bool use_trk, int skip_mod, float tt, cl_metrics_t *m)
{
    enum { TOTAL_STEPS = 6000 }; /* 1.0 s */
    memset(m, 0, sizeof(*m));

    plant2_zoh_t plant;
    plant2_init(&plant, 1.5, 120.0, 0.5, DT_S);

    const pidr_resonator_config_t pres[2] = {
        { 60.0f,  25.0f, 1.5f, 0.30f, 0.0f },
        { 180.0f, 10.0f, 2.0f, 0.50f, 0.0f }
    };
    pidr_resonator_coeff_t pc[2];
    pidr_resonator_state_t ps[2], pws[2];
    pidr_model_storage_t pms = { pc, 2U };
    pidr_instance_storage_t pis = { ps, 2U, NULL, 0U };
    pidr_workspace_t ws = { pws, NULL, 2U };

    pidr_config_t pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.sample_rate_hz = (float)FS_HZ;
    pcfg.kp = 1.5f;
    pcfg.ki = 60.0f;
    pcfg.kd = 0.004f;
    pcfg.derivative_filter_tau_s = 0.002f;
    pcfg.output_min = -10.0f;
    pcfg.output_max = 10.0f;
    pcfg.anti_windup_tracking_time_s = use_aw ? tt : 0.0f;
    pcfg.resonators = pres;
    pcfg.resonator_count = 2U;
    pcfg.derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT;

    pidr_model_t pmodel;
    pidr_controller_t pctrl;
    CHECK(pidr_prepare(&pmodel, &pcfg, &pms) == PIDR_OK);
    CHECK(pidr_init(&pctrl, &pmodel, &pis, &ws) == PIDR_OK);

    double y = 0.0;
    double u_prev = 0.0;
    const double max_du = 80.0 * DT_S; /* slew-rate limit: 80 units/s */

    for (int k = 0; k < TOTAL_STEPS; ++k) {
        const double ref = (k < 2400) ? 5.5 : -1.0; /* prolonged sat then reversal */
        float u_cmd = 0.0f;
        CHECK(pidr_update(&pctrl, (float)ref, (float)y, &u_cmd) == PIDR_OK);

        /* Actuator: external clamp +-3.2, slew-rate limit, and 10-bit quantization (step 0.01) */
        double u_lim = clampd((double)u_cmd, -3.2, 3.2);
        u_lim = clampd(u_lim, u_prev - max_du, u_prev + max_du);
        const double u_act = round(u_lim * 100.0) / 100.0;
        u_prev = u_act;

        if (use_trk && (skip_mod <= 0 || (k % skip_mod) != 0)) {
            CHECK(pidr_apply_tracking_for_sample(&pctrl, pidr_get_sample_id(&pctrl), (float)u_act) == PIDR_OK);
        }

        const double err = ref - y;
        if (k >= 2400) {
            m->iae += fabs(err) * DT_S;
            m->ise += err * err * DT_S;
        }
        m->max_abs_i = fmax(m->max_abs_i, fabs((double)pctrl.integral_state));
        y = plant2_step(&plant, u_act);
    }
    m->rms = sqrt(m->ise / 0.60);
    return 0;
}

/* Scenario S4: Section 13 — Internal State Cancellation Study (Artificial vs Closed-Loop) */
static int run_cancellation_study(void)
{
    /* S4a: Artificial cancellation between I (+50) and R1 (-50) -> v = 0, residual = 0 */
    const pidr_resonator_config_t rcfg[2] = {
        { 60.0f,  40.0f, 1.0f, 0.0f, 0.0f },
        { 180.0f, 20.0f, 1.5f, 0.0f, 0.0f }
    };
    pidr_resonator_coeff_t pc[2];
    pidr_resonator_state_t ps[2], pws[2];
    pidr_model_storage_t pms = { pc, 2U };
    pidr_instance_storage_t pis = { ps, 2U, NULL, 0U };
    pidr_workspace_t ws = { pws, NULL, 2U };
    pidr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = (float)FS_HZ;
    cfg.kp = 1.0f;
    cfg.ki = 20.0f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.01f;
    cfg.resonators = rcfg;
    cfg.resonator_count = 2U;

    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, &pms) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, &pis, &ws) == PIDR_OK);

    /* Inject exact opposing states: I = +50, p0 = -50 -> initial sum = 0 (unsaturated!) */
    ctrl.integral_state = 50.0f;
    ps[0].p = -50.0f;
    ps[0].q = 0.0f;
    float out = 0.0f;
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    /* First sample: output is near 0 -> unsaturated -> AW correction == 0 despite |I|=50, |p0|=50! */
    CHECK(ctrl.diagnostics.saturated == false);
    CHECK(ctrl.diagnostics.aw_correction == 0.0f);
    CHECK(fabsf(ctrl.integral_state - 50.0f) < 1e-4f);

    /* Next steps: as resonator oscillates (p0 rotates to +50 in half a 60 Hz cycle = 50 steps),
     * I + p0 reaches ~+100, triggering saturation and AW decay! */
    int first_sat_step = -1;
    for (int k = 1; k < 100; ++k) {
        CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
        if (ctrl.diagnostics.saturated && first_sat_step < 0) {
            first_sat_step = k;
        }
    }
    CHECK(first_sat_step > 0 && first_sat_step < 50);
    printf("[6D_cancel] S4a artificial I=+50,p0=-50 | step0: sat=0 aw=0 | "
           "rotates into sat at step=%d | I_after_100=%.2f |p0|_after_100=%.2f\n",
           first_sat_step, ctrl.integral_state, hypot(ps[0].p, ps[0].q));
    return 0;
}

int main(int argc, char **argv)
{
    const char *csv_path = NULL;
    for (int i = 1; i + 1 < argc; ++i) {
        if (strcmp(argv[i], "--csv") == 0) {
            csv_path = argv[i + 1];
        }
    }
    FILE *csv = (csv_path != NULL) ? fopen(csv_path, "w") : NULL;
    if (csv != NULL) {
        fprintf(csv, "scenario,mode,tt,iae,ise,itae,rms,t_rec_s,t_sat_s,max_abs_i,max_abs_r,pre_60,post_60,post_180,post_300,post_420\n");
    }

    printf("=== Phase 6D Closed-Loop Validation, Harmonic Recovery & Cancellation ===\n");
    const char *names[4] = { "A_NoAW", "B_IntAW", "C_Int+ExtTrk", "D_Composed" };
    cl_metrics_t s1[4];
    for (int m = 0; m < 4; ++m) {
        if (run_scenario_s1(m, 0.010f, &s1[m]) != 0) return 1;
        printf("[6D_S1 Plant1] %-12s | IAE=%.4f ISE=%.4f t_rec=%.3fs | max|I|=%.2f max|R|=%.2f | "
               "H60(pre=%.4f,post=%.4f) H180=%.4f H300=%.4f H420=%.4f\n",
               names[m], s1[m].iae, s1[m].ise, s1[m].t_rec_s, s1[m].max_abs_i, s1[m].max_abs_r,
               s1[m].pre_h[0], s1[m].post_h[0], s1[m].post_h[1], s1[m].post_h[2], s1[m].post_h[3]);
        if (csv != NULL) {
            fprintf(csv, "S1_Plant1,%s,0.010,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                    names[m], s1[m].iae, s1[m].ise, s1[m].itae, s1[m].rms, s1[m].t_rec_s, s1[m].t_sat_s,
                    s1[m].max_abs_i, s1[m].max_abs_r, s1[m].pre_h[0], s1[m].post_h[0],
                    s1[m].post_h[1], s1[m].post_h[2], s1[m].post_h[3]);
        }
    }

    /* Verify linear pre-saturation harmonic rejection & post-sat recovery with C */
    CHECK(s1[2].pre_h[0] < 0.02);  /* 60 Hz rejected pre-saturation */
    CHECK(s1[2].post_h[0] < 0.02); /* 60 Hz rejection fully recovered post-saturation */
    CHECK(s1[2].post_h[1] < 0.02); /* 180 Hz recovered */
    CHECK(s1[2].post_h[2] < 0.02); /* 300 Hz recovered */
    CHECK(s1[2].post_h[3] < 0.02); /* 420 Hz recovered */
    /* C (Int + Ext Tracking) beats A (No AW) and B (Int AW only) on IAE and max|I| */
    CHECK(s1[2].iae < s1[0].iae);
    CHECK(s1[2].iae < s1[1].iae);
    CHECK(s1[2].max_abs_i < s1[0].max_abs_i * 0.4);
    CHECK(s1[2].max_abs_i < s1[1].max_abs_i * 0.7);
    CHECK(s1[2].t_rec_s < s1[0].t_rec_s);

    /* S2: Plant 2 (2nd order) with slew-rate + quantized actuator + optional omitted tracking */
    cl_metrics_t s2_a, s2_b, s2_c, s2_sparse, s2_slow_tt;
    if (run_scenario_s2(false, false, 0, 0.010f, &s2_a) != 0) return 1;
    if (run_scenario_s2(true,  false, 0, 0.010f, &s2_b) != 0) return 1;
    if (run_scenario_s2(true,  true,  0, 0.010f, &s2_c) != 0) return 1;
    if (run_scenario_s2(true,  true,  4, 0.010f, &s2_sparse) != 0) return 1;
    if (run_scenario_s2(true,  true,  0, 0.030f, &s2_slow_tt) != 0) return 1;

    printf("[6D_S2 Plant2] A_NoAW       | IAE=%.4f ISE=%.4f max|I|=%.2f\n", s2_a.iae, s2_a.ise, s2_a.max_abs_i);
    printf("[6D_S2 Plant2] B_IntAW      | IAE=%.4f ISE=%.4f max|I|=%.2f\n", s2_b.iae, s2_b.ise, s2_b.max_abs_i);
    printf("[6D_S2 Plant2] C_Int+Ext    | IAE=%.4f ISE=%.4f max|I|=%.2f\n", s2_c.iae, s2_c.ise, s2_c.max_abs_i);
    printf("[6D_S2 Plant2] C_Skip25pct  | IAE=%.4f ISE=%.4f max|I|=%.2f\n", s2_sparse.iae, s2_sparse.ise, s2_sparse.max_abs_i);
    printf("[6D_S2 Plant2] C_Tt30ms     | IAE=%.4f ISE=%.4f max|I|=%.2f\n", s2_slow_tt.iae, s2_slow_tt.ise, s2_slow_tt.max_abs_i);

    CHECK(s2_c.iae < s2_a.iae);
    CHECK(s2_c.max_abs_i < s2_b.max_abs_i * 0.6);
    CHECK(s2_sparse.max_abs_i < s2_b.max_abs_i * 0.7);

    if (run_cancellation_study() != 0) return 1;

    if (csv != NULL) {
        fclose(csv);
    }
    printf("PASS: test_phase6d_closed_loop (%d checks)\n", g_checks);
    return 0;
}
