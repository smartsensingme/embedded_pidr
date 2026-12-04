/*
 * Phase 6A Prototype Simulation (test environment only — zero production code changes).
 *
 * Compares centralized anti-windup weight policies in closed loop on two
 * linearly-verified-stable reproducible plants (1st-order and 2nd-order):
 *   1. No AW (Tt = 0)
 *   2. Policy A: Uniform (w_I = w_R,j = 1 / (N + 1))
 *   3. Policy B: Hierarchical (w_I = beta, sum(w_R,j) = 1 - beta, Kr-proportional)
 *      evaluated at beta = 0.5, 0.3, 0.7
 *   4. Policy C: Explicit extremes (I-only w_I=1, R-only w_R=1)
 *   5. Composed original components (esp_pid + esp_pr + esp_anti_windup, 1:1)
 *   6. External actuator residual tracking verification on Plant 2.
 */

#include "esp_anti_windup.h"
#include "ref_models.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    double iae;
    double ise;
    double recovery_ms;
    double overshoot;
    double ss_rms_err;
    double max_abs_i;
    double max_abs_r;
} sim_metrics_t;

/* Plant 1: 1st-order G1(s) = 1 / (tau_p * s + 1), tau_p = 0.01 s, exact ZOH */
static sim_metrics_t run_plant1_policy(size_t n_res,
                                       double tt_s,
                                       double weight_i,
                                       const double *weight_r) {
    const double fs = 10000.0;
    const double dt = 1.0 / fs;
    const double tau_p = 0.01;
    const double a = exp(-dt / tau_p);
    const double b = 1.0 - a;
    const double u_lim = 2.0;

    ref_pidr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = fs;
    cfg.kp = 1.5;
    cfg.ki = 60.0;
    cfg.kd = 0.0;
    cfg.output_min = -u_lim;
    cfg.output_max = u_lim;
    cfg.tracking_time_s = tt_s;
    cfg.weight_i = weight_i;
    cfg.resonator_count = n_res;

    const unsigned orders[7] = {1U, 3U, 5U, 7U, 9U, 11U, 13U};
    const double krs[7] = {40.0, 15.0, 10.0, 8.0, 6.0, 5.0, 4.0};
    for (size_t i = 0U; i < n_res; ++i) {
        cfg.resonators[i] = (ref_resonator_params_t){
            .frequency_hz = 60.0 * (double)orders[i],
            .kr = krs[i],
            .damping_hz = 3.0,
            .phase_lead_rad = 0.0,
        };
        cfg.weight_r[i] = weight_r[i];
    }

    ref_pidr_double_t ctrl;
    (void)ref_pidr_init(&ctrl, &cfg);

    /* Simulation timeline (total 1.2 s = 12000 samples):
     *   0.00..0.35 s: prolonged positive saturation (ref = +3.0 + 0.5*sin(60Hz), exceeds u_lim=2.0)
     *   0.35..0.75 s: reversal to feasible target (ref = -0.8 + 0.4*sin(60Hz)) -> measure recovery & overshoot
     *   0.75..1.20 s: steady-state with 180 Hz harmonic disturbance -> measure ss_rms_err */
    double y = 0.0;
    sim_metrics_t m = {0};
    double recovery_sample = -1.0;
    int settled_streak = 0;
    double ss_sq = 0.0;
    int ss_cnt = 0;

    for (int k = 0; k < 12000; ++k) {
        const double t = (double)k * dt;
        const double s60 = sin(2.0 * REF_PI * 60.0 * t);
        const double dist = (t >= 0.75) ? (0.3 * sin(2.0 * REF_PI * 180.0 * t)) : 0.0;
        const double ref = (t < 0.35) ? (3.0 + 0.5 * s60) : (-0.8 + 0.4 * s60);

        const double u = ref_pidr_step(&ctrl, ref, y);
        const double err = ref - y;

        /* Track metrics after reversal (t >= 0.35 s) */
        if (k >= 3500) {
            m.iae += fabs(err) * dt;
            m.ise += err * err * dt;
            if (y < -1.2) {
                const double ov = (-1.2) - y;
                if (ov > m.overshoot) m.overshoot = ov;
            }
            if (recovery_sample < 0.0) {
                if (fabs(err) < 0.15) {
                    ++settled_streak;
                    if (settled_streak >= 100) {
                        recovery_sample = (double)(k - 3500 - 100) * dt * 1000.0;
                    }
                } else {
                    settled_streak = 0;
                }
            }
        }
        if (k >= 9500) {
            ss_sq += err * err;
            ++ss_cnt;
        }

        if (fabs(ctrl.integral) > m.max_abs_i) m.max_abs_i = fabs(ctrl.integral);
        double r_sum = 0.0;
        for (size_t i = 0U; i < n_res; ++i) {
            r_sum += fabs(ctrl.branches[i].p);
        }
        if (r_sum > m.max_abs_r) m.max_abs_r = r_sum;

        y = a * y + b * (u + dist);
    }

    m.recovery_ms = (recovery_sample >= 0.0) ? recovery_sample : 850.0;
    m.ss_rms_err = sqrt(ss_sq / (double)ss_cnt);
    return m;
}

static sim_metrics_t run_plant1_composed_original(size_t n_res, double tt_s) {
    const float fs = 10000.0f;
    const float dt = 1.0f / fs;
    const double tau_p = 0.01;
    const double a = exp(-(double)dt / tau_p);
    const double b = 1.0 - a;
    const float u_lim = 2.0f;

    esp_pid_t pid;
    const esp_pid_config_t pcfg = {
        .kp = 0.0f, .ki = 60.0f, .kd = 0.0f,
        .output_min = -u_lim, .output_max = u_lim,
        .tracking_mode = ESP_PID_TRACKING_EXTERNAL,
    };
    esp_pid_init(&pid, &pcfg);

    const unsigned orders[7] = {1U, 3U, 5U, 7U, 9U, 11U, 13U};
    const float krs[7] = {40.0f, 15.0f, 10.0f, 8.0f, 6.0f, 5.0f, 4.0f};
    esp_pr_resonator_config_t rcfg[7];
    for (size_t i = 0U; i < n_res; ++i) {
        rcfg[i] = (esp_pr_resonator_config_t){
            .frequency_hz = 60.0f * (float)orders[i],
            .kr = krs[i], .damping_hz = 3.0f, .phase_lead_rad = 0.0f,
        };
    }
    esp_pr_model_t pr_m;
    esp_pr_t pr;
    const esp_pr_config_t pr_cfg = {
        .sample_rate_hz = fs, .kp = 1.5f,
        .output_min = -u_lim, .output_max = u_lim,
        .resonators = rcfg, .resonator_count = n_res,
        .tracking_mode = ESP_PR_TRACKING_EXTERNAL,
    };
    esp_pr_prepare(&pr_m, &pr_cfg);
    esp_pr_init(&pr, &pr_m);

    const esp_anti_windup_participant_t parts[2] = {
        {.kind = ESP_ANTI_WINDUP_PID, .controller.pid = &pid, .weight = 1.0f},
        {.kind = ESP_ANTI_WINDUP_PR, .controller.pr = &pr, .weight = 1.0f},
    };
    const esp_anti_windup_config_t awc = {
        .minimum = -u_lim, .maximum = u_lim,
        .dt_s = dt, .tracking_time_s = (float)tt_s,
        .participants = parts, .count = 2U,
    };
    esp_anti_windup_t group;
    esp_anti_windup_init(&group, &awc);

    double y = 0.0;
    sim_metrics_t m = {0};
    double recovery_sample = -1.0;
    int settled_streak = 0;
    double ss_sq = 0.0;
    int ss_cnt = 0;

    for (int k = 0; k < 12000; ++k) {
        const double t = (double)k * (double)dt;
        const double s60 = sin(2.0 * REF_PI * 60.0 * t);
        const double dist = (t >= 0.75) ? (0.3 * sin(2.0 * REF_PI * 180.0 * t)) : 0.0;
        const double ref = (t < 0.35) ? (3.0 + 0.5 * s60) : (-0.8 + 0.4 * s60);

        esp_anti_windup_result_t res;
        esp_anti_windup_update(&group, (float)ref, (float)y, &res);
        const double err = ref - y;

        if (k >= 3500) {
            m.iae += fabs(err) * (double)dt;
            m.ise += err * err * (double)dt;
            if (y < -1.2) {
                const double ov = (-1.2) - y;
                if (ov > m.overshoot) m.overshoot = ov;
            }
            if (recovery_sample < 0.0) {
                if (fabs(err) < 0.15) {
                    ++settled_streak;
                    if (settled_streak >= 100) {
                        recovery_sample = (double)(k - 3500 - 100) * (double)dt * 1000.0;
                    }
                } else {
                    settled_streak = 0;
                }
            }
        }
        if (k >= 9500) {
            ss_sq += err * err;
            ++ss_cnt;
        }
        if (fabs((double)pid.state.integral_term) > m.max_abs_i) {
            m.max_abs_i = fabs((double)pid.state.integral_term);
        }
        double r_sum = 0.0;
        for (size_t i = 0U; i < n_res; ++i) {
            r_sum += fabs((double)pr.branches[i].p);
        }
        if (r_sum > m.max_abs_r) m.max_abs_r = r_sum;

        y = a * y + b * ((double)res.applied + dist);
    }
    m.recovery_ms = (recovery_sample >= 0.0) ? recovery_sample : 850.0;
    m.ss_rms_err = sqrt(ss_sq / (double)ss_cnt);
    return m;
}

static void run_suite_for_n(size_t n_res) {
    const double krs[7] = {40.0, 15.0, 10.0, 8.0, 6.0, 5.0, 4.0};
    double kr_sum = 0.0;
    for (size_t i = 0U; i < n_res; ++i) kr_sum += krs[i];

    double w_unif[7] = {0}, w_hier50[7] = {0}, w_hier30[7] = {0}, w_hier70[7] = {0};
    double w_ionly[7] = {0}, w_ronly[7] = {0};
    for (size_t i = 0U; i < n_res; ++i) {
        w_unif[i] = 1.0;
        w_hier50[i] = 0.5 * (krs[i] / kr_sum);
        w_hier30[i] = 0.7 * (krs[i] / kr_sum);
        w_hier70[i] = 0.3 * (krs[i] / kr_sum);
        w_ionly[i] = 0.0;
        w_ronly[i] = krs[i] / kr_sum;
    }

    const double tt = 0.01;
    const sim_metrics_t m_noaw   = run_plant1_policy(n_res, 0.0, 1.0, w_unif);
    const sim_metrics_t m_unif   = run_plant1_policy(n_res, tt,  1.0, w_unif);
    const sim_metrics_t m_h50    = run_plant1_policy(n_res, tt,  0.5, w_hier50);
    const sim_metrics_t m_h30    = run_plant1_policy(n_res, tt,  0.3, w_hier30);
    const sim_metrics_t m_h70    = run_plant1_policy(n_res, tt,  0.7, w_hier70);
    const sim_metrics_t m_ionly  = run_plant1_policy(n_res, tt,  1.0, w_ionly);
    const sim_metrics_t m_ronly  = run_plant1_policy(n_res, tt,  0.0, w_ronly);
    const sim_metrics_t m_comp   = run_plant1_composed_original(n_res, tt);

    printf("\n=== Plant 1 (1st-order tau=10ms, PIDR N=%zu, Tt=10ms) ===\n", n_res);
    printf("| Policy                 | Recov(ms) |  IAE   |  ISE   | Oversh | SS_RMS | max|I| | sum|p| |\n");
    const struct { const char *name; sim_metrics_t m; } rows[] = {
        {"No AW (Tt=0)",         m_noaw},
        {"Uniform 1/(N+1)",      m_unif},
        {"Hierarch beta=0.5",    m_h50},
        {"Hierarch beta=0.3",    m_h30},
        {"Hierarch beta=0.7",    m_h70},
        {"Explicit I-only",      m_ionly},
        {"Explicit R-only",      m_ronly},
        {"Composed Orig (1:1)",  m_comp},
    };
    for (size_t i = 0U; i < sizeof(rows) / sizeof(rows[0]); ++i) {
        printf("| %-22s | %9.1f | %6.4f | %6.4f | %6.3f | %6.4f | %6.2f | %6.2f |\n",
               rows[i].name, rows[i].m.recovery_ms, rows[i].m.iae, rows[i].m.ise,
               rows[i].m.overshoot, rows[i].m.ss_rms_err, rows[i].m.max_abs_i,
               rows[i].m.max_abs_r);
    }
}

/* Plant 2: 2nd-order underdamped fn=250Hz, zeta=0.5 + external actuator clamp */
static void run_plant2_external_tracking(void) {
    const double fs = 10000.0;
    const double dt = 1.0 / fs;
    const double wn = 2.0 * REF_PI * 250.0;
    const double zeta = 0.5;
    const double krs[3] = {30.0, 10.0, 8.0};
    const double kr_sum = 48.0;

    for (int use_ext = 0; use_ext <= 1; ++use_ext) {
        ref_pidr_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.sample_rate_hz = fs;
        cfg.kp = 1.0;
        cfg.ki = 40.0;
        cfg.kd = 0.001;
        cfg.derivative_filter_tau_s = 0.002;
        cfg.derivative_on_measurement = true;
        cfg.output_min = -4.0;
        cfg.output_max = 4.0;
        cfg.tracking_time_s = 0.01;
        cfg.weight_i = 0.5;
        cfg.resonator_count = 3U;
        for (size_t i = 0U; i < 3U; ++i) {
            cfg.resonators[i] = (ref_resonator_params_t){
                .frequency_hz = 60.0 * (double)(2U * i + 1U),
                .kr = krs[i], .damping_hz = 3.0, .phase_lead_rad = 0.2,
            };
            cfg.weight_r[i] = 0.5 * (krs[i] / kr_sum);
        }
        ref_pidr_double_t ctrl;
        (void)ref_pidr_init(&ctrl, &cfg);

        /* Actuator externally clamps to [-1.5, +1.5] even though controller limits are [-4, +4] */
        double x1 = 0.0, x2 = 0.0; /* y = x1, y' = x2 */
        double iae = 0.0, max_i = 0.0;
        for (int k = 0; k < 8000; ++k) {
            const double t = (double)k * dt;
            const double ref = (t < 0.30) ? 2.5 : -0.5 + 0.3 * sin(2.0 * REF_PI * 60.0 * t);
            const double u_cmd = ref_pidr_step(&ctrl, ref, x1);
            const double u_act = (u_cmd > 1.5) ? 1.5 : (u_cmd < -1.5) ? -1.5 : u_cmd;
            if (use_ext) {
                (void)ref_pidr_apply_external_tracking(&ctrl, u_act);
            }
            if (k >= 3000) {
                iae += fabs(ref - x1) * dt;
            }
            if (fabs(ctrl.integral) > max_i) max_i = fabs(ctrl.integral);

            /* Semi-implicit Euler on 2nd-order plant (dt*wn = 0.157 << 1) */
            const double x2_next = x2 + dt * (wn * wn * (u_act - x1) - 2.0 * zeta * wn * x2);
            x1 += dt * x2_next;
            x2 = x2_next;
        }
        printf("[Plant 2, 2nd-order + ext clamp +/-1.5] ext_tracking=%d | post_rev_IAE=%.4f | max|I|=%.2f\n",
               use_ext, iae, max_i);
    }
}

int main(void) {
    run_suite_for_n(1U);
    run_suite_for_n(3U);
    run_suite_for_n(7U);
    printf("\n");
    run_plant2_external_tracking();
    return 0;
}
