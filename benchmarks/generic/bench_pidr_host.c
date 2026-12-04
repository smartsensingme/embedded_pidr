/*
 * Reproducible Generic Host Benchmark (preliminary — do not extrapolate to MCUs).
 * Compares esp_pid, esp_pr, composed esp_pid+esp_pr+esp_anti_windup, and
 * embedded_pidr across 5 repeated trials, reporting median and [min..max] in ns/iter.
 */

#include "embedded_pidr.h"
#include "esp_anti_windup.h"

#include <stdio.h>
#include <time.h>

enum { TRIALS = 5 };

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static void sort_trials(double v[TRIALS]) {
    for (int i = 0; i < TRIALS; ++i) {
        for (int j = i + 1; j < TRIALS; ++j) {
            if (v[j] < v[i]) {
                const double t = v[i];
                v[i] = v[j];
                v[j] = t;
            }
        }
    }
}

static void bench_pid_case(const char *name, float kp, float ki, float kd, float tau, bool on_meas) {
    enum { ITERS = 2000000 };
    const float fs = 1000.0f, dt = 0.001f;
    esp_pid_t ep;
    const esp_pid_config_t ec = {
        .kp = kp, .ki = ki, .kd = kd, .output_min = -1e6f, .output_max = 1e6f,
        .derivative_filter_tau_s = tau,
        .derivative_source = on_meas ? ESP_PID_DERIVATIVE_ON_MEASUREMENT : ESP_PID_DERIVATIVE_ON_ERROR,
    };
    esp_pid_init(&ep, &ec);

    pidr_config_t pf = {
        .sample_rate_hz = fs, .kp = kp, .ki = ki, .kd = kd, .derivative_filter_tau_s = tau,
        .output_min = -1e6f, .output_max = 1e6f,
        .derivative_source = on_meas ? PIDR_DERIVATIVE_ON_MEASUREMENT : PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
    };
    pidr_config_t pv = pf;
    pv.timing_mode = PIDR_TIMING_VARIABLE;
    pv.sample_rate_hz = 0.0f;

    pidr_model_t mf, mv;
    pidr_controller_t cf, cv;
    pidr_prepare(&mf, &pf, NULL);
    pidr_init(&cf, &mf, NULL, NULL);
    pidr_prepare(&mv, &pv, NULL);
    pidr_init(&cv, &mv, NULL, NULL);

    double r_esp[TRIALS], r_fix[TRIALS], r_var[TRIALS];
    volatile float sink = 0.0f;
    float out = 0.0f;
    for (int t = 0; t < TRIALS; ++t) {
        double t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { esp_pid_update(&ep, (float)(i & 255), 10.0f, dt, &out); sink = out; }
        r_esp[t] = (now_s() - t0) * 1e9 / ITERS;

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update(&cf, (float)(i & 255), 10.0f, &out); sink = out; }
        r_fix[t] = (now_s() - t0) * 1e9 / ITERS;

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update_variable_dt(&cv, (float)(i & 255), 10.0f, dt, &out); sink = out; }
        r_var[t] = (now_s() - t0) * 1e9 / ITERS;
    }
    (void)sink;
    sort_trials(r_esp);
    sort_trials(r_fix);
    sort_trials(r_var);
    printf("| %-14s | %6.2f [%5.2f..%5.2f] | %6.2f [%5.2f..%5.2f] | %6.2f [%5.2f..%5.2f] |\n",
           name,
           r_esp[2], r_esp[0], r_esp[4],
           r_fix[2], r_fix[0], r_fix[4],
           r_var[2], r_var[0], r_var[4]);
}

static void bench_pr_pidr_case(size_t n, bool with_phase) {
    enum { ITERS = 500000 };
    static pidr_resonator_config_t pres[64];
    static pidr_resonator_coeff_t coeffs_pr[64], coeffs_pidr[64];
    static pidr_resonator_state_t s_pr_nd[64], s_pr_wd[64], s_pidr_nd[64], ws_s[64];
    static float d_pr[64], ws_o[64];
    static esp_pr_resonator_config_t eres[16];

    for (size_t i = 0U; i < n; ++i) {
        const float f = 60.0f * (float)(i + 1U);
        const float ph = with_phase ? 0.2f : 0.0f;
        pres[i] = (pidr_resonator_config_t){.frequency_hz = f, .kr = 10.0f, .damping_hz = 2.0f, .phase_lead_rad = ph};
        if (i < 16U) {
            eres[i] = (esp_pr_resonator_config_t){.frequency_hz = f, .kr = 10.0f, .damping_hz = 2.0f, .phase_lead_rad = ph};
        }
    }

    const pidr_config_t cfg_pr = {
        .sample_rate_hz = 20000.0f, .kp = 1.0f, .output_min = -1e6f, .output_max = 1e6f,
        .resonators = pres, .resonator_count = n,
    };
    const pidr_config_t cfg_pidr = {
        .sample_rate_hz = 20000.0f, .kp = 1.0f, .ki = 10.0f, .kd = 0.005f,
        .derivative_filter_tau_s = 0.005f, .output_min = -1e6f, .output_max = 1e6f,
        .resonators = pres, .resonator_count = n,
    };
    const pidr_model_storage_t ms_pr = {coeffs_pr, n}, ms_pidr = {coeffs_pidr, n};
    const pidr_instance_storage_t is_pr_nd = {s_pr_nd, n, NULL, 0U};
    const pidr_instance_storage_t is_pr_wd = {s_pr_wd, n, d_pr, n};
    const pidr_instance_storage_t is_pidr_nd = {s_pidr_nd, n, NULL, 0U};
    pidr_workspace_t ws = {ws_s, ws_o, n};

    pidr_model_t m_pr, m_pidr;
    pidr_controller_t c_pr_nd, c_pr_wd, c_pidr_nd;
    pidr_prepare(&m_pr, &cfg_pr, &ms_pr);
    pidr_prepare(&m_pidr, &cfg_pidr, &ms_pidr);
    pidr_init(&c_pr_nd, &m_pr, &is_pr_nd, &ws);
    pidr_init(&c_pr_wd, &m_pr, &is_pr_wd, &ws);
    pidr_init(&c_pidr_nd, &m_pidr, &is_pidr_nd, &ws);

    esp_pr_model_t em_pr;
    esp_pr_t ec_pr;
    esp_pid_t ec_pid;
    esp_anti_windup_t ec_group;
    if (n <= 16U) {
        const esp_pr_config_t ecfg = {
            .sample_rate_hz = 20000.0f, .kp = 1.0f, .output_min = -1e6f, .output_max = 1e6f,
            .resonators = eres, .resonator_count = n,
        };
        esp_pr_prepare(&em_pr, &ecfg);
        esp_pr_init(&ec_pr, &em_pr);

        /* Composed esp_pid + esp_pr + esp_anti_windup (Tt = 0) */
        const esp_pid_config_t epc = {
            .ki = 10.0f, .kd = 0.005f, .derivative_filter_tau_s = 0.005f,
            .output_min = -1e6f, .output_max = 1e6f, .tracking_mode = ESP_PID_TRACKING_EXTERNAL,
        };
        esp_pid_init(&ec_pid, &epc);
        esp_pr_config_t ecfg_ext = ecfg;
        ecfg_ext.tracking_mode = ESP_PR_TRACKING_EXTERNAL;
        static esp_pr_model_t em_pr_ext;
        static esp_pr_t ec_pr_ext;
        esp_pr_prepare(&em_pr_ext, &ecfg_ext);
        esp_pr_init(&ec_pr_ext, &em_pr_ext);
        const esp_anti_windup_participant_t parts[2] = {
            {.kind = ESP_ANTI_WINDUP_PID, .controller.pid = &ec_pid, .weight = 1.0f},
            {.kind = ESP_ANTI_WINDUP_PR, .controller.pr = &ec_pr_ext, .weight = 1.0f},
        };
        const esp_anti_windup_config_t awc = {
            .minimum = -1e6f, .maximum = 1e6f, .dt_s = 1.0f / 20000.0f,
            .tracking_time_s = 0.0f, .participants = parts, .count = 2U,
        };
        esp_anti_windup_init(&ec_group, &awc);
    }

    double r_epr[TRIALS] = {0}, r_eaw[TRIALS] = {0};
    double r_pnd[TRIALS] = {0}, r_pwd[TRIALS] = {0}, r_pidr[TRIALS] = {0};
    volatile float sink = 0.0f;
    float out = 0.0f;

    for (int t = 0; t < TRIALS; ++t) {
        if (n <= 16U) {
            double t0 = now_s();
            for (int i = 0; i < ITERS; ++i) { esp_pr_update(&ec_pr, (float)(i & 15) * 0.01f, 0.0f, &out); sink = out; }
            r_epr[t] = (now_s() - t0) * 1e9 / ITERS;

            esp_anti_windup_result_t awr;
            t0 = now_s();
            for (int i = 0; i < ITERS; ++i) { esp_anti_windup_update(&ec_group, (float)(i & 15) * 0.01f, 0.0f, &awr); sink = awr.applied; }
            r_eaw[t] = (now_s() - t0) * 1e9 / ITERS;
        }
        double t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update(&c_pr_nd, (float)(i & 15) * 0.01f, 0.0f, &out); sink = out; }
        r_pnd[t] = (now_s() - t0) * 1e9 / ITERS;

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update(&c_pr_wd, (float)(i & 15) * 0.01f, 0.0f, &out); sink = out; }
        r_pwd[t] = (now_s() - t0) * 1e9 / ITERS;

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update(&c_pidr_nd, (float)(i & 15) * 0.01f, 0.0f, &out); sink = out; }
        r_pidr[t] = (now_s() - t0) * 1e9 / ITERS;
    }
    (void)sink;
    sort_trials(r_epr); sort_trials(r_eaw);
    sort_trials(r_pnd); sort_trials(r_pwd); sort_trials(r_pidr);

    if (n <= 16U) {
        printf("| %2zu | %d | %6.2f ns | %6.2f ns | %6.2f ns | %6.2f ns | %6.2f ns |\n",
               n, with_phase ? 1 : 0, r_epr[2], r_pnd[2], r_pwd[2], r_eaw[2], r_pidr[2]);
    } else {
        printf("| %2zu | %d | %9s | %6.2f ns | %6.2f ns | %9s | %6.2f ns |\n",
               n, with_phase ? 1 : 0, "N/A", r_pnd[2], r_pwd[2], "N/A", r_pidr[2]);
    }
}

static void bench_aw_case(const char *label, size_t n, bool with_i, bool with_phase) {
    enum { ITERS = 500000 };
    static pidr_resonator_config_t pres[64];
    static pidr_resonator_coeff_t c_off[64], c_on[64];
    static pidr_resonator_state_t s_off[64], s_unsat[64], s_sat[64], ws_s[64];
    static esp_pr_resonator_config_t eres[16];

    for (size_t i = 0U; i < n; ++i) {
        const float f = 60.0f * (float)(i + 1U);
        const float ph = with_phase ? 0.2f : 0.0f;
        pres[i] = (pidr_resonator_config_t){.frequency_hz = f, .kr = 20.0f, .damping_hz = 2.0f, .phase_lead_rad = ph};
        if (i < 16U) {
            eres[i] = (esp_pr_resonator_config_t){.frequency_hz = f, .kr = 20.0f, .damping_hz = 2.0f, .phase_lead_rad = ph};
        }
    }

    const pidr_config_t cfg_off = {
        .sample_rate_hz = 20000.0f, .kp = 1.0f, .ki = with_i ? 20.0f : 0.0f,
        .kd = with_i ? 0.002f : 0.0f, .derivative_filter_tau_s = with_i ? 0.004f : 0.0f,
        .output_min = -5.0f, .output_max = 5.0f, .anti_windup_tracking_time_s = 0.0f,
        .resonators = (n > 0U) ? pres : NULL, .resonator_count = n,
    };
    pidr_config_t cfg_on = cfg_off;
    cfg_on.anti_windup_tracking_time_s = 0.005f;

    const pidr_model_storage_t ms_off = {c_off, n}, ms_on = {c_on, n};
    const pidr_instance_storage_t is_off = {s_off, n, NULL, 0U};
    const pidr_instance_storage_t is_unsat = {s_unsat, n, NULL, 0U};
    const pidr_instance_storage_t is_sat = {s_sat, n, NULL, 0U};
    pidr_workspace_t ws = {ws_s, NULL, n};

    pidr_model_t m_off, m_on;
    pidr_controller_t ctrl_off, ctrl_unsat, ctrl_sat;
    pidr_prepare(&m_off, &cfg_off, (n > 0U) ? &ms_off : NULL);
    pidr_prepare(&m_on, &cfg_on, (n > 0U) ? &ms_on : NULL);
    pidr_init(&ctrl_off, &m_off, (n > 0U) ? &is_off : NULL, (n > 0U) ? &ws : NULL);
    pidr_init(&ctrl_unsat, &m_on, (n > 0U) ? &is_unsat : NULL, (n > 0U) ? &ws : NULL);
    pidr_init(&ctrl_sat, &m_on, (n > 0U) ? &is_sat : NULL, (n > 0U) ? &ws : NULL);

    esp_pid_t ec_pid;
    esp_pr_model_t em_pr;
    esp_pr_t ec_pr;
    esp_anti_windup_t ec_group;
    const bool has_comp = (n > 0U && n <= 16U && with_i);
    if (has_comp) {
        const esp_pid_config_t epc = {
            .ki = 20.0f, .kd = 0.002f, .derivative_filter_tau_s = 0.004f,
            .output_min = -5.0f, .output_max = 5.0f, .tracking_mode = ESP_PID_TRACKING_EXTERNAL,
        };
        esp_pid_init(&ec_pid, &epc);
        const esp_pr_config_t ecfg = {
            .sample_rate_hz = 20000.0f, .kp = 1.0f, .output_min = -5.0f, .output_max = 5.0f,
            .resonators = eres, .resonator_count = n, .tracking_mode = ESP_PR_TRACKING_EXTERNAL,
        };
        esp_pr_prepare(&em_pr, &ecfg);
        esp_pr_init(&ec_pr, &em_pr);
        const esp_anti_windup_participant_t parts[2] = {
            {.kind = ESP_ANTI_WINDUP_PID, .controller.pid = &ec_pid, .weight = 1.0f},
            {.kind = ESP_ANTI_WINDUP_PR, .controller.pr = &ec_pr, .weight = 1.0f},
        };
        const esp_anti_windup_config_t awc = {
            .minimum = -5.0f, .maximum = 5.0f, .dt_s = 1.0f / 20000.0f,
            .tracking_time_s = 0.005f, .participants = parts, .count = 2U,
        };
        esp_anti_windup_init(&ec_group, &awc);
    }

    double r_off[TRIALS], r_unsat[TRIALS], r_sat[TRIALS], r_comp[TRIALS] = {0};
    volatile float sink = 0.0f;
    float out = 0.0f;
    for (int t = 0; t < TRIALS; ++t) {
        double t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update(&ctrl_off, 0.001f, 0.0f, &out); sink = out; }
        r_off[t] = (now_s() - t0) * 1e9 / ITERS;

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update(&ctrl_unsat, 0.001f, 0.0f, &out); sink = out; }
        r_unsat[t] = (now_s() - t0) * 1e9 / ITERS;

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) { pidr_update(&ctrl_sat, 20.0f, 0.0f, &out); sink = out; }
        r_sat[t] = (now_s() - t0) * 1e9 / ITERS;

        if (has_comp) {
            esp_anti_windup_result_t awr;
            t0 = now_s();
            for (int i = 0; i < ITERS; ++i) { esp_anti_windup_update(&ec_group, 20.0f, 0.0f, &awr); sink = awr.applied; }
            r_comp[t] = (now_s() - t0) * 1e9 / ITERS;
        }
    }
    (void)sink;
    sort_trials(r_off); sort_trials(r_unsat); sort_trials(r_sat); sort_trials(r_comp);
    if (has_comp) {
        printf("| %-14s | %6.2f ns | %6.2f ns | %6.2f ns | %6.2f ns |\n",
               label, r_off[2], r_unsat[2], r_sat[2], r_comp[2]);
    } else {
        printf("| %-14s | %6.2f ns | %6.2f ns | %6.2f ns | %9s |\n",
               label, r_off[2], r_unsat[2], r_sat[2], "N/A");
    }
}

static void bench_tracking_case(const char *label, size_t n, bool with_i, bool with_phase) {
    enum { ITERS = 500000 };
    static pidr_resonator_config_t pres[64];
    static pidr_resonator_coeff_t coeffs[64];
    static pidr_resonator_state_t s0[64], s1[64], s2[64], s3[64], ws_s[64];

    for (size_t i = 0U; i < n; ++i) {
        pres[i] = (pidr_resonator_config_t){
            .frequency_hz = 60.0f * (float)(i + 1U),
            .kr = 20.0f,
            .damping_hz = 2.0f,
            .phase_lead_rad = with_phase ? 0.2f : 0.0f
        };
    }

    const pidr_config_t cfg = {
        .sample_rate_hz = 20000.0f, .kp = 1.0f, .ki = with_i ? 20.0f : 0.0f,
        .kd = with_i ? 0.002f : 0.0f, .derivative_filter_tau_s = with_i ? 0.004f : 0.0f,
        .output_min = -10.0f, .output_max = 10.0f, .anti_windup_tracking_time_s = 0.005f,
        .resonators = (n > 0U) ? pres : NULL, .resonator_count = n,
    };
    const pidr_model_storage_t ms = {coeffs, n};
    const pidr_instance_storage_t is0 = {s0, n, NULL, 0U};
    const pidr_instance_storage_t is1 = {s1, n, NULL, 0U};
    const pidr_instance_storage_t is2 = {s2, n, NULL, 0U};
    const pidr_instance_storage_t is3 = {s3, n, NULL, 0U};
    pidr_workspace_t ws = {ws_s, NULL, n};

    pidr_model_t model;
    pidr_controller_t c_upd, c_res0, c_simp, c_sid;
    pidr_prepare(&model, &cfg, (n > 0U) ? &ms : NULL);
    pidr_init(&c_upd,  &model, (n > 0U) ? &is0 : NULL, (n > 0U) ? &ws : NULL);
    pidr_init(&c_res0, &model, (n > 0U) ? &is1 : NULL, (n > 0U) ? &ws : NULL);
    pidr_init(&c_simp, &model, (n > 0U) ? &is2 : NULL, (n > 0U) ? &ws : NULL);
    pidr_init(&c_sid,  &model, (n > 0U) ? &is3 : NULL, (n > 0U) ? &ws : NULL);

    double r_upd[TRIALS], r_res0[TRIALS], r_simp[TRIALS], r_sid[TRIALS];
    volatile float sink = 0.0f;
    float out = 0.0f;

    for (int t = 0; t < TRIALS; ++t) {
        double t0 = now_s();
        for (int i = 0; i < ITERS; ++i) {
            pidr_update(&c_upd, 1.0f, 0.0f, &out);
            sink = out;
        }
        r_upd[t] = (now_s() - t0) * 1e9 / ITERS;

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) {
            pidr_update(&c_res0, 1.0f, 0.0f, &out);
            pidr_apply_tracking(&c_res0, out); /* residual == 0 fast-path */
            sink = out;
        }
        r_res0[t] = ((now_s() - t0) * 1e9 / ITERS) - r_upd[t];

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) {
            pidr_update(&c_simp, 1.0f, 0.0f, &out);
            pidr_apply_tracking(&c_simp, out - 1.0f); /* non-zero residual */
            sink = out;
        }
        r_simp[t] = ((now_s() - t0) * 1e9 / ITERS) - r_upd[t];

        t0 = now_s();
        for (int i = 0; i < ITERS; ++i) {
            pidr_update(&c_sid, 1.0f, 0.0f, &out);
            pidr_apply_tracking_for_sample(&c_sid, pidr_get_sample_id(&c_sid), out - 1.0f);
            sink = out;
        }
        r_sid[t] = ((now_s() - t0) * 1e9 / ITERS) - r_upd[t];
    }
    (void)sink;
    sort_trials(r_upd); sort_trials(r_res0); sort_trials(r_simp); sort_trials(r_sid);
    printf("| %-14s | %6.2f ns | %6.2f ns | %6.2f ns | %6.2f ns |\n",
           label, r_upd[2], r_res0[2], r_simp[2], r_sid[2]);
}

int main(void) {
    printf("=== Pure PID Benchmark (median [min..max] ns/iter, 5 trials) ===\n");
    printf("| Config         | esp_pid (ns)        | pidr_fix (ns)       | pidr_var (ns)       |\n");
    bench_pid_case("P_only",        2.0f, 0.0f, 0.0f,  0.0f,  false);
    bench_pid_case("PI_only",       1.2f, 5.0f, 0.0f,  0.0f,  false);
    bench_pid_case("PID_err_filt",  1.0f, 5.0f, 0.05f, 0.01f, false);
    bench_pid_case("PID_meas_filt", 1.0f, 5.0f, 0.05f, 0.01f, true);

    printf("\n=== PR & Unified PIDR Benchmark (median ns/iter, 5 trials) ===\n");
    printf("|  N | p |   esp_pr  | pidr_PR_nD| pidr_PR_wD| composed  | pidr_PIDR |\n");
    const size_t ns[] = {1U, 3U, 5U, 16U, 32U, 64U};
    for (size_t i = 0U; i < sizeof(ns) / sizeof(ns[0]); ++i) {
        bench_pr_pidr_case(ns[i], false);
        bench_pr_pidr_case(ns[i], true);
    }

    printf("\n=== Phase 6B Anti-Windup Overhead (median ns/iter, 5 trials) ===\n");
    printf("| Case           | AW_off    | AW_unsat  | AW_sat    | Comp_sat  |\n");
    bench_aw_case("PID_N0",        0U,  true,  false);
    bench_aw_case("PR_N5_noph",    5U,  false, false);
    bench_aw_case("PR_N5_phase",   5U,  false, true);
    bench_aw_case("PIDR_N1_noph",  1U,  true,  false);
    bench_aw_case("PIDR_N5_noph",  5U,  true,  false);
    bench_aw_case("PIDR_N5_phase", 5U,  true,  true);
    bench_aw_case("PIDR_N16_noph", 16U, true,  false);
    bench_aw_case("PIDR_N16_ph",   16U, true,  true);
    bench_aw_case("PIDR_N64_noph", 64U, true,  false);
    bench_aw_case("PIDR_N64_ph",   64U, true,  true);

    printf("\n=== Phase 6C External Tracking Incremental Cost (median ns/iter, 5 trials) ===\n");
    printf("| Case           | Upd_only  | +Trk_res0 | +Trk_simp | +Trk_id   |\n");
    bench_tracking_case("PID_N0",        0U,  true,  false);
    bench_tracking_case("PR_N5_noph",    5U,  false, false);
    bench_tracking_case("PR_N5_phase",   5U,  false, true);
    bench_tracking_case("PIDR_N1_noph",  1U,  true,  false);
    bench_tracking_case("PIDR_N5_noph",  5U,  true,  false);
    bench_tracking_case("PIDR_N5_phase", 5U,  true,  true);
    bench_tracking_case("PIDR_N16_noph", 16U, true,  false);
    bench_tracking_case("PIDR_N16_ph",   16U, true,  true);
    bench_tracking_case("PIDR_N64_noph", 64U, true,  false);
    bench_tracking_case("PIDR_N64_ph",   64U, true,  true);
    return 0;
}
