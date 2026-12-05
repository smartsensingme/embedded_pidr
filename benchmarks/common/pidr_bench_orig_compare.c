/*
 * Optional comparison harness against the pinned original components:
 *   - esp_pid         (6f0e5092a8a86089511c4040ce7396d34c43cef6)
 *   - esp_pr          (9203077344b0701a07ee18d96d42019bb94763fe)
 *   - esp_anti_windup (ba7b730507b0d64069be29a1cc1d0da25bb3f2b8)
 *
 * Compiled ONLY when PIDR_BENCH_HAS_ORIGINALS=1 (development benchmarks in
 * host generic and ESP-IDF). Strictly external to embedded_pidr core.
 */

#include "pidr_bench_common.h"

#if defined(PIDR_BENCH_HAS_ORIGINALS) && (PIDR_BENCH_HAS_ORIGINALS != 0)

#include "esp_anti_windup.h"
#include "esp_pid.h"
#include "esp_pr.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ORIG_FS_HZ            20000.0f
#define ORIG_DT_S             (1.0f / ORIG_FS_HZ)
#define ORIG_KP               1.25f
#define ORIG_KI               40.0f
#define ORIG_KD               0.0004f
#define ORIG_TAU_S            0.002f
#define ORIG_TT_S             0.005f
#define ORIG_FUNDAMENTAL_HZ   60.0f
#define ORIG_KR               12.0f
#define ORIG_DAMPING_HZ       2.0f
#define ORIG_PHASE_RAD        0.25f
#define ORIG_PI_D             3.14159265358979323846

static bool g_orig_waves_ready = false;
static float g_orig_ref_unsat[PIDR_BENCH_WAVE_LEN];
static float g_orig_meas_unsat[PIDR_BENCH_WAVE_LEN];
static float g_orig_ref_sat[PIDR_BENCH_WAVE_LEN];
static float g_orig_meas_sat[PIDR_BENCH_WAVE_LEN];

static uint64_t orig_default_diff(uint64_t start, uint64_t end) {
    return end - start;
}

static void init_orig_waves(void) {
    if (g_orig_waves_ready) {
        return;
    }
    for (size_t i = 0U; i < PIDR_BENCH_WAVE_LEN; ++i) {
        const double ph = (2.0 * ORIG_PI_D * (double)i) / (double)PIDR_BENCH_WAVE_LEN;
        const double s1 = sin(ph);
        const double s3 = 0.25 * sin(3.0 * ph);
        g_orig_ref_unsat[i] = (float)(0.8 * s1 + s3);
        g_orig_meas_unsat[i] = (float)(0.2 * cos(ph));
        g_orig_ref_sat[i] = (float)(8.5 + 3.0 * s1 + 1.5 * s3);
        g_orig_meas_sat[i] = (float)(0.25 * cos(ph));
    }
    g_orig_waves_ready = true;
}

static bool run_esp_pid_case(const pidr_bench_platform_t *plat,
                             const pidr_bench_case_t *bc,
                             double overhead,
                             const char *val_status) {
    uint64_t (*const diff_fn)(uint64_t, uint64_t) =
        (plat->counter_diff != NULL) ? plat->counter_diff : orig_default_diff;

    const bool is_sat = (bc->scenario == PIDR_BENCH_SCEN_INT_SAT);
    const esp_pid_config_t ec = {
        .kp = ORIG_KP,
        .ki = (bc->ctrl_kind == PIDR_BENCH_CTRL_P) ? 0.0f : ORIG_KI,
        .kd = (bc->ctrl_kind == PIDR_BENCH_CTRL_PID) ? ORIG_KD : 0.0f,
        .output_min = is_sat ? -2.0f : -1.0e5f,
        .output_max = is_sat ? 2.0f : 1.0e5f,
        .derivative_filter_tau_s = (bc->ctrl_kind == PIDR_BENCH_CTRL_PID) ? ORIG_TAU_S : 0.0f,
        .anti_windup_tracking_time_s = bc->aw_enabled ? ORIG_TT_S : 0.0f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
        .tracking_mode = ESP_PID_TRACKING_INTERNAL
    };
    esp_pid_t ep;
    if (esp_pid_init(&ep, &ec) != ESP_OK) {
        return false;
    }

    float out = 0.0f;
    const float *refs = is_sat ? g_orig_ref_sat : g_orig_ref_unsat;
    const float *meass = is_sat ? g_orig_meas_sat : g_orig_meas_unsat;

    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        const size_t w = i & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_pid_update(&ep, refs[w], meass[w], ORIG_DT_S, &out);
    }

    static uint64_t raw[PIDR_BENCH_LATENCY_SAMPLES];
    uint32_t sat_cnt = 0U;
    for (uint32_t i = 0U; i < PIDR_BENCH_LATENCY_SAMPLES; ++i) {
        const size_t w = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        if (plat->measure_individual_in_critical && plat->enter_critical != NULL) {
            plat->enter_critical(plat->ctx);
        }
        const uint64_t t0 = plat->read_counter(plat->ctx);
        const esp_err_t err = esp_pid_update(&ep, refs[w], meass[w], ORIG_DT_S, &out);
        const uint64_t t1 = plat->read_counter(plat->ctx);
        if (plat->measure_individual_in_critical && plat->exit_critical != NULL) {
            plat->exit_critical(plat->ctx);
        }
        if (err != ESP_OK) {
            return false;
        }
        raw[i] = diff_fn(t0, t1);
        PIDR_BENCH_SINK_FLOAT(out);
        if (ep.state.output != ep.state.unsaturated_output) {
            ++sat_cnt;
        }
    }

    pidr_bench_run_result_t res = {0};
    pidr_bench_compute_stats(raw, PIDR_BENCH_LATENCY_SAMPLES, overhead, &res.latency);

    (void)esp_pid_reset(&ep);
    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        const size_t w = i & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_pid_update(&ep, refs[w], meass[w], ORIG_DT_S, &out);
    }
    const uint64_t tb0 = plat->read_counter(plat->ctx);
    for (uint32_t i = 0U; i < PIDR_BENCH_THROUGHPUT_CALLS; ++i) {
        const size_t w = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_pid_update(&ep, refs[w], meass[w], ORIG_DT_S, &out);
        PIDR_BENCH_SINK_FLOAT(out);
    }
    const uint64_t tb1 = plat->read_counter(plat->ctx);
    double tb_net = (double)diff_fn(tb0, tb1) - overhead;
    if (tb_net < 0.0) { tb_net = 0.0; }
    res.throughput_calls = PIDR_BENCH_THROUGHPUT_CALLS;
    res.throughput_per_call = tb_net / (double)PIDR_BENCH_THROUGHPUT_CALLS;
    res.saturated_samples = sat_cnt;
    res.aw_nonzero_samples = (is_sat && bc->aw_enabled) ? sat_cnt : 0U;
    res.path_verified = is_sat ? (sat_cnt > 0U) : (sat_cnt == 0U);
    pidr_bench_print_csv_row(plat, "orig_esp_pid", bc, &res, val_status);
    return true;
}

static bool run_esp_pr_case(const pidr_bench_platform_t *plat,
                            const pidr_bench_case_t *bc,
                            double overhead,
                            const char *val_status) {
    if (bc->resonator_count == 0U || bc->resonator_count > ESP_PR_MAX_RESONATORS) {
        return true;
    }
    uint64_t (*const diff_fn)(uint64_t, uint64_t) =
        (plat->counter_diff != NULL) ? plat->counter_diff : orig_default_diff;

    const bool is_sat = (bc->scenario == PIDR_BENCH_SCEN_INT_SAT);
    static esp_pr_resonator_config_t rcfg[ESP_PR_MAX_RESONATORS];
    for (size_t i = 0U; i < bc->resonator_count; ++i) {
        rcfg[i] = (esp_pr_resonator_config_t){
            .frequency_hz = ORIG_FUNDAMENTAL_HZ * (float)(i + 1U),
            .kr = ORIG_KR,
            .damping_hz = ORIG_DAMPING_HZ,
            .phase_lead_rad = bc->phase_comp ? ORIG_PHASE_RAD : 0.0f
        };
    }
    const esp_pr_config_t ec = {
        .sample_rate_hz = ORIG_FS_HZ,
        .kp = ORIG_KP,
        .output_min = is_sat ? -2.0f : -1.0e5f,
        .output_max = is_sat ? 2.0f : 1.0e5f,
        .anti_windup_tracking_time_s = bc->aw_enabled ? ORIG_TT_S : 0.0f,
        .tracking_mode = ESP_PR_TRACKING_INTERNAL,
        .resonators = rcfg,
        .resonator_count = bc->resonator_count
    };
    static esp_pr_model_t model;
    static esp_pr_t pr;
    if (esp_pr_prepare(&model, &ec) != ESP_OK || esp_pr_init(&pr, &model) != ESP_OK) {
        return false;
    }

    float out = 0.0f;
    const float *refs = is_sat ? g_orig_ref_sat : g_orig_ref_unsat;
    const float *meass = is_sat ? g_orig_meas_sat : g_orig_meas_unsat;

    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        const size_t w = i & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_pr_update(&pr, refs[w], meass[w], &out);
    }

    static uint64_t raw[PIDR_BENCH_LATENCY_SAMPLES];
    uint32_t sat_cnt = 0U;
    for (uint32_t i = 0U; i < PIDR_BENCH_LATENCY_SAMPLES; ++i) {
        const size_t w = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        if (plat->measure_individual_in_critical && plat->enter_critical != NULL) {
            plat->enter_critical(plat->ctx);
        }
        const uint64_t t0 = plat->read_counter(plat->ctx);
        const esp_err_t err = esp_pr_update(&pr, refs[w], meass[w], &out);
        const uint64_t t1 = plat->read_counter(plat->ctx);
        if (plat->measure_individual_in_critical && plat->exit_critical != NULL) {
            plat->exit_critical(plat->ctx);
        }
        if (err != ESP_OK) {
            return false;
        }
        raw[i] = diff_fn(t0, t1);
        PIDR_BENCH_SINK_FLOAT(out);
        if (pr.diagnostics.saturated) {
            ++sat_cnt;
        }
    }

    pidr_bench_run_result_t res = {0};
    pidr_bench_compute_stats(raw, PIDR_BENCH_LATENCY_SAMPLES, overhead, &res.latency);

    (void)esp_pr_reset(&pr);
    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        const size_t w = i & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_pr_update(&pr, refs[w], meass[w], &out);
    }
    const uint64_t tb0 = plat->read_counter(plat->ctx);
    for (uint32_t i = 0U; i < PIDR_BENCH_THROUGHPUT_CALLS; ++i) {
        const size_t w = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_pr_update(&pr, refs[w], meass[w], &out);
        PIDR_BENCH_SINK_FLOAT(out);
    }
    const uint64_t tb1 = plat->read_counter(plat->ctx);
    double tb_net = (double)diff_fn(tb0, tb1) - overhead;
    if (tb_net < 0.0) { tb_net = 0.0; }
    res.throughput_calls = PIDR_BENCH_THROUGHPUT_CALLS;
    res.throughput_per_call = tb_net / (double)PIDR_BENCH_THROUGHPUT_CALLS;
    res.saturated_samples = sat_cnt;
    res.aw_nonzero_samples = (is_sat && bc->aw_enabled) ? sat_cnt : 0U;
    res.path_verified = is_sat ? (sat_cnt > 0U) : (sat_cnt == 0U);
    pidr_bench_print_csv_row(plat, "orig_esp_pr", bc, &res, val_status);
    return true;
}

static bool run_composed_pidr_case(const pidr_bench_platform_t *plat,
                                   const pidr_bench_case_t *bc,
                                   double overhead,
                                   const char *val_status) {
    if (bc->resonator_count == 0U || bc->resonator_count > ESP_PR_MAX_RESONATORS) {
        return true;
    }
    uint64_t (*const diff_fn)(uint64_t, uint64_t) =
        (plat->counter_diff != NULL) ? plat->counter_diff : orig_default_diff;

    const bool is_sat = (bc->scenario == PIDR_BENCH_SCEN_INT_SAT);
    static esp_pr_resonator_config_t rcfg[ESP_PR_MAX_RESONATORS];
    for (size_t i = 0U; i < bc->resonator_count; ++i) {
        rcfg[i] = (esp_pr_resonator_config_t){
            .frequency_hz = ORIG_FUNDAMENTAL_HZ * (float)(i + 1U),
            .kr = ORIG_KR,
            .damping_hz = ORIG_DAMPING_HZ,
            .phase_lead_rad = bc->phase_comp ? ORIG_PHASE_RAD : 0.0f
        };
    }

    const float u_min = is_sat ? -2.0f : -1.0e5f;
    const float u_max = is_sat ? 2.0f : 1.0e5f;
    const esp_pid_config_t pid_cfg = {
        .kp = ORIG_KP, .ki = ORIG_KI, .kd = ORIG_KD,
        .output_min = u_min, .output_max = u_max,
        .derivative_filter_tau_s = ORIG_TAU_S,
        .anti_windup_tracking_time_s = 0.0f,
        .derivative_source = ESP_PID_DERIVATIVE_ON_ERROR,
        .tracking_mode = ESP_PID_TRACKING_EXTERNAL
    };
    const esp_pr_config_t pr_cfg = {
        .sample_rate_hz = ORIG_FS_HZ, .kp = 0.0f,
        .output_min = u_min, .output_max = u_max,
        .anti_windup_tracking_time_s = 0.0f,
        .tracking_mode = ESP_PR_TRACKING_EXTERNAL,
        .resonators = rcfg,
        .resonator_count = bc->resonator_count
    };

    static esp_pid_t pid;
    static esp_pr_model_t pr_model;
    static esp_pr_t pr;
    static esp_anti_windup_t aw;
    if (esp_pid_init(&pid, &pid_cfg) != ESP_OK ||
        esp_pr_prepare(&pr_model, &pr_cfg) != ESP_OK ||
        esp_pr_init(&pr, &pr_model) != ESP_OK) {
        return false;
    }

    const esp_anti_windup_participant_t parts[2] = {
        {.kind = ESP_ANTI_WINDUP_PID, .controller.pid = &pid, .weight = 0.5f},
        {.kind = ESP_ANTI_WINDUP_PR,  .controller.pr = &pr,   .weight = 0.5f}
    };
    const esp_anti_windup_config_t aw_cfg = {
        .minimum = is_sat ? -2.0f : -1.0e5f,
        .maximum = is_sat ? 2.0f : 1.0e5f,
        .dt_s = ORIG_DT_S,
        .tracking_time_s = bc->aw_enabled ? ORIG_TT_S : 0.0f,
        .participants = parts,
        .count = 2U
    };
    if (esp_anti_windup_init(&aw, &aw_cfg) != ESP_OK) {
        return false;
    }

    esp_anti_windup_result_t aw_res;
    const float *refs = is_sat ? g_orig_ref_sat : g_orig_ref_unsat;
    const float *meass = is_sat ? g_orig_meas_sat : g_orig_meas_unsat;

    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        const size_t w = i & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_anti_windup_update(&aw, refs[w], meass[w], &aw_res);
    }

    static uint64_t raw[PIDR_BENCH_LATENCY_SAMPLES];
    uint32_t sat_cnt = 0U;
    uint32_t aw_nz = 0U;
    for (uint32_t i = 0U; i < PIDR_BENCH_LATENCY_SAMPLES; ++i) {
        const size_t w = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        if (plat->measure_individual_in_critical && plat->enter_critical != NULL) {
            plat->enter_critical(plat->ctx);
        }
        const uint64_t t0 = plat->read_counter(plat->ctx);
        const esp_err_t err = esp_anti_windup_update(&aw, refs[w], meass[w], &aw_res);
        const uint64_t t1 = plat->read_counter(plat->ctx);
        if (plat->measure_individual_in_critical && plat->exit_critical != NULL) {
            plat->exit_critical(plat->ctx);
        }
        if (err != ESP_OK) {
            return false;
        }
        raw[i] = diff_fn(t0, t1);
        PIDR_BENCH_SINK_FLOAT(aw_res.applied);
        if (aw_res.saturated) { ++sat_cnt; }
        if (aw_res.saturation_error != 0.0f && bc->aw_enabled) { ++aw_nz; }
    }

    pidr_bench_run_result_t res = {0};
    pidr_bench_compute_stats(raw, PIDR_BENCH_LATENCY_SAMPLES, overhead, &res.latency);

    (void)esp_anti_windup_reset(&aw);
    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        const size_t w = i & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_anti_windup_update(&aw, refs[w], meass[w], &aw_res);
    }
    const uint64_t tb0 = plat->read_counter(plat->ctx);
    for (uint32_t i = 0U; i < PIDR_BENCH_THROUGHPUT_CALLS; ++i) {
        const size_t w = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)esp_anti_windup_update(&aw, refs[w], meass[w], &aw_res);
        PIDR_BENCH_SINK_FLOAT(aw_res.applied);
    }
    const uint64_t tb1 = plat->read_counter(plat->ctx);
    double tb_net = (double)diff_fn(tb0, tb1) - overhead;
    if (tb_net < 0.0) { tb_net = 0.0; }
    res.throughput_calls = PIDR_BENCH_THROUGHPUT_CALLS;
    res.throughput_per_call = tb_net / (double)PIDR_BENCH_THROUGHPUT_CALLS;
    res.saturated_samples = sat_cnt;
    res.aw_nonzero_samples = aw_nz;
    res.path_verified = is_sat ? (sat_cnt > 0U && aw_nz > 0U) : (sat_cnt == 0U);
    pidr_bench_print_csv_row(plat, "orig_composed_pidr", bc, &res, val_status);
    return true;
}

bool pidr_bench_run_originals_comparison(const pidr_bench_platform_t *plat,
                                         double overhead,
                                         const char *validation_status) {
    if (plat == NULL || plat->read_counter == NULL) {
        return false;
    }
    init_orig_waves();

    static const pidr_bench_case_t orig_cases[] = {
        {"pid_n0_aw_unsat",          PIDR_BENCH_CTRL_PID,  0U, false, false, true, PIDR_BENCH_SCEN_UNSAT},
        {"pid_n0_int_sat",           PIDR_BENCH_CTRL_PID,  0U, false, false, true, PIDR_BENCH_SCEN_INT_SAT},
        {"pr_n1_noph_nodiag_unsat",  PIDR_BENCH_CTRL_PR,   1U, false, false, true, PIDR_BENCH_SCEN_UNSAT},
        {"pr_n5_noph_nodiag_unsat",  PIDR_BENCH_CTRL_PR,   5U, false, false, true, PIDR_BENCH_SCEN_UNSAT},
        {"pr_n5_ph_nodiag_sat",      PIDR_BENCH_CTRL_PR,   5U, true,  false, true, PIDR_BENCH_SCEN_INT_SAT},
        {"pr_n16_noph_nodiag_unsat", PIDR_BENCH_CTRL_PR,  16U, false, false, true, PIDR_BENCH_SCEN_UNSAT},
        {"pidr_n1_noph_unsat",       PIDR_BENCH_CTRL_PIDR, 1U, false, false, true, PIDR_BENCH_SCEN_UNSAT},
        {"pidr_n5_noph_nodiag_unsat",PIDR_BENCH_CTRL_PIDR, 5U, false, false, true, PIDR_BENCH_SCEN_UNSAT},
        {"pidr_n5_ph_int_sat",       PIDR_BENCH_CTRL_PIDR, 5U, true,  false, true, PIDR_BENCH_SCEN_INT_SAT},
        {"pidr_n16_ph_int_sat",      PIDR_BENCH_CTRL_PIDR,16U, true,  false, true, PIDR_BENCH_SCEN_INT_SAT}
    };

    bool ok = true;
    for (size_t i = 0U; i < sizeof(orig_cases) / sizeof(orig_cases[0]); ++i) {
        const pidr_bench_case_t *bc = &orig_cases[i];
        if (bc->ctrl_kind == PIDR_BENCH_CTRL_PID) {
            ok = run_esp_pid_case(plat, bc, overhead, validation_status) && ok;
        } else if (bc->ctrl_kind == PIDR_BENCH_CTRL_PR) {
            ok = run_esp_pr_case(plat, bc, overhead, validation_status) && ok;
        } else if (bc->ctrl_kind == PIDR_BENCH_CTRL_PIDR) {
            ok = run_composed_pidr_case(plat, bc, overhead, validation_status) && ok;
        }
    }
    return ok;
}

#endif /* PIDR_BENCH_HAS_ORIGINALS */
