#include "pidr_bench_common.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Canonical cross-platform benchmark parameters (§5). */
#define BENCH_FS_HZ            20000.0f
#define BENCH_KP               1.25f
#define BENCH_KI               40.0f
#define BENCH_KD               0.0004f
#define BENCH_TAU_S            0.002f
#define BENCH_TT_S             0.005f
#define BENCH_FUNDAMENTAL_HZ   60.0f
#define BENCH_KR               12.0f
#define BENCH_DAMPING_HZ       2.0f
#define BENCH_PHASE_RAD        0.25f
#define BENCH_PI_D             3.14159265358979323846

static bool g_waves_ready = false;
static float g_ref_unsat[PIDR_BENCH_WAVE_LEN];
static float g_meas_unsat[PIDR_BENCH_WAVE_LEN];
static float g_ref_sat[PIDR_BENCH_WAVE_LEN];
static float g_meas_sat[PIDR_BENCH_WAVE_LEN];
static float g_var_dt[PIDR_BENCH_WAVE_LEN];

static void emit_line(const pidr_bench_platform_t *plat, const char *line) {
    if (plat != NULL && plat->print_line != NULL) {
        plat->print_line(line);
    } else {
        puts(line);
    }
}

static uint64_t default_diff(uint64_t start, uint64_t end) {
    return end - start;
}

static void init_waves_once(void) {
    if (g_waves_ready) {
        return;
    }
    for (size_t i = 0U; i < PIDR_BENCH_WAVE_LEN; ++i) {
        const double ph = (2.0 * BENCH_PI_D * (double)i) / (double)PIDR_BENCH_WAVE_LEN;
        const double s1 = sin(ph);
        const double s3 = 0.25 * sin(3.0 * ph);
        g_ref_unsat[i] = (float)(0.8 * s1 + s3);
        g_meas_unsat[i] = (float)(0.2 * cos(ph));
        /* Large positive+harmonic excitation to guarantee saturation / tracking residual. */
        g_ref_sat[i] = (float)(8.5 + 3.0 * s1 + 1.5 * s3);
        g_meas_sat[i] = (float)(0.25 * cos(ph));
        /* Variable dt oscillating around 50 us (40 us .. 60 us). */
        g_var_dt[i] = (float)(50.0e-6 + 10.0e-6 * s1);
    }
    g_waves_ready = true;
}

/* Standardized benchmark matrix covering §6. */
static const pidr_bench_case_t g_bench_cases[] = {
    /* Pure P, PI, PID (N = 0) */
    {"p_n0_unsat",               PIDR_BENCH_CTRL_P,          0U, false, false, false, PIDR_BENCH_SCEN_UNSAT},
    {"pi_n0_unsat",              PIDR_BENCH_CTRL_PI,         0U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pi_n0_int_sat",            PIDR_BENCH_CTRL_PI,         0U, false, false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pid_n0_aw_off",            PIDR_BENCH_CTRL_PID,        0U, false, false, false, PIDR_BENCH_SCEN_UNSAT},
    {"pid_n0_aw_unsat",          PIDR_BENCH_CTRL_PID,        0U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pid_n0_int_sat",           PIDR_BENCH_CTRL_PID,        0U, false, false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pid_n0_ext_zero",          PIDR_BENCH_CTRL_PID,        0U, false, false, true,  PIDR_BENCH_SCEN_EXT_ZERO},
    {"pid_n0_ext_nonzero",       PIDR_BENCH_CTRL_PID,        0U, false, false, true,  PIDR_BENCH_SCEN_EXT_NONZERO},
    {"pid_n0_int_and_ext",       PIDR_BENCH_CTRL_PID,        0U, false, false, true,  PIDR_BENCH_SCEN_INT_AND_EXT},
    {"pid_var_dt_n0_unsat",      PIDR_BENCH_CTRL_PID_VAR_DT, 0U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pid_var_dt_n0_int_sat",    PIDR_BENCH_CTRL_PID_VAR_DT, 0U, false, false, true,  PIDR_BENCH_SCEN_INT_SAT},

    /* PR scaling & axes (N = 1, 3, 5, 16, 32, 64) */
    {"pr_n1_noph_nodiag_unsat",  PIDR_BENCH_CTRL_PR,         1U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n1_ph_nodiag_unsat",    PIDR_BENCH_CTRL_PR,         1U, true,  false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n3_noph_nodiag_unsat",  PIDR_BENCH_CTRL_PR,         3U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n3_ph_diag_unsat",      PIDR_BENCH_CTRL_PR,         3U, true,  true,  true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n5_noph_nodiag_unsat",  PIDR_BENCH_CTRL_PR,         5U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n5_noph_nodiag_sat",    PIDR_BENCH_CTRL_PR,         5U, false, false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pr_n5_ph_nodiag_sat",      PIDR_BENCH_CTRL_PR,         5U, true,  false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pr_n16_noph_nodiag_unsat", PIDR_BENCH_CTRL_PR,        16U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n16_ph_nodiag_unsat",   PIDR_BENCH_CTRL_PR,        16U, true,  false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n32_noph_nodiag_unsat", PIDR_BENCH_CTRL_PR,        32U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pr_n64_noph_nodiag_unsat", PIDR_BENCH_CTRL_PR,        64U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},

    /* PIR representative */
    {"pir_n3_noph_unsat",        PIDR_BENCH_CTRL_PIR,        3U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pir_n5_ph_int_sat",        PIDR_BENCH_CTRL_PIR,        5U, true,  false, true,  PIDR_BENCH_SCEN_INT_SAT},

    /* PIDR full matrix: N = 1, 3, 5, 16, 32, 64, 128 + phase/diag/AW/tracking axes */
    {"pidr_n1_noph_unsat",       PIDR_BENCH_CTRL_PIDR,       1U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n3_noph_unsat",       PIDR_BENCH_CTRL_PIDR,       3U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n5_noph_aw_off",      PIDR_BENCH_CTRL_PIDR,       5U, false, false, false, PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n5_noph_nodiag_unsat",PIDR_BENCH_CTRL_PIDR,       5U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n5_noph_diag_unsat",  PIDR_BENCH_CTRL_PIDR,       5U, false, true,  true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n5_ph_nodiag_unsat",  PIDR_BENCH_CTRL_PIDR,       5U, true,  false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n5_ph_diag_unsat",    PIDR_BENCH_CTRL_PIDR,       5U, true,  true,  true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n5_noph_int_sat",     PIDR_BENCH_CTRL_PIDR,       5U, false, false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pidr_n5_ph_int_sat",       PIDR_BENCH_CTRL_PIDR,       5U, true,  false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pidr_n5_noph_ext_zero",    PIDR_BENCH_CTRL_PIDR,       5U, false, false, true,  PIDR_BENCH_SCEN_EXT_ZERO},
    {"pidr_n5_noph_ext_nonzero", PIDR_BENCH_CTRL_PIDR,       5U, false, false, true,  PIDR_BENCH_SCEN_EXT_NONZERO},
    {"pidr_n5_ph_int_and_ext",   PIDR_BENCH_CTRL_PIDR,       5U, true,  false, true,  PIDR_BENCH_SCEN_INT_AND_EXT},
    {"pidr_n16_noph_unsat",      PIDR_BENCH_CTRL_PIDR,      16U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n16_ph_unsat",        PIDR_BENCH_CTRL_PIDR,      16U, true,  false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n16_ph_int_sat",      PIDR_BENCH_CTRL_PIDR,      16U, true,  false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pidr_n32_noph_unsat",      PIDR_BENCH_CTRL_PIDR,      32U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n32_ph_unsat",        PIDR_BENCH_CTRL_PIDR,      32U, true,  false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n64_noph_unsat",      PIDR_BENCH_CTRL_PIDR,      64U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n64_ph_unsat",        PIDR_BENCH_CTRL_PIDR,      64U, true,  false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n64_ph_int_sat",      PIDR_BENCH_CTRL_PIDR,      64U, true,  false, true,  PIDR_BENCH_SCEN_INT_SAT},
    {"pidr_n128_noph_unsat",     PIDR_BENCH_CTRL_PIDR,     128U, false, false, true,  PIDR_BENCH_SCEN_UNSAT},
    {"pidr_n128_ph_unsat",       PIDR_BENCH_CTRL_PIDR,     128U, true,  false, true,  PIDR_BENCH_SCEN_UNSAT}
};

const pidr_bench_case_t *pidr_bench_get_cases(size_t *out_count) {
    if (out_count != NULL) {
        *out_count = sizeof(g_bench_cases) / sizeof(g_bench_cases[0]);
    }
    return g_bench_cases;
}

const char *pidr_bench_ctrl_kind_name(pidr_bench_ctrl_kind_t kind) {
    switch (kind) {
        case PIDR_BENCH_CTRL_P:          return "P";
        case PIDR_BENCH_CTRL_PI:         return "PI";
        case PIDR_BENCH_CTRL_PID:        return "PID";
        case PIDR_BENCH_CTRL_PID_VAR_DT: return "PID_VAR_DT";
        case PIDR_BENCH_CTRL_PR:         return "PR";
        case PIDR_BENCH_CTRL_PIR:        return "PIR";
        case PIDR_BENCH_CTRL_PIDR:       return "PIDR";
        default:                         return "UNKNOWN";
    }
}

const char *pidr_bench_scenario_name(pidr_bench_scenario_t scen) {
    switch (scen) {
        case PIDR_BENCH_SCEN_UNSAT:       return "none";
        case PIDR_BENCH_SCEN_INT_SAT:     return "internal";
        case PIDR_BENCH_SCEN_EXT_ZERO:    return "external_zero";
        case PIDR_BENCH_SCEN_EXT_NONZERO: return "external_nonzero";
        case PIDR_BENCH_SCEN_INT_AND_EXT: return "internal_and_external";
        default:                          return "unknown";
    }
}

uint32_t pidr_bench_hash_float(uint32_t h, float v) {
    uint32_t bits = 0U;
    /* Normalize -0.0f to +0.0f so bit-pattern hash is canonical for zero. */
    if (v == 0.0f) {
        v = 0.0f;
    }
    memcpy(&bits, &v, sizeof(bits));
    h ^= (bits & 0xFFU);
    h *= 16777619U;
    h ^= ((bits >> 8U) & 0xFFU);
    h *= 16777619U;
    h ^= ((bits >> 16U) & 0xFFU);
    h *= 16777619U;
    h ^= ((bits >> 24U) & 0xFFU);
    h *= 16777619U;
    return h;
}

uint32_t pidr_bench_hash_model(const pidr_model_t *model) {
    if (model == NULL || !model->prepared) {
        return 0U;
    }
    uint32_t h = 2166136261U;
    h = pidr_bench_hash_float(h, model->dt_s);
    h = pidr_bench_hash_float(h, model->kp);
    h = pidr_bench_hash_float(h, model->ki_dt);
    h = pidr_bench_hash_float(h, model->kd_signed);
    h = pidr_bench_hash_float(h, model->derivative_alpha);
    h = pidr_bench_hash_float(h, model->aw_alpha);
    h = pidr_bench_hash_float(h, model->aw_weight_i);
    for (size_t i = 0U; i < model->resonator_count; ++i) {
        const pidr_resonator_coeff_t *c = &model->coeffs[i];
        h = pidr_bench_hash_float(h, c->k1);
        h = pidr_bench_hash_float(h, c->k2);
        h = pidr_bench_hash_float(h, c->ke);
        h = pidr_bench_hash_float(h, c->g);
        h = pidr_bench_hash_float(h, c->cp);
        h = pidr_bench_hash_float(h, c->cq);
        h = pidr_bench_hash_float(h, c->track_p);
        h = pidr_bench_hash_float(h, c->track_q);
    }
    return h;
}

static bool prepare_case_controller(const pidr_bench_case_t *bc,
                                    pidr_bench_storage_t *st) {
    const size_t n = bc->resonator_count;
    if (n > st->capacity) {
        return false;
    }
    for (size_t i = 0U; i < n; ++i) {
        st->res_configs[i] = (pidr_resonator_config_t){
            .frequency_hz = BENCH_FUNDAMENTAL_HZ * (float)(i + 1U),
            .kr = BENCH_KR,
            .damping_hz = BENCH_DAMPING_HZ,
            .phase_lead_rad = bc->phase_comp ? BENCH_PHASE_RAD : 0.0f,
            .aw_weight = 0.0f
        };
    }

    float ki = 0.0f;
    float kd = 0.0f;
    float tau = 0.0f;
    pidr_timing_mode_t tmode = PIDR_TIMING_FIXED;
    float fs = BENCH_FS_HZ;

    switch (bc->ctrl_kind) {
        case PIDR_BENCH_CTRL_P:
            break;
        case PIDR_BENCH_CTRL_PI:
            ki = BENCH_KI;
            break;
        case PIDR_BENCH_CTRL_PID:
            ki = BENCH_KI;
            kd = BENCH_KD;
            tau = BENCH_TAU_S;
            break;
        case PIDR_BENCH_CTRL_PID_VAR_DT:
            ki = BENCH_KI;
            kd = BENCH_KD;
            tau = BENCH_TAU_S;
            tmode = PIDR_TIMING_VARIABLE;
            fs = 0.0f;
            break;
        case PIDR_BENCH_CTRL_PR:
            break;
        case PIDR_BENCH_CTRL_PIR:
            ki = BENCH_KI;
            break;
        case PIDR_BENCH_CTRL_PIDR:
            ki = BENCH_KI;
            kd = BENCH_KD;
            tau = BENCH_TAU_S;
            break;
        default:
            return false;
    }

    float u_min = -1.0e5f;
    float u_max = 1.0e5f;
    if (bc->scenario == PIDR_BENCH_SCEN_INT_SAT) {
        u_min = -2.0f;
        u_max = 2.0f;
    } else if (bc->scenario == PIDR_BENCH_SCEN_INT_AND_EXT) {
        u_min = -3.0f;
        u_max = 3.0f;
    }

    const pidr_config_t cfg = {
        .sample_rate_hz = fs,
        .kp = BENCH_KP,
        .ki = ki,
        .kd = kd,
        .derivative_filter_tau_s = tau,
        .output_min = u_min,
        .output_max = u_max,
        .anti_windup_tracking_time_s = bc->aw_enabled ? BENCH_TT_S : 0.0f,
        .maximum_dt_s = (tmode == PIDR_TIMING_VARIABLE) ? 0.01f : 0.0f,
        .aw_weight_i = 0.0f,
        .resonators = (n > 0U) ? st->res_configs : NULL,
        .resonator_count = n,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = tmode,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO
    };

    const pidr_model_storage_t ms = {
        .coeffs = (n > 0U) ? st->coeffs : NULL,
        .capacity = n
    };
    const pidr_instance_storage_t is = {
        .states = (n > 0U) ? st->states : NULL,
        .state_capacity = n,
        .diag_resonator_outputs = (n > 0U && bc->diag_enabled) ? st->diag_outputs : NULL,
        .diag_capacity = (n > 0U && bc->diag_enabled) ? n : 0U
    };
    st->workspace = (pidr_workspace_t){
        .candidate_states = (n > 0U) ? st->ws_states : NULL,
        .candidate_outputs = (n > 0U && bc->diag_enabled) ? st->ws_outputs : NULL,
        .capacity = n
    };

    if (pidr_prepare(&st->model, &cfg, (n > 0U) ? &ms : NULL) != PIDR_OK) {
        return false;
    }
    if (pidr_init(&st->ctrl,
                  &st->model,
                  (n > 0U) ? &is : NULL,
                  (n > 0U) ? &st->workspace : NULL) != PIDR_OK) {
        return false;
    }
    return true;
}

static float clamp_ext(float u, float lim) {
    if (u > lim) { return lim; }
    if (u < -lim) { return -lim; }
    return u;
}

static pidr_err_t execute_one_step(const pidr_bench_case_t *bc,
                                   pidr_controller_t *ctrl,
                                   size_t idx,
                                   float *out_val) {
    const bool use_sat_wave = (bc->scenario == PIDR_BENCH_SCEN_INT_SAT ||
                               bc->scenario == PIDR_BENCH_SCEN_EXT_NONZERO ||
                               bc->scenario == PIDR_BENCH_SCEN_INT_AND_EXT);
    const float ref = use_sat_wave ? g_ref_sat[idx] : g_ref_unsat[idx];
    const float meas = use_sat_wave ? g_meas_sat[idx] : g_meas_unsat[idx];
    float out = 0.0f;
    pidr_err_t err;

    if (bc->ctrl_kind == PIDR_BENCH_CTRL_PID_VAR_DT) {
        err = pidr_update_variable_dt(ctrl, ref, meas, g_var_dt[idx], &out);
    } else {
        err = pidr_update(ctrl, ref, meas, &out);
    }
    if (err != PIDR_OK) {
        return err;
    }

    if (bc->scenario == PIDR_BENCH_SCEN_EXT_ZERO) {
        err = pidr_apply_tracking(ctrl, out);
    } else if (bc->scenario == PIDR_BENCH_SCEN_EXT_NONZERO ||
               bc->scenario == PIDR_BENCH_SCEN_INT_AND_EXT) {
        err = pidr_apply_tracking(ctrl, clamp_ext(out, 1.5f));
    }

    *out_val = out;
    return err;
}

bool pidr_bench_run_case(const pidr_bench_platform_t *plat,
                         pidr_bench_storage_t *storage,
                         const pidr_bench_case_t *bc,
                         double overhead,
                         pidr_bench_run_result_t *out_res) {
    if (plat == NULL || storage == NULL || bc == NULL || out_res == NULL ||
        plat->read_counter == NULL) {
        return false;
    }
    *out_res = (pidr_bench_run_result_t){0};
    init_waves_once();

    if (bc->resonator_count > storage->capacity) {
        out_res->skipped = true;
        return true;
    }
    if (!prepare_case_controller(bc, storage)) {
        return false;
    }
    out_res->coeff_hash = pidr_bench_hash_model(&storage->model);

    uint64_t (*const diff_fn)(uint64_t, uint64_t) =
        (plat->counter_diff != NULL) ? plat->counter_diff : default_diff;

    /* 1. Warmup (populate caches / branch predictors, advance initial transient). */
    float out = 0.0f;
    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        if (execute_one_step(bc, &storage->ctrl, i & (PIDR_BENCH_WAVE_LEN - 1U), &out) != PIDR_OK) {
            return false;
        }
    }

    /* 2. Individual-call latency measurements (no logging/alloc inside window). */
    static uint64_t raw_samples[PIDR_BENCH_LATENCY_SAMPLES];
    uint32_t sat_cnt = 0U;
    uint32_t aw_nz_cnt = 0U;
    uint32_t trk_nz_cnt = 0U;

    for (uint32_t i = 0U; i < PIDR_BENCH_LATENCY_SAMPLES; ++i) {
        const size_t widx = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        if (plat->prepare_cold_cache != NULL) {
            plat->prepare_cold_cache(plat->ctx);
        }
        if (plat->measure_individual_in_critical && plat->enter_critical != NULL) {
            plat->enter_critical(plat->ctx);
        }

        const uint64_t t0 = plat->read_counter(plat->ctx);
        const pidr_err_t err = execute_one_step(bc, &storage->ctrl, widx, &out);
        const uint64_t t1 = plat->read_counter(plat->ctx);

        if (plat->measure_individual_in_critical && plat->exit_critical != NULL) {
            plat->exit_critical(plat->ctx);
        }
        if (err != PIDR_OK) {
            return false;
        }
        raw_samples[i] = diff_fn(t0, t1);
        PIDR_BENCH_SINK_FLOAT(out);

        /* Inspect path-execution counters strictly OUTSIDE the timed window. */
        const pidr_diagnostics_t *d = &storage->ctrl.diagnostics;
        if (d->saturated) {
            ++sat_cnt;
        }
        if (d->aw_correction != 0.0f) {
            ++aw_nz_cnt;
        }
        if (d->external_tracking_residual != 0.0f) {
            ++trk_nz_cnt;
        }
    }

    pidr_bench_compute_stats(raw_samples, PIDR_BENCH_LATENCY_SAMPLES, overhead, &out_res->latency);

    /* 3. Block throughput measurement (amortized over PIDR_BENCH_THROUGHPUT_CALLS). */
    if (pidr_reset(&storage->ctrl) != PIDR_OK) {
        return false;
    }
    for (uint32_t i = 0U; i < PIDR_BENCH_WARMUP_SAMPLES; ++i) {
        if (execute_one_step(bc, &storage->ctrl, i & (PIDR_BENCH_WAVE_LEN - 1U), &out) != PIDR_OK) {
            return false;
        }
    }
    const uint64_t tb0 = plat->read_counter(plat->ctx);
    for (uint32_t i = 0U; i < PIDR_BENCH_THROUGHPUT_CALLS; ++i) {
        const size_t widx = (i + PIDR_BENCH_WARMUP_SAMPLES) & (PIDR_BENCH_WAVE_LEN - 1U);
        (void)execute_one_step(bc, &storage->ctrl, widx, &out);
        PIDR_BENCH_SINK_FLOAT(out);
    }
    const uint64_t tb1 = plat->read_counter(plat->ctx);
    const uint64_t tb_diff = diff_fn(tb0, tb1);
    double tb_net = (double)tb_diff - overhead;
    if (tb_net < 0.0) {
        tb_net = 0.0;
    }
    out_res->throughput_calls = PIDR_BENCH_THROUGHPUT_CALLS;
    out_res->throughput_per_call = tb_net / (double)PIDR_BENCH_THROUGHPUT_CALLS;
    out_res->saturated_samples = sat_cnt;
    out_res->aw_nonzero_samples = aw_nz_cnt;
    out_res->tracking_nonzero_samples = trk_nz_cnt;
    out_res->final_output = out;

    /* 4. Verify that the intended code path actually executed (§6). */
    bool ok = true;
    switch (bc->scenario) {
        case PIDR_BENCH_SCEN_UNSAT:
            ok = (sat_cnt == 0U && aw_nz_cnt == 0U && trk_nz_cnt == 0U);
            break;
        case PIDR_BENCH_SCEN_INT_SAT:
            ok = (sat_cnt > 0U);
            if (bc->aw_enabled && bc->ctrl_kind != PIDR_BENCH_CTRL_P) {
                ok = ok && (aw_nz_cnt > 0U);
            }
            break;
        case PIDR_BENCH_SCEN_EXT_ZERO:
            ok = (sat_cnt == 0U && trk_nz_cnt == 0U);
            break;
        case PIDR_BENCH_SCEN_EXT_NONZERO:
            ok = (trk_nz_cnt > 0U);
            break;
        case PIDR_BENCH_SCEN_INT_AND_EXT:
            ok = (sat_cnt > 0U && aw_nz_cnt > 0U && trk_nz_cnt > 0U);
            break;
        default:
            ok = false;
            break;
    }
    out_res->path_verified = ok;
    return true;
}

void pidr_bench_print_abi_report(const pidr_bench_platform_t *plat) {
    char buf[256];
    snprintf(buf, sizeof(buf),
             "# ABI_REPORT mcu=%s board=%s framework=%s sdk=%s compiler=%s",
             plat->mcu, plat->board, plat->framework, plat->sdk_version, plat->compiler);
    emit_line(plat, buf);

    snprintf(buf, sizeof(buf),
             "# STRUCT_SIZES model=%zu ctrl=%zu ws=%zu diag=%zu coeff=%zu state=%zu cfg=%zu res_cfg=%zu enum_err=%zu enum_path=%zu ptr=%zu",
             sizeof(pidr_model_t),
             sizeof(pidr_controller_t),
             sizeof(pidr_workspace_t),
             sizeof(pidr_diagnostics_t),
             sizeof(pidr_resonator_coeff_t),
             sizeof(pidr_resonator_state_t),
             sizeof(pidr_config_t),
             sizeof(pidr_resonator_config_t),
             sizeof(pidr_err_t),
             sizeof(pidr_exec_path_t),
             sizeof(void *));
    emit_line(plat, buf);

    const size_t stack_free =
        (plat->get_stack_free_bytes != NULL) ? plat->get_stack_free_bytes(plat->ctx) : 0U;
    snprintf(buf, sizeof(buf),
             "# EXEC_ENV cpu_freq_hz=%" PRIu64 " timer_is_cycles=%d code_region=%s data_region=%s opt=%s lto=%s mode=%s cache=%s fpu=%s flash_ws=%s stack_free_bytes=%zu",
             plat->cpu_freq_hz,
             plat->timer_is_cycles ? 1 : 0,
             plat->code_region,
             plat->data_region,
             plat->opt_level,
             plat->lto_status,
             plat->exec_mode,
             plat->cache_info,
             plat->fpu_info,
             plat->flash_wait_states,
             stack_free);
    emit_line(plat, buf);
}

void pidr_bench_print_coeff_report(const pidr_bench_platform_t *plat,
                                   pidr_bench_storage_t *storage) {
    /* Prepare canonical PIDR N=5 with phase to expose exact float coeff bit-patterns (§5). */
    const pidr_bench_case_t ref_case = {
        "coeff_ref_pidr_n5_ph", PIDR_BENCH_CTRL_PIDR, 5U, true, false, true, PIDR_BENCH_SCEN_UNSAT
    };
    if (!prepare_case_controller(&ref_case, storage)) {
        emit_line(plat, "# COEFF_REPORT ERROR");
        return;
    }
    const uint32_t h = pidr_bench_hash_model(&storage->model);
    uint32_t b_kidt = 0U, b_kd = 0U, b_da = 0U, b_aw = 0U;
    memcpy(&b_kidt, &storage->model.ki_dt, 4U);
    memcpy(&b_kd, &storage->model.kd_signed, 4U);
    memcpy(&b_da, &storage->model.derivative_alpha, 4U);
    memcpy(&b_aw, &storage->model.aw_alpha, 4U);

    char buf[256];
    snprintf(buf, sizeof(buf),
             "# COEFF_DIGEST case=pidr_n5_ph hash=0x%08" PRIx32 " ki_dt=0x%08" PRIx32
             " kd_signed=0x%08" PRIx32 " d_alpha=0x%08" PRIx32 " aw_alpha=0x%08" PRIx32,
             h, b_kidt, b_kd, b_da, b_aw);
    emit_line(plat, buf);

    for (size_t i = 0U; i < storage->model.resonator_count; ++i) {
        const pidr_resonator_coeff_t *c = &storage->model.coeffs[i];
        uint32_t bk1 = 0U, bk2 = 0U, bke = 0U, bg = 0U, bcp = 0U, bcq = 0U, btp = 0U, btq = 0U;
        memcpy(&bk1, &c->k1, 4U);
        memcpy(&bk2, &c->k2, 4U);
        memcpy(&bke, &c->ke, 4U);
        memcpy(&bg, &c->g, 4U);
        memcpy(&bcp, &c->cp, 4U);
        memcpy(&bcq, &c->cq, 4U);
        memcpy(&btp, &c->track_p, 4U);
        memcpy(&btq, &c->track_q, 4U);
        snprintf(buf, sizeof(buf),
                 "# COEFF_RES[%zu] k1=0x%08" PRIx32 " k2=0x%08" PRIx32 " ke=0x%08" PRIx32
                 " g=0x%08" PRIx32 " cp=0x%08" PRIx32 " cq=0x%08" PRIx32
                 " tp=0x%08" PRIx32 " tq=0x%08" PRIx32,
                 i, bk1, bk2, bke, bg, bcp, bcq, btp, btq);
        emit_line(plat, buf);
    }
}

void pidr_bench_print_csv_header(const pidr_bench_platform_t *plat) {
    emit_line(plat,
              "mcu,board,framework,sdk_version,compiler,cpu_freq_hz,sample_rate_hz,"
              "code_region,data_region,opt_level,lto,exec_mode,impl,case_id,"
              "controller_type,resonator_count,phase_comp,diagnostics,anti_windup,"
              "external_tracking,saturation_cond,timer_unit,"
              "mean,median,min,max_obs,stddev,p95,p99,jitter_range,jitter_p99,"
              "throughput_per_call,time_median_us,time_throughput_us,"
              "sample_count,throughput_calls,overhead,"
              "saturated_samples,aw_nonzero_samples,tracking_nonzero_samples,"
              "path_verified,coeff_hash,validation_result");
}

void pidr_bench_print_csv_row(const pidr_bench_platform_t *plat,
                              const char *impl_name,
                              const pidr_bench_case_t *bc,
                              const pidr_bench_run_result_t *res,
                              const char *validation_status) {
    if (res->skipped) {
        return;
    }
    const char *unit = plat->timer_is_cycles ? "cycles" : "ns";
    double median_us = 0.0;
    double thru_us = 0.0;
    if (plat->timer_is_cycles && plat->cpu_freq_hz > 0U) {
        const double inv_mhz = 1.0e6 / (double)plat->cpu_freq_hz;
        median_us = res->latency.median * inv_mhz;
        thru_us = res->throughput_per_call * inv_mhz;
    } else if (!plat->timer_is_cycles) {
        median_us = res->latency.median * 1.0e-3;
        thru_us = res->throughput_per_call * 1.0e-3;
    }

    const bool has_ext_trk = (bc->scenario == PIDR_BENCH_SCEN_EXT_ZERO ||
                              bc->scenario == PIDR_BENCH_SCEN_EXT_NONZERO ||
                              bc->scenario == PIDR_BENCH_SCEN_INT_AND_EXT);
    const double fs = (bc->ctrl_kind == PIDR_BENCH_CTRL_PID_VAR_DT) ? 0.0 : (double)BENCH_FS_HZ;

    char line[768];
    snprintf(line, sizeof(line),
             "%s,%s,%s,%s,%s,%" PRIu64 ",%.1f,"
             "%s,%s,%s,%s,%s,%s,%s,"
             "%s,%zu,%d,%d,%d,%d,%s,%s,"
             "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
             "%.3f,%.4f,%.4f,"
             "%" PRIu32 ",%" PRIu32 ",%.3f,"
             "%" PRIu32 ",%" PRIu32 ",%" PRIu32 ","
             "%d,0x%08" PRIx32 ",%s",
             plat->mcu, plat->board, plat->framework, plat->sdk_version, plat->compiler,
             plat->cpu_freq_hz, fs,
             plat->code_region, plat->data_region, plat->opt_level, plat->lto_status,
             plat->exec_mode, impl_name, bc->case_id,
             pidr_bench_ctrl_kind_name(bc->ctrl_kind), bc->resonator_count,
             bc->phase_comp ? 1 : 0, bc->diag_enabled ? 1 : 0, bc->aw_enabled ? 1 : 0,
             has_ext_trk ? 1 : 0, pidr_bench_scenario_name(bc->scenario), unit,
             res->latency.mean, res->latency.median, res->latency.min_val, res->latency.max_obs,
             res->latency.stddev, res->latency.p95, res->latency.p99,
             res->latency.jitter_range, res->latency.jitter_p99,
             res->throughput_per_call, median_us, thru_us,
             res->latency.sample_count, res->throughput_calls, res->latency.overhead,
             res->saturated_samples, res->aw_nonzero_samples, res->tracking_nonzero_samples,
             res->path_verified ? 1 : 0, res->coeff_hash,
             (validation_status != NULL) ? validation_status : "NOT_RUN");
    emit_line(plat, line);
}

bool pidr_bench_run_all(const pidr_bench_platform_t *plat,
                        pidr_bench_storage_t *storage,
                        const char *validation_status) {
    const double overhead = pidr_bench_calibrate_overhead(plat);
    size_t count = 0U;
    const pidr_bench_case_t *cases = pidr_bench_get_cases(&count);
    bool all_ok = true;

    pidr_bench_print_csv_header(plat);
    for (size_t i = 0U; i < count; ++i) {
        pidr_bench_run_result_t res;
        if (!pidr_bench_run_case(plat, storage, &cases[i], overhead, &res)) {
            all_ok = false;
            continue;
        }
        if (!res.skipped && !res.path_verified) {
            all_ok = false;
        }
        pidr_bench_print_csv_row(plat, "embedded_pidr", &cases[i], &res, validation_status);
    }
    return all_ok;
}
