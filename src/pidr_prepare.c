#include "pidr_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

static bool timing_mode_valid(pidr_timing_mode_t mode) {
    return mode == PIDR_TIMING_FIXED || mode == PIDR_TIMING_VARIABLE;
}

static bool derivative_source_valid(pidr_derivative_source_t src) {
    return src == PIDR_DERIVATIVE_ON_ERROR ||
           src == PIDR_DERIVATIVE_ON_MEASUREMENT;
}

static bool aw_mode_valid(pidr_anti_windup_mode_t mode) {
    return mode == PIDR_AW_EXPONENTIAL || mode == PIDR_AW_EULER_LEGACY;
}

static bool aw_weight_mode_valid(pidr_aw_weight_mode_t mode) {
    return mode == PIDR_AW_WEIGHTS_AUTO || mode == PIDR_AW_WEIGHTS_EXPLICIT;
}

static pidr_exec_path_t select_exec_path(bool has_p,
                                         bool has_i,
                                         bool has_d,
                                         bool has_r,
                                         bool phase_comp) {
    if (!has_p && !has_i && !has_d && !has_r) {
        return PIDR_PATH_NONE;
    }
    if (!has_r) {
        if (!has_i && !has_d) {
            return PIDR_PATH_P;
        }
        if (has_i && !has_d) {
            return PIDR_PATH_PI;
        }
        return PIDR_PATH_PID;
    }
    if (!has_i && !has_d) {
        return phase_comp ? PIDR_PATH_PR_PHASE : PIDR_PATH_PR_NO_PHASE;
    }
    return phase_comp ? PIDR_PATH_PIDR_PHASE : PIDR_PATH_PIDR_NO_PHASE;
}

pidr_err_t pidr_prepare(pidr_model_t *model,
                        const pidr_config_t *config,
                        const pidr_model_storage_t *storage) {
    if (model == NULL || config == NULL || pidr_ptrs_same(model, config)) {
        return PIDR_ERR_INVALID_ARG;
    }

    if (!isfinite(config->kp) || !isfinite(config->ki) || !isfinite(config->kd) ||
        !isfinite(config->derivative_filter_tau_s) ||
        config->derivative_filter_tau_s < 0.0f ||
        !isfinite(config->output_min) || !isfinite(config->output_max) ||
        config->output_min >= config->output_max ||
        !isfinite(config->anti_windup_tracking_time_s) ||
        config->anti_windup_tracking_time_s < 0.0f ||
        !isfinite(config->maximum_dt_s) || config->maximum_dt_s < 0.0f ||
        !isfinite(config->aw_weight_i) || config->aw_weight_i < 0.0f ||
        !derivative_source_valid(config->derivative_source) ||
        !timing_mode_valid(config->timing_mode) ||
        !aw_mode_valid(config->anti_windup_mode) ||
        !aw_weight_mode_valid(config->aw_weight_mode)) {
        return PIDR_ERR_INVALID_ARG;
    }

    const size_t n = config->resonator_count;
    if (config->timing_mode == PIDR_TIMING_VARIABLE) {
        if (n > 0U) {
            return PIDR_ERR_UNSUPPORTED;
        }
        if (!isfinite(config->sample_rate_hz) || config->sample_rate_hz < 0.0f) {
            return PIDR_ERR_INVALID_ARG;
        }
    } else {
        if (!isfinite(config->sample_rate_hz) || config->sample_rate_hz <= 0.0f) {
            return PIDR_ERR_INVALID_ARG;
        }
    }

    if (config->anti_windup_mode == PIDR_AW_EULER_LEGACY && n > 0U) {
        return PIDR_ERR_UNSUPPORTED;
    }

    if (pidr_mul_overflow_size(n, sizeof(pidr_resonator_config_t)) ||
        pidr_mul_overflow_size(n, sizeof(pidr_resonator_coeff_t))) {
        return PIDR_ERR_INVALID_ARG;
    }

    pidr_resonator_coeff_t *coeffs_buf = NULL;
    size_t coeffs_cap = 0U;
    if (n > 0U) {
        if (config->resonators == NULL || storage == NULL ||
            storage->coeffs == NULL) {
            return PIDR_ERR_INVALID_ARG;
        }
        if (pidr_mul_overflow_size(storage->capacity,
                                   sizeof(pidr_resonator_coeff_t))) {
            return PIDR_ERR_INVALID_ARG;
        }
        if (storage->capacity < n) {
            return PIDR_ERR_INSUFFICIENT_CAPACITY;
        }
        if (pidr_ptrs_same(storage->coeffs, config->resonators) ||
            pidr_ptrs_same(storage->coeffs, model)) {
            return PIDR_ERR_INVALID_ARG;
        }
        coeffs_buf = storage->coeffs;
        coeffs_cap = storage->capacity;
    }

    /* Precompute fixed-dt PID discrete coefficients in double -> float (Pass 1). */
    float dt_s = 0.0f;
    float ki_dt = 0.0f;
    float derivative_alpha = 0.0f;
    const float kd_signed =
        (config->derivative_source == PIDR_DERIVATIVE_ON_MEASUREMENT)
            ? -config->kd
            : config->kd;

    if (config->timing_mode == PIDR_TIMING_FIXED) {
        const double dt_d = 1.0 / (double)config->sample_rate_hz;
        const double ki_dt_d = (config->ki != 0.0f)
                                   ? ((double)config->ki * dt_d)
                                   : 0.0;
        const double d_alpha_d =
            (config->kd != 0.0f)
                ? ((config->derivative_filter_tau_s > 0.0f)
                       ? (dt_d / ((double)config->derivative_filter_tau_s + dt_d))
                       : 1.0)
                : 0.0;
        if (!isfinite(dt_d) || dt_d <= 0.0 || dt_d > (double)FLT_MAX ||
            !isfinite(ki_dt_d) || fabs(ki_dt_d) > (double)FLT_MAX ||
            !isfinite(d_alpha_d) || d_alpha_d < 0.0 || d_alpha_d > 1.0) {
            return PIDR_ERR_NUMERIC;
        }
        dt_s = (float)dt_d;
        ki_dt = (float)ki_dt_d;
        derivative_alpha = (float)d_alpha_d;
        if (!isfinite(dt_s) || dt_s <= 0.0f ||
            !isfinite(ki_dt) || !isfinite(derivative_alpha)) {
            return PIDR_ERR_NUMERIC;
        }
    }

    /* Pass 1: validate every resonator config before touching *model or coeffs[]. */
    bool phase_comp = false;
    bool has_active_resonator = false;
    for (size_t i = 0U; i < n; ++i) {
        const pidr_resonator_config_t *r = &config->resonators[i];
        if (!pidr_resonator_config_valid(r) ||
            (double)r->frequency_hz >= (double)config->sample_rate_hz * 0.5) {
            return PIDR_ERR_INVALID_ARG;
        }
        if (r->kr > 0.0f) {
            has_active_resonator = true;
            if (r->phase_lead_rad != 0.0f) {
                phase_comp = true;
            }
        }
    }

    /* Pass 2: build candidate model and commit atomically (cannot fail). */
    pidr_model_t next;
    memset(&next, 0, sizeof(next));
    next.coeffs = coeffs_buf;
    next.resonator_count = n;
    next.coeffs_capacity = coeffs_cap;
    next.sample_rate_hz = config->sample_rate_hz;
    next.dt_s = dt_s;
    next.kp = config->kp;
    next.ki = config->ki;
    next.ki_dt = ki_dt;
    next.kd = config->kd;
    next.kd_signed = kd_signed;
    next.derivative_filter_tau_s = config->derivative_filter_tau_s;
    next.derivative_alpha = derivative_alpha;
    next.output_min = config->output_min;
    next.output_max = config->output_max;
    next.anti_windup_tracking_time_s = config->anti_windup_tracking_time_s;
    next.maximum_dt_s = config->maximum_dt_s;
    next.derivative_source = config->derivative_source;
    next.timing_mode = config->timing_mode;
    next.anti_windup_mode = config->anti_windup_mode;
    next.has_integral = (config->ki != 0.0f);
    next.has_derivative = (config->kd != 0.0f);
    next.has_resonators = (n > 0U && has_active_resonator);
    next.phase_compensated = phase_comp;
    next.aw_enabled = (config->anti_windup_tracking_time_s > 0.0f);
    next.exec_path = select_exec_path(config->kp != 0.0f,
                                      next.has_integral,
                                      next.has_derivative,
                                      n > 0U,
                                      phase_comp);
    next.prepared = true;

    if (n > 0U) {
        /* SOGI-Tustin coefficient discretization & Jury check belong to Phase 4. */
        memset(coeffs_buf, 0, n * sizeof(pidr_resonator_coeff_t));
    }
    *model = next;
    return PIDR_OK;
}

pidr_err_t pidr_make_harmonics(pidr_resonator_config_t *destination,
                               size_t count,
                               float fundamental_hz,
                               const unsigned *orders,
                               const float *kr,
                               const float *damping_hz,
                               const float *phase_lead_rad,
                               const float *aw_weight) {
    if (destination == NULL || orders == NULL || kr == NULL ||
        damping_hz == NULL || count == 0U ||
        pidr_mul_overflow_size(count, sizeof(pidr_resonator_config_t)) ||
        !isfinite(fundamental_hz) || fundamental_hz <= 0.0f) {
        return PIDR_ERR_INVALID_ARG;
    }

    /* Pass 1: validate all entries without writing to destination (zero VLA/heap). */
    for (size_t i = 0U; i < count; ++i) {
        if (orders[i] == 0U) {
            return PIDR_ERR_INVALID_ARG;
        }
        const pidr_resonator_config_t cand = {
            .frequency_hz = fundamental_hz * (float)orders[i],
            .kr = kr[i],
            .damping_hz = damping_hz[i],
            .phase_lead_rad = (phase_lead_rad != NULL) ? phase_lead_rad[i] : 0.0f,
            .aw_weight = (aw_weight != NULL) ? aw_weight[i] : 0.0f,
        };
        if (!pidr_resonator_config_valid(&cand)) {
            return PIDR_ERR_INVALID_ARG;
        }
    }

    /* Pass 2: commit all validated entries. */
    for (size_t i = 0U; i < count; ++i) {
        destination[i] = (pidr_resonator_config_t){
            .frequency_hz = fundamental_hz * (float)orders[i],
            .kr = kr[i],
            .damping_hz = damping_hz[i],
            .phase_lead_rad = (phase_lead_rad != NULL) ? phase_lead_rad[i] : 0.0f,
            .aw_weight = (aw_weight != NULL) ? aw_weight[i] : 0.0f,
        };
    }
    return PIDR_OK;
}
