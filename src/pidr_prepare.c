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

static pidr_err_t compute_resonator_coeff(const pidr_resonator_config_t *r,
                                          double sample_rate_hz,
                                          double weight_share,
                                          pidr_resonator_coeff_t *out,
                                          bool *phase_comp) {
    /* Exact incremental SOGI-Tustin preparation from esp_pr (9203077),
     * evaluated entirely in double before quantizing to float. */
    const double pi = 3.14159265358979323846;
    const double g = tan(pi * (double)r->frequency_hz / sample_rate_hz);
    const double c = 2.0 * (double)r->damping_hz / (double)r->frequency_hz * g;
    const double d = 1.0 + c + g * g;
    const double k1 = -2.0 * (c + g * g) / d;
    const double k2 = -2.0 * g / d;
    const double ke = (double)r->kr * c / d;

    if (!isfinite(g) || fabs(g) > (double)FLT_MAX ||
        !isfinite(k1) || fabs(k1) > (double)FLT_MAX ||
        !isfinite(k2) || fabs(k2) > (double)FLT_MAX ||
        !isfinite(ke) || fabs(ke) > (double)FLT_MAX) {
        return PIDR_ERR_NUMERIC;
    }

    const double cp =
        (r->phase_lead_rad == 0.0f) ? 1.0 : cos((double)r->phase_lead_rad);
    const double cq =
        (r->phase_lead_rad == 0.0f) ? 0.0 : -sin((double)r->phase_lead_rad);
    const double tp = weight_share * cp;
    const double tq = weight_share * cq;
    if (!isfinite(cp) || !isfinite(cq) || !isfinite(tp) || !isfinite(tq)) {
        return PIDR_ERR_NUMERIC;
    }

    pidr_resonator_coeff_t coef;
    coef.k1 = (float)k1;
    coef.k2 = (float)k2;
    coef.ke = (float)ke;
    coef.g = (float)g;
    coef.cp = (float)cp;
    coef.cq = (float)cq;
    coef.track_p = (float)tp;
    coef.track_q = (float)tq;

    /* Strict second-order Jury stability check AFTER float rounding:
     *   1 - det(A)         = g*k2 - k1 > 0
     *   1 - tr(A) + det(A) = -2*g*k2   > 0
     *   1 + tr(A) + det(A) = 4 + 2*k1  > 0 */
    const double gk2 = (double)coef.g * (double)coef.k2;
    const double k1_d = (double)coef.k1;
    if (!(gk2 - k1_d > 0.0 && -2.0 * gk2 > 0.0 && 4.0 + 2.0 * k1_d > 0.0)) {
        return PIDR_ERR_UNSTABLE;
    }

    if (r->kr > 0.0f && (coef.cp != 1.0f || coef.cq != 0.0f)) {
        *phase_comp = true;
    }
    *out = coef;
    return PIDR_OK;
}

static double resonator_weight_share(const pidr_config_t *config,
                                     const pidr_resonator_config_t *r,
                                     double gain_sum,
                                     double explicit_max,
                                     double explicit_sum_scaled) {
    if (r->kr <= 0.0f) {
        return 0.0;
    }
    if (config->aw_weight_mode == PIDR_AW_WEIGHTS_EXPLICIT) {
        if (explicit_max <= 0.0 || explicit_sum_scaled <= 0.0) {
            return 0.0;
        }
        return ((double)r->aw_weight / explicit_max) / explicit_sum_scaled;
    }
    /* PIDR_AW_WEIGHTS_AUTO (ADR-012 hierarchical policy, beta = 0.5):
     * - Pure PR (ki == 0): exact esp_pr (9203077) share Kr_j / sum(Kr).
     * - PIDR (ki != 0):    0.5 * Kr_j / sum(Kr), invariant to N. */
    const double res_group = (config->ki != 0.0f) ? 0.5 : 1.0;
    return (gain_sum > 0.0) ? (res_group * ((double)r->kr / gain_sum)) : 0.0;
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

    /* ADR-013 strict eligibility: reject explicit positive weight on inactive I. */
    const bool i_eligible = (config->ki != 0.0f);
    if (config->aw_weight_mode == PIDR_AW_WEIGHTS_EXPLICIT &&
        !i_eligible && config->aw_weight_i > 0.0f) {
        return PIDR_ERR_INVALID_ARG;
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
    double dt_d = 0.0;
    const float kd_signed =
        (config->derivative_source == PIDR_DERIVATIVE_ON_MEASUREMENT)
            ? -config->kd
            : config->kd;

    if (config->timing_mode == PIDR_TIMING_FIXED) {
        dt_d = 1.0 / (double)config->sample_rate_hz;
        const double ki_dt_d = i_eligible ? ((double)config->ki * dt_d) : 0.0;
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

    /* Pass 1a: validate resonator configs, strict eligibility, and weight scale. */
    double gain_sum = 0.0;
    double explicit_max = (i_eligible && config->aw_weight_mode == PIDR_AW_WEIGHTS_EXPLICIT)
                              ? (double)config->aw_weight_i
                              : 0.0;
    bool has_active_resonator = false;
    for (size_t i = 0U; i < n; ++i) {
        const pidr_resonator_config_t *r = &config->resonators[i];
        if (!pidr_resonator_config_valid(r) ||
            (double)r->frequency_hz >= (double)config->sample_rate_hz * 0.5) {
            return PIDR_ERR_INVALID_ARG;
        }
        if (r->kr > 0.0f) {
            has_active_resonator = true;
            gain_sum += (double)r->kr;
            if (config->aw_weight_mode == PIDR_AW_WEIGHTS_EXPLICIT &&
                (double)r->aw_weight > explicit_max) {
                explicit_max = (double)r->aw_weight;
            }
        } else if (config->aw_weight_mode == PIDR_AW_WEIGHTS_EXPLICIT &&
                   r->aw_weight > 0.0f) {
            /* ADR-013: positive explicit weight on zero-gain resonator rejected. */
            return PIDR_ERR_INVALID_ARG;
        }
    }
    if (!isfinite(gain_sum)) {
        return PIDR_ERR_NUMERIC;
    }

    /* Scale-invariant sum for explicit weights (immune to overflow/underflow). */
    double explicit_sum_scaled = 0.0;
    if (config->aw_weight_mode == PIDR_AW_WEIGHTS_EXPLICIT && explicit_max > 0.0) {
        if (i_eligible) {
            explicit_sum_scaled += (double)config->aw_weight_i / explicit_max;
        }
        for (size_t i = 0U; i < n; ++i) {
            const pidr_resonator_config_t *r = &config->resonators[i];
            if (r->kr > 0.0f) {
                explicit_sum_scaled += (double)r->aw_weight / explicit_max;
            }
        }
        if (!isfinite(explicit_sum_scaled) || explicit_sum_scaled <= 0.0) {
            return PIDR_ERR_NUMERIC;
        }
    }

    /* Compute normalized integral anti-windup weight in double -> float. */
    double aw_weight_i_d = 0.0;
    bool has_any_aw_weight = false;
    if (config->aw_weight_mode == PIDR_AW_WEIGHTS_EXPLICIT) {
        if (explicit_max > 0.0) {
            has_any_aw_weight = true;
            if (i_eligible) {
                aw_weight_i_d = ((double)config->aw_weight_i / explicit_max) /
                                explicit_sum_scaled;
            }
        }
    } else {
        /* PIDR_AW_WEIGHTS_AUTO (ADR-012): hierarchical beta = 0.5 */
        if (i_eligible && has_active_resonator) {
            aw_weight_i_d = 0.5;
            has_any_aw_weight = true;
        } else if (i_eligible) {
            aw_weight_i_d = 1.0;
            has_any_aw_weight = true;
        } else if (has_active_resonator) {
            aw_weight_i_d = 0.0;
            has_any_aw_weight = true;
        }
    }
    const float aw_weight_i = (float)aw_weight_i_d;

    /* Precompute fixed-dt anti-windup relaxation factor aw_alpha in double -> float. */
    const bool aw_enabled =
        (config->anti_windup_tracking_time_s > 0.0f) && has_any_aw_weight;
    float aw_alpha = 0.0f;
    if (aw_enabled && config->timing_mode == PIDR_TIMING_FIXED) {
        if (config->anti_windup_mode == PIDR_AW_EULER_LEGACY) {
            const double alpha_d = dt_d / (double)config->anti_windup_tracking_time_s;
            if (!isfinite(alpha_d) || alpha_d > (double)FLT_MAX) {
                return PIDR_ERR_NUMERIC;
            }
            aw_alpha = (float)alpha_d;
        } else {
            /* Exact -expm1(-1 / (fs * Tt)) matching esp_pr (9203077). */
            const double alpha_d =
                -expm1(-1.0 / ((double)config->sample_rate_hz *
                               (double)config->anti_windup_tracking_time_s));
            if (!isfinite(alpha_d)) {
                return PIDR_ERR_NUMERIC;
            }
            aw_alpha = (float)alpha_d;
        }
        if (!isfinite(aw_alpha)) {
            return PIDR_ERR_NUMERIC;
        }
    }

    /* Pass 1b: compute & validate EVERY resonator + Jury check into temporary stack
     * storage so any failure leaves *model and coeffs_buf[] 100% untouched (ADR-007). */
    bool phase_comp = false;
    const double fs_d = (double)config->sample_rate_hz;
    for (size_t i = 0U; i < n; ++i) {
        const pidr_resonator_config_t *r = &config->resonators[i];
        const double share = resonator_weight_share(
            config, r, gain_sum, explicit_max, explicit_sum_scaled);
        pidr_resonator_coeff_t tmp;
        const pidr_err_t err =
            compute_resonator_coeff(r, fs_d, share, &tmp, &phase_comp);
        if (err != PIDR_OK) {
            return err;
        }
    }

    /* Pass 2: all validations passed; write coefficients and commit *model atomically. */
    for (size_t i = 0U; i < n; ++i) {
        const pidr_resonator_config_t *r = &config->resonators[i];
        const double share = resonator_weight_share(
            config, r, gain_sum, explicit_max, explicit_sum_scaled);
        bool unused_phase = false;
        (void)compute_resonator_coeff(r, fs_d, share, &coeffs_buf[i], &unused_phase);
    }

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
    next.aw_alpha = aw_alpha;
    next.aw_weight_i = aw_weight_i;
    next.maximum_dt_s = config->maximum_dt_s;
    next.derivative_source = config->derivative_source;
    next.timing_mode = config->timing_mode;
    next.anti_windup_mode = config->anti_windup_mode;
    next.has_integral = i_eligible;
    next.has_derivative = (config->kd != 0.0f);
    next.has_resonators = (n > 0U && has_active_resonator);
    next.phase_compensated = phase_comp;
    next.aw_enabled = aw_enabled;
    next.exec_path = select_exec_path(config->kp != 0.0f,
                                      next.has_integral,
                                      next.has_derivative,
                                      n > 0U,
                                      phase_comp);
    next.prepared = true;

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
