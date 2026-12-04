#include "ref_models.h"

#include <math.h>
#include <string.h>

static double clamp_d(double v, double lo, double hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/* ============================================================================
 * Reference B: Incremental SOGI-Tustin in double precision
 * ============================================================================ */

bool ref_sogi_inc_init(ref_sogi_inc_double_t *r,
                       double sample_rate_hz,
                       const ref_resonator_params_t *params,
                       double tracking_share) {
    if (!r || !params || !isfinite(sample_rate_hz) || sample_rate_hz <= 0.0 ||
        !isfinite(params->frequency_hz) || params->frequency_hz <= 0.0 ||
        params->frequency_hz >= sample_rate_hz * 0.5 ||
        !isfinite(params->kr) || params->kr < 0.0 ||
        !isfinite(params->damping_hz) || params->damping_hz <= 0.0 ||
        !isfinite(params->phase_lead_rad) || !isfinite(tracking_share) ||
        tracking_share < 0.0) {
        return false;
    }

    const double g = tan(REF_PI * params->frequency_hz / sample_rate_hz);
    const double c = 2.0 * (params->damping_hz / params->frequency_hz) * g;
    const double d = 1.0 + c + g * g;
    const double k1 = -2.0 * (c + g * g) / d;
    const double k2 = -2.0 * g / d;
    const double ke = params->kr * c / d;
    const double cp = (params->phase_lead_rad == 0.0) ? 1.0 : cos(params->phase_lead_rad);
    const double cq = (params->phase_lead_rad == 0.0) ? 0.0 : -sin(params->phase_lead_rad);

    /* Strict second-order Jury conditions on incremental transition matrix */
    const double gk2 = g * k2;
    if (!(gk2 - k1 > 0.0 && -2.0 * gk2 > 0.0 && 4.0 + 2.0 * k1 > 0.0)) {
        return false;
    }

    memset(r, 0, sizeof(*r));
    r->k1 = k1;
    r->k2 = k2;
    r->ke = ke;
    r->g = g;
    r->cp = cp;
    r->cq = cq;
    r->track_p = tracking_share * cp;
    r->track_q = tracking_share * cq;
    r->phase_compensated = (params->kr > 0.0) && (cp != 1.0 || cq != 0.0);
    return true;
}

void ref_sogi_inc_reset(ref_sogi_inc_double_t *r) {
    if (!r) {
        return;
    }
    r->p = 0.0;
    r->q = 0.0;
    r->prev_error = 0.0;
}

double ref_sogi_inc_step(ref_sogi_inc_double_t *r, double error) {
    const double input = error + r->prev_error;
    const double p_prev = r->p;
    const double q_prev = r->q;
    const double dp = fma(r->k1, p_prev, fma(r->k2, q_prev, r->ke * input));
    const double p_new = p_prev + dp;
    const double q_new = fma(r->g, p_new + p_prev, q_prev);
    r->p = p_new;
    r->q = q_new;
    r->prev_error = error;
    if (!r->phase_compensated) {
        return p_new;
    }
    return fma(r->cp, p_new, r->cq * q_new);
}

void ref_sogi_inc_apply_tracking(ref_sogi_inc_double_t *r, double correction) {
    if (correction == 0.0) {
        return;
    }
    r->p = fma(r->track_p, correction, r->p);
    if (r->phase_compensated) {
        r->q = fma(r->track_q, correction, r->q);
    }
}

/* ============================================================================
 * Reference C: Independent mathematical model (Tustin 2nd-order transfer fn)
 * ============================================================================ */

bool ref_sogi_tf_init(ref_sogi_tf_double_t *r,
                      double sample_rate_hz,
                      const ref_resonator_params_t *params) {
    if (!r || !params || !isfinite(sample_rate_hz) || sample_rate_hz <= 0.0 ||
        !isfinite(params->frequency_hz) || params->frequency_hz <= 0.0 ||
        params->frequency_hz >= sample_rate_hz * 0.5 ||
        !isfinite(params->kr) || params->kr < 0.0 ||
        !isfinite(params->damping_hz) || params->damping_hz <= 0.0 ||
        !isfinite(params->phase_lead_rad)) {
        return false;
    }

    const double g = tan(REF_PI * params->frequency_hz / sample_rate_hz);
    const double c = 2.0 * (params->damping_hz / params->frequency_hz) * g;
    const double d = 1.0 + c + g * g;
    const double cp = (params->phase_lead_rad == 0.0) ? 1.0 : cos(params->phase_lead_rad);
    const double cq = (params->phase_lead_rad == 0.0) ? 0.0 : -sin(params->phase_lead_rad);

    /* Direct Tustin transfer function R(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2) */
    const double b0 = (params->kr * c * (cp + g * cq)) / d;
    const double b1 = (2.0 * params->kr * c * g * cq) / d;
    const double b2 = (params->kr * c * (-cp + g * cq)) / d;
    const double a1 = (2.0 * (g * g - 1.0)) / d;
    const double a2 = (1.0 - c + g * g) / d;

    /* Jury stability for 1 + a1 z^-1 + a2 z^-2 */
    if (!(1.0 - a2 > 0.0 && 1.0 + a1 + a2 > 0.0 && 1.0 - a1 + a2 > 0.0)) {
        return false;
    }

    memset(r, 0, sizeof(*r));
    r->b0 = b0;
    r->b1 = b1;
    r->b2 = b2;
    r->a1 = a1;
    r->a2 = a2;
    return true;
}

void ref_sogi_tf_reset(ref_sogi_tf_double_t *r) {
    if (!r) {
        return;
    }
    r->e1 = 0.0;
    r->e2 = 0.0;
    r->u1 = 0.0;
    r->u2 = 0.0;
}

double ref_sogi_tf_step(ref_sogi_tf_double_t *r, double error) {
    const double u = r->b0 * error + r->b1 * r->e1 + r->b2 * r->e2
                     - r->a1 * r->u1 - r->a2 * r->u2;
    r->e2 = r->e1;
    r->e1 = error;
    r->u2 = r->u1;
    r->u1 = u;
    return u;
}

void ref_sogi_tf_freq_response(const ref_sogi_tf_double_t *r,
                               double sample_rate_hz,
                               double eval_freq_hz,
                               double *out_mag,
                               double *out_phase_rad) {
    const double w = 2.0 * REF_PI * eval_freq_hz / sample_rate_hz;
    const double c1 = cos(w);
    const double s1 = -sin(w);
    const double c2 = cos(2.0 * w);
    const double s2 = -sin(2.0 * w);

    const double nr = r->b0 + r->b1 * c1 + r->b2 * c2;
    const double ni = r->b1 * s1 + r->b2 * s2;
    const double dr = 1.0 + r->a1 * c1 + r->a2 * c2;
    const double di = r->a1 * s1 + r->a2 * s2;

    const double denom = dr * dr + di * di;
    const double hr = (nr * dr + ni * di) / denom;
    const double hi = (ni * dr - nr * di) / denom;

    if (out_mag) {
        *out_mag = hypot(hr, hi);
    }
    if (out_phase_rad) {
        *out_phase_rad = atan2(hi, hr);
    }
}

/* ============================================================================
 * Independent unified PIDR + centralized post-sample anti-windup in double
 * ============================================================================ */

bool ref_pidr_init(ref_pidr_double_t *ctrl, const ref_pidr_config_t *cfg) {
    if (!ctrl || !cfg || !isfinite(cfg->sample_rate_hz) || cfg->sample_rate_hz <= 0.0 ||
        !isfinite(cfg->output_min) || !isfinite(cfg->output_max) ||
        cfg->output_min >= cfg->output_max ||
        !isfinite(cfg->tracking_time_s) || cfg->tracking_time_s < 0.0 ||
        !isfinite(cfg->derivative_filter_tau_s) || cfg->derivative_filter_tau_s < 0.0 ||
        cfg->resonator_count > REF_PIDR_MAX_BRANCHES ||
        !isfinite(cfg->weight_i) || cfg->weight_i < 0.0) {
        return false;
    }

    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->cfg = *cfg;
    ctrl->dt_s = 1.0 / cfg->sample_rate_hz;
    ctrl->aw_alpha = (cfg->tracking_time_s > 0.0)
                         ? -expm1(-ctrl->dt_s / cfg->tracking_time_s)
                         : 0.0;

    double w_sum = (cfg->ki != 0.0) ? cfg->weight_i : 0.0;
    for (size_t i = 0; i < cfg->resonator_count; ++i) {
        if (!isfinite(cfg->weight_r[i]) || cfg->weight_r[i] < 0.0) {
            return false;
        }
        if (cfg->resonators[i].kr > 0.0) {
            w_sum += cfg->weight_r[i];
        }
    }

    ctrl->norm_weight_i = (w_sum > 0.0 && cfg->ki != 0.0) ? (cfg->weight_i / w_sum) : 0.0;
    for (size_t i = 0; i < cfg->resonator_count; ++i) {
        const double wr = (w_sum > 0.0 && cfg->resonators[i].kr > 0.0)
                              ? (cfg->weight_r[i] / w_sum)
                              : 0.0;
        ctrl->norm_weight_r[i] = wr;
        if (!ref_sogi_inc_init(&ctrl->branches[i], cfg->sample_rate_hz,
                               &cfg->resonators[i], wr)) {
            return false;
        }
    }
    return true;
}

void ref_pidr_reset(ref_pidr_double_t *ctrl) {
    if (!ctrl) {
        return;
    }
    ctrl->integral = 0.0;
    ctrl->filtered_derivative = 0.0;
    ctrl->prev_error = 0.0;
    ctrl->prev_measurement = 0.0;
    ctrl->prev_valid = false;
    ctrl->last_u_p = 0.0;
    ctrl->last_u_i = 0.0;
    ctrl->last_u_d = 0.0;
    ctrl->last_requested = 0.0;
    ctrl->last_applied = 0.0;
    ctrl->last_sat_error = 0.0;
    ctrl->last_correction = 0.0;
    ctrl->tracking_applied = false;
    for (size_t i = 0; i < ctrl->cfg.resonator_count; ++i) {
        ref_sogi_inc_reset(&ctrl->branches[i]);
        ctrl->last_u_r[i] = 0.0;
    }
}

double ref_pidr_step(ref_pidr_double_t *ctrl, double reference, double measurement) {
    const double error = reference - measurement;
    const double u_p = ctrl->cfg.kp * error;

    if (ctrl->prev_valid && ctrl->cfg.kd != 0.0) {
        const double raw_d = ctrl->cfg.derivative_on_measurement
                                 ? (measurement - ctrl->prev_measurement) / ctrl->dt_s
                                 : (error - ctrl->prev_error) / ctrl->dt_s;
        const double alpha_d = (ctrl->cfg.derivative_filter_tau_s > 0.0)
                                   ? ctrl->dt_s / (ctrl->cfg.derivative_filter_tau_s + ctrl->dt_s)
                                   : 1.0;
        ctrl->filtered_derivative += alpha_d * (raw_d - ctrl->filtered_derivative);
    }
    const double d_sign = ctrl->cfg.derivative_on_measurement ? -1.0 : 1.0;
    const double u_d = d_sign * ctrl->cfg.kd * ctrl->filtered_derivative;

    ctrl->integral += ctrl->cfg.ki * error * ctrl->dt_s;
    const double u_i = ctrl->integral;

    double requested = u_p + u_i + u_d;
    for (size_t i = 0; i < ctrl->cfg.resonator_count; ++i) {
        const double ur = ref_sogi_inc_step(&ctrl->branches[i], error);
        ctrl->last_u_r[i] = ur;
        requested += ur;
    }

    const double applied = clamp_d(requested, ctrl->cfg.output_min, ctrl->cfg.output_max);
    const double sat_error = applied - requested;
    const double correction = ctrl->aw_alpha * sat_error;

    if (correction != 0.0) {
        if (ctrl->norm_weight_i > 0.0) {
            ctrl->integral = fma(ctrl->norm_weight_i, correction, ctrl->integral);
        }
        for (size_t i = 0; i < ctrl->cfg.resonator_count; ++i) {
            ref_sogi_inc_apply_tracking(&ctrl->branches[i], correction);
        }
    }

    ctrl->prev_error = error;
    ctrl->prev_measurement = measurement;
    ctrl->prev_valid = true;
    ctrl->last_u_p = u_p;
    ctrl->last_u_i = u_i;
    ctrl->last_u_d = u_d;
    ctrl->last_requested = requested;
    ctrl->last_applied = applied;
    ctrl->last_sat_error = sat_error;
    ctrl->last_correction = correction;
    ctrl->tracking_applied = false;
    return applied;
}

bool ref_pidr_apply_external_tracking(ref_pidr_double_t *ctrl, double actual_output) {
    if (!ctrl || !ctrl->prev_valid || ctrl->tracking_applied || !isfinite(actual_output)) {
        return false;
    }
    const double residual = actual_output - ctrl->last_applied;
    const double correction = ctrl->aw_alpha * residual;
    if (correction != 0.0) {
        if (ctrl->norm_weight_i > 0.0) {
            ctrl->integral = fma(ctrl->norm_weight_i, correction, ctrl->integral);
        }
        for (size_t i = 0; i < ctrl->cfg.resonator_count; ++i) {
            ref_sogi_inc_apply_tracking(&ctrl->branches[i], correction);
        }
    }
    ctrl->tracking_applied = true;
    return true;
}
