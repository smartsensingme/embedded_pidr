#include "pidr_internal.h"

#include <math.h>

float pidr_aw_step_alpha(const pidr_model_t *model,
                         float dt_s,
                         bool dt_valid) {
    if (!model->aw_enabled || !dt_valid) {
        return 0.0f;
    }
    if (model->timing_mode == PIDR_TIMING_FIXED) {
        return model->aw_alpha;
    }
    if (model->anti_windup_mode == PIDR_AW_EULER_LEGACY) {
        return dt_s / model->anti_windup_tracking_time_s;
    }
    return -expm1f(-dt_s / model->anti_windup_tracking_time_s);
}

pidr_err_t pidr_aw_apply_integral(const pidr_model_t *model,
                                  float candidate_integral,
                                  float correction,
                                  float *out_integral) {
    if (correction == 0.0f || model->aw_weight_i == 0.0f) {
        *out_integral = candidate_integral;
        return PIDR_OK;
    }
    const float updated = fmaf(model->aw_weight_i, correction, candidate_integral);
    if (!isfinite(updated)) {
        return PIDR_ERR_NUMERIC;
    }
    *out_integral = updated;
    return PIDR_OK;
}

pidr_err_t pidr_aw_apply_resonators(const pidr_model_t *model,
                                    pidr_workspace_t *workspace,
                                    float correction) {
    /* Mandatory fast-path: skip branch loop completely when correction == 0.0f. */
    if (correction == 0.0f || model->resonator_count == 0U) {
        return PIDR_OK;
    }

    const size_t count = model->resonator_count;
    const pidr_resonator_coeff_t *coeffs = model->coeffs;
    pidr_resonator_state_t *cand = workspace->candidate_states;

    /* Exact post-sample resonant tracking geometry from esp_pr (9203077):
     *   !phase_compensated: p += track_p * correction (q untouched)
     *    phase_compensated: p += track_p * correction, q += track_q * correction */
    if (!model->phase_compensated) {
        for (size_t i = 0U; i < count; ++i) {
            cand[i].p = fmaf(coeffs[i].track_p, correction, cand[i].p);
            if (!isfinite(cand[i].p)) {
                return PIDR_ERR_NUMERIC;
            }
        }
    } else {
        for (size_t i = 0U; i < count; ++i) {
            const pidr_resonator_coeff_t *c = &coeffs[i];
            cand[i].p = fmaf(c->track_p, correction, cand[i].p);
            cand[i].q = fmaf(c->track_q, correction, cand[i].q);
            if (!isfinite(cand[i].p) || !isfinite(cand[i].q)) {
                return PIDR_ERR_NUMERIC;
            }
        }
    }
    return PIDR_OK;
}
