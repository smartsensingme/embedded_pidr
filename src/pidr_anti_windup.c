#include "pidr_internal.h"

#include <math.h>
#include <string.h>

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


static pidr_err_t apply_tracking_common(pidr_controller_t *controller,
                                        bool check_sample_id,
                                        uint32_t sample_id,
                                        float actual_output) {
    if (controller == NULL || !controller->initialized ||
        controller->model == NULL || !controller->model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }

    const pidr_model_t *model = controller->model;

    /* ADR-017: external tracking is unsupported in legacy Euler mode because
     * same-sample output recomposition breaks residual orthogonality. */
    if (model->anti_windup_mode == PIDR_AW_EULER_LEGACY) {
        return PIDR_ERR_UNSUPPORTED;
    }

    if (!isfinite(actual_output)) {
        return PIDR_ERR_INVALID_ARG;
    }

    if (!controller->has_valid_sample || controller->sample_id == 0U) {
        return PIDR_ERR_INVALID_STATE;
    }

    if (check_sample_id && sample_id != controller->sample_id) {
        return PIDR_ERR_INVALID_STATE;
    }

    if (controller->tracking_applied) {
        return PIDR_ERR_INVALID_STATE;
    }

    const size_t n = model->resonator_count;
    if (n > 0U) {
        if (controller->states == NULL || controller->state_capacity < n ||
            controller->workspace == NULL ||
            controller->workspace->candidate_states == NULL ||
            controller->workspace->capacity < n ||
            pidr_ptrs_same(controller->workspace->candidate_states,
                           controller->states)) {
            return PIDR_ERR_INVALID_STATE;
        }
    }

    /* Residual relative to internally saturated output u_sat (no auto-clamping
     * of actual_output, per ADR-015, and no double correction of internal AW). */
    const float residual = actual_output - controller->diagnostics.output;
    if (!isfinite(residual)) {
        return PIDR_ERR_NUMERIC;
    }

    float alpha = 0.0f;
    float correction = 0.0f;
    if (residual != 0.0f && model->aw_enabled &&
        controller->diagnostics.last_dt_valid) {
        if (model->timing_mode == PIDR_TIMING_FIXED) {
            alpha = model->aw_alpha;
        } else {
            /* Variable-dt: reuse step alpha if already computed during update,
             * or compute on demand when the update was unsaturated. */
            alpha = (controller->last_step_aw_alpha > 0.0f)
                        ? controller->last_step_aw_alpha
                        : pidr_aw_step_alpha(model, controller->last_step_dt_s,
                                             true);
            if (!isfinite(alpha)) {
                return PIDR_ERR_NUMERIC;
            }
        }
        correction = alpha * residual;
        if (!isfinite(correction)) {
            return PIDR_ERR_NUMERIC;
        }
    }

    /* Fast-path: zero correction (residual == 0, Tt == 0, invalid dt, zero
     * weights, or rounded to zero). Valid call still consumes sample slot. */
    if (correction == 0.0f) {
        controller->tracking_applied = true;
        controller->diagnostics.external_tracking_applied = true;
        controller->diagnostics.external_tracking_residual = residual;
        return PIDR_OK;
    }

    /* Transactional candidate evaluation before any state commit. */
    float next_integral = controller->integral_state;
    const pidr_err_t i_err = pidr_aw_apply_integral(
        model, controller->integral_state, correction, &next_integral);
    if (i_err != PIDR_OK) {
        return i_err;
    }

    if (n > 0U) {
        pidr_workspace_t *ws = controller->workspace;
        memcpy(ws->candidate_states, controller->states,
               n * sizeof(pidr_resonator_state_t));
        const pidr_err_t r_err =
            pidr_aw_apply_resonators(model, ws, correction);
        if (r_err != PIDR_OK) {
            return r_err;
        }
        memcpy(controller->states, ws->candidate_states,
               n * sizeof(pidr_resonator_state_t));
    }

    /* Commit scalar state and tracking diagnostics (preserving pre-AW terms
     * in diagnostics per ADR-016). */
    controller->integral_state = next_integral;
    if (model->timing_mode == PIDR_TIMING_VARIABLE) {
        controller->last_step_aw_alpha = alpha;
    }
    controller->tracking_applied = true;
    controller->diagnostics.external_tracking_applied = true;
    controller->diagnostics.external_tracking_residual = residual;
    return PIDR_OK;
}

pidr_err_t pidr_apply_tracking(pidr_controller_t *controller,
                               float actual_output) {
    return apply_tracking_common(controller, false, 0U, actual_output);
}

pidr_err_t pidr_apply_tracking_for_sample(pidr_controller_t *controller,
                                          uint32_t sample_id,
                                          float actual_output) {
    return apply_tracking_common(controller, true, sample_id, actual_output);
}
