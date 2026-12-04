#include "pidr_internal.h"

#include <math.h>
#include <string.h>

pidr_err_t pidr_resonator_eval(const pidr_model_t *model,
                               const pidr_controller_t *controller,
                               pidr_workspace_t *workspace,
                               float error,
                               float *out_resonant_total) {
    const size_t count = model->resonator_count;
    if (count == 0U) {
        *out_resonant_total = 0.0f;
        return PIDR_OK;
    }

    if (workspace == NULL || workspace->candidate_states == NULL ||
        workspace->capacity < count) {
        return PIDR_ERR_INVALID_STATE;
    }
    const bool store_outputs = (controller->diag_resonator_outputs != NULL);
    if (store_outputs && workspace->candidate_outputs == NULL) {
        return PIDR_ERR_INVALID_STATE;
    }

    /* Exact trapezoidal input sum from esp_pr (9203077): e[k] + e[k-1].
     * On first sample and after reset, previous_error == 0.0f (zero extra delay). */
    const float input = error + controller->previous_error;
    if (!isfinite(input)) {
        return PIDR_ERR_NUMERIC;
    }

    const pidr_resonator_coeff_t *coeffs = model->coeffs;
    const pidr_resonator_state_t *states = controller->states;
    pidr_resonator_state_t *cand_states = workspace->candidate_states;
    float *cand_outputs = workspace->candidate_outputs;
    float total = 0.0f;

    /* Branch on phase_compensated and optional diagnostics OUTSIDE the loop. */
    if (!model->phase_compensated) {
        if (!store_outputs) {
            for (size_t i = 0U; i < count; ++i) {
                const pidr_resonator_coeff_t *c = &coeffs[i];
                const float p_prev = states[i].p;
                const float q_prev = states[i].q;
                const float dp =
                    fmaf(c->k1, p_prev, fmaf(c->k2, q_prev, c->ke * input));
                const float p_new = p_prev + dp;
                const float q_new = fmaf(c->g, p_new + p_prev, q_prev);
                cand_states[i].p = p_new;
                cand_states[i].q = q_new;
                total += p_new;
                if (!isfinite(p_new) || !isfinite(q_new)) {
                    return PIDR_ERR_NUMERIC;
                }
            }
        } else {
            for (size_t i = 0U; i < count; ++i) {
                const pidr_resonator_coeff_t *c = &coeffs[i];
                const float p_prev = states[i].p;
                const float q_prev = states[i].q;
                const float dp =
                    fmaf(c->k1, p_prev, fmaf(c->k2, q_prev, c->ke * input));
                const float p_new = p_prev + dp;
                const float q_new = fmaf(c->g, p_new + p_prev, q_prev);
                cand_states[i].p = p_new;
                cand_states[i].q = q_new;
                cand_outputs[i] = p_new;
                total += p_new;
                if (!isfinite(p_new) || !isfinite(q_new)) {
                    return PIDR_ERR_NUMERIC;
                }
            }
        }
    } else {
        if (!store_outputs) {
            for (size_t i = 0U; i < count; ++i) {
                const pidr_resonator_coeff_t *c = &coeffs[i];
                const float p_prev = states[i].p;
                const float q_prev = states[i].q;
                const float dp =
                    fmaf(c->k1, p_prev, fmaf(c->k2, q_prev, c->ke * input));
                const float p_new = p_prev + dp;
                const float q_new = fmaf(c->g, p_new + p_prev, q_prev);
                const float contrib = fmaf(c->cp, p_new, c->cq * q_new);
                cand_states[i].p = p_new;
                cand_states[i].q = q_new;
                total += contrib;
                if (!isfinite(p_new) || !isfinite(q_new) || !isfinite(contrib)) {
                    return PIDR_ERR_NUMERIC;
                }
            }
        } else {
            for (size_t i = 0U; i < count; ++i) {
                const pidr_resonator_coeff_t *c = &coeffs[i];
                const float p_prev = states[i].p;
                const float q_prev = states[i].q;
                const float dp =
                    fmaf(c->k1, p_prev, fmaf(c->k2, q_prev, c->ke * input));
                const float p_new = p_prev + dp;
                const float q_new = fmaf(c->g, p_new + p_prev, q_prev);
                const float contrib = fmaf(c->cp, p_new, c->cq * q_new);
                cand_states[i].p = p_new;
                cand_states[i].q = q_new;
                cand_outputs[i] = contrib;
                total += contrib;
                if (!isfinite(p_new) || !isfinite(q_new) || !isfinite(contrib)) {
                    return PIDR_ERR_NUMERIC;
                }
            }
        }
    }

    if (!isfinite(total)) {
        return PIDR_ERR_NUMERIC;
    }
    *out_resonant_total = total;
    return PIDR_OK;
}

void pidr_resonator_commit(pidr_controller_t *controller,
                           const pidr_workspace_t *workspace) {
    const size_t count = controller->model->resonator_count;
    if (count == 0U) {
        return;
    }
    memcpy(controller->states, workspace->candidate_states,
           count * sizeof(pidr_resonator_state_t));
    if (controller->diag_resonator_outputs != NULL) {
        memcpy(controller->diag_resonator_outputs, workspace->candidate_outputs,
               count * sizeof(float));
    }
}
