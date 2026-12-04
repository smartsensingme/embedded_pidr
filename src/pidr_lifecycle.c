#include "pidr_internal.h"

#include <math.h>
#include <string.h>

pidr_err_t pidr_validate_workspace_for_controller(
    const pidr_model_t *model,
    const pidr_resonator_state_t *inst_states,
    const float *inst_diag_outputs,
    const pidr_workspace_t *workspace) {
    if (model == NULL || !model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }

    const size_t n = model->resonator_count;
    if (n == 0U) {
        if (workspace == NULL) {
            return PIDR_OK;
        }
        if (workspace->capacity > 0U &&
            (pidr_mul_overflow_size(workspace->capacity,
                                    sizeof(pidr_resonator_state_t)) ||
             pidr_mul_overflow_size(workspace->capacity, sizeof(float)))) {
            return PIDR_ERR_INVALID_ARG;
        }
        return PIDR_OK;
    }

    if (workspace == NULL || workspace->candidate_states == NULL) {
        return PIDR_ERR_INVALID_ARG;
    }
    if (pidr_mul_overflow_size(workspace->capacity,
                               sizeof(pidr_resonator_state_t)) ||
        pidr_mul_overflow_size(workspace->capacity, sizeof(float))) {
        return PIDR_ERR_INVALID_ARG;
    }
    if (workspace->capacity < n) {
        return PIDR_ERR_INSUFFICIENT_CAPACITY;
    }
    if (inst_diag_outputs != NULL && workspace->candidate_outputs == NULL) {
        return PIDR_ERR_INVALID_ARG;
    }

    if (pidr_ptrs_same(workspace->candidate_states, inst_states) ||
        pidr_ptrs_same(workspace->candidate_states, model->coeffs) ||
        pidr_ptrs_same(workspace->candidate_outputs, inst_diag_outputs) ||
        pidr_ptrs_same(workspace->candidate_outputs, workspace->candidate_states)) {
        return PIDR_ERR_INVALID_ARG;
    }

    return PIDR_OK;
}

pidr_err_t pidr_validate_model(const pidr_model_t *model) {
    if (model == NULL || !model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }
    if (model->resonator_count > 0U) {
        if (model->coeffs == NULL ||
            model->coeffs_capacity < model->resonator_count ||
            pidr_mul_overflow_size(model->coeffs_capacity,
                                   sizeof(pidr_resonator_coeff_t))) {
            return PIDR_ERR_INVALID_STATE;
        }
    }
    if (!isfinite(model->output_min) || !isfinite(model->output_max) ||
        model->output_min >= model->output_max) {
        return PIDR_ERR_INVALID_STATE;
    }
    return PIDR_OK;
}

pidr_err_t pidr_invalidate_model(pidr_model_t *model) {
    if (model == NULL) {
        return PIDR_ERR_INVALID_ARG;
    }
    memset(model, 0, sizeof(*model));
    return PIDR_OK;
}

pidr_err_t pidr_init(pidr_controller_t *controller,
                     const pidr_model_t *model,
                     const pidr_instance_storage_t *storage,
                     pidr_workspace_t *workspace) {
    if (controller == NULL || model == NULL || pidr_ptrs_same(controller, model)) {
        return PIDR_ERR_INVALID_ARG;
    }
    const pidr_err_t model_err = pidr_validate_model(model);
    if (model_err != PIDR_OK) {
        return model_err;
    }

    const size_t n = model->resonator_count;
    pidr_resonator_state_t *states_buf = NULL;
    float *diag_buf = NULL;
    size_t state_cap = 0U;
    size_t diag_cap = 0U;

    if (n > 0U) {
        if (storage == NULL || storage->states == NULL) {
            return PIDR_ERR_INVALID_ARG;
        }
        if (pidr_mul_overflow_size(storage->state_capacity,
                                   sizeof(pidr_resonator_state_t))) {
            return PIDR_ERR_INVALID_ARG;
        }
        if (storage->state_capacity < n) {
            return PIDR_ERR_INSUFFICIENT_CAPACITY;
        }
        if (pidr_ptrs_same(storage->states, model->coeffs) ||
            pidr_ptrs_same(storage->states, controller)) {
            return PIDR_ERR_INVALID_ARG;
        }
        states_buf = storage->states;
        state_cap = storage->state_capacity;

        if (storage->diag_resonator_outputs != NULL) {
            if (pidr_mul_overflow_size(storage->diag_capacity, sizeof(float))) {
                return PIDR_ERR_INVALID_ARG;
            }
            if (storage->diag_capacity < n) {
                return PIDR_ERR_INSUFFICIENT_CAPACITY;
            }
            if (pidr_ptrs_same(storage->diag_resonator_outputs, states_buf) ||
                pidr_ptrs_same(storage->diag_resonator_outputs, model->coeffs)) {
                return PIDR_ERR_INVALID_ARG;
            }
            diag_buf = storage->diag_resonator_outputs;
            diag_cap = storage->diag_capacity;
        } else if (storage->diag_capacity != 0U) {
            return PIDR_ERR_INVALID_ARG;
        }
    }

    if (workspace != NULL) {
        const pidr_err_t ws_err = pidr_validate_workspace_for_controller(
            model, states_buf, diag_buf, workspace);
        if (ws_err != PIDR_OK) {
            return ws_err;
        }
    }

    pidr_controller_t next;
    memset(&next, 0, sizeof(next));
    next.model = model;
    next.states = states_buf;
    next.diag_resonator_outputs = diag_buf;
    next.workspace = workspace;
    next.state_capacity = state_cap;
    next.diag_capacity = diag_cap;
    next.initialized = true;

    if (n > 0U) {
        memset(states_buf, 0, n * sizeof(pidr_resonator_state_t));
        if (diag_buf != NULL) {
            memset(diag_buf, 0, n * sizeof(float));
        }
    }
    *controller = next;
    return PIDR_OK;
}

pidr_err_t pidr_attach_workspace(pidr_controller_t *controller,
                                 pidr_workspace_t *workspace) {
    if (controller == NULL || !controller->initialized ||
        controller->model == NULL || !controller->model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }
    const pidr_err_t err = pidr_validate_workspace_for_controller(
        controller->model, controller->states,
        controller->diag_resonator_outputs, workspace);
    if (err != PIDR_OK) {
        return err;
    }
    controller->workspace = workspace;
    return PIDR_OK;
}

pidr_err_t pidr_reset(pidr_controller_t *controller) {
    if (controller == NULL || !controller->initialized ||
        controller->model == NULL || !controller->model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }

    controller->integral_state = 0.0f;
    controller->filtered_derivative = 0.0f;
    controller->previous_error = 0.0f;
    controller->previous_measurement = 0.0f;
    controller->last_step_dt_s = 0.0f;
    controller->last_step_aw_alpha = 0.0f;
    memset(&controller->diagnostics, 0, sizeof(controller->diagnostics));
    controller->sample_id = 0U;
    controller->previous_input_valid = false;
    controller->has_valid_sample = false;
    controller->tracking_applied = false;

    const size_t n = controller->model->resonator_count;
    if (n > 0U) {
        memset(controller->states, 0, n * sizeof(pidr_resonator_state_t));
        if (controller->diag_resonator_outputs != NULL) {
            memset(controller->diag_resonator_outputs, 0, n * sizeof(float));
        }
    }
    return PIDR_OK;
}

pidr_err_t pidr_invalidate_controller(pidr_controller_t *controller) {
    if (controller == NULL) {
        return PIDR_ERR_INVALID_ARG;
    }
    memset(controller, 0, sizeof(*controller));
    return PIDR_OK;
}

uint32_t pidr_get_sample_id(const pidr_controller_t *controller) {
    if (controller == NULL || !controller->initialized ||
        !controller->has_valid_sample) {
        return 0U;
    }
    return controller->sample_id;
}
