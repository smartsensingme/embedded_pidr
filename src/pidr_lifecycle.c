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
        /* Workspace is not required when N == 0; if supplied, must be valid. */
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

    /* Portable C99 base-pointer aliasing checks */
    if (pidr_ptrs_same(workspace->candidate_states, inst_states) ||
        pidr_ptrs_same(workspace->candidate_states, model->coeffs) ||
        pidr_ptrs_same(workspace->candidate_outputs, inst_diag_outputs) ||
        pidr_ptrs_same(workspace->candidate_outputs, workspace->candidate_states)) {
        return PIDR_ERR_INVALID_ARG;
    }

    return PIDR_OK;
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

    /* Pass 2: build candidate model metadata and commit atomically.
     * Note: Full discrete PID (Phase 3) and SOGI-Tustin (Phase 4) coefficient
     * computation will populate ki_dt, kd_inv_dt, aw_alpha, and coeffs[0..n-1]. */
    pidr_model_t next;
    memset(&next, 0, sizeof(next));
    next.coeffs = coeffs_buf;
    next.resonator_count = n;
    next.coeffs_capacity = coeffs_cap;
    next.sample_rate_hz = config->sample_rate_hz;
    next.dt_s = (config->timing_mode == PIDR_TIMING_FIXED)
                    ? (1.0f / config->sample_rate_hz)
                    : 0.0f;
    next.kp = config->kp;
    next.ki = config->ki;
    next.kd = config->kd;
    next.derivative_filter_tau_s = config->derivative_filter_tau_s;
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
        memset(coeffs_buf, 0, n * sizeof(pidr_resonator_coeff_t));
    }
    *model = next;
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

    /* Commit atomically only after every validation succeeds. */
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

uint32_t pidr_get_sample_id(const pidr_controller_t *controller) {
    if (controller == NULL || !controller->initialized ||
        !controller->has_valid_sample) {
        return 0U;
    }
    return controller->sample_id;
}

/* Phase 2 placeholders for real-time execution/tracking (implemented in Phases 3–6). */
pidr_err_t pidr_update(pidr_controller_t *controller,
                       float reference,
                       float measurement,
                       float *output) {
    (void)controller;
    (void)reference;
    (void)measurement;
    (void)output;
    return PIDR_ERR_UNSUPPORTED;
}

pidr_err_t pidr_update_variable_dt(pidr_controller_t *controller,
                                   float reference,
                                   float measurement,
                                   float dt_s,
                                   float *output) {
    (void)controller;
    (void)reference;
    (void)measurement;
    (void)dt_s;
    (void)output;
    return PIDR_ERR_UNSUPPORTED;
}

pidr_err_t pidr_apply_tracking(pidr_controller_t *controller,
                               float actual_output) {
    (void)controller;
    (void)actual_output;
    return PIDR_ERR_UNSUPPORTED;
}

pidr_err_t pidr_apply_tracking_for_sample(pidr_controller_t *controller,
                                          uint32_t sample_id,
                                          float actual_output) {
    (void)controller;
    (void)sample_id;
    (void)actual_output;
    return PIDR_ERR_UNSUPPORTED;
}
