#include "pidr_internal.h"

#include <math.h>

static pidr_err_t finish_pid_only_step(pidr_controller_t *controller,
                                       const pidr_model_t *model,
                                       const pidr_pid_step_t *step,
                                       float *output) {
    const float requested = step->u_p + step->u_i + step->u_d;
    if (!isfinite(requested)) {
        return PIDR_ERR_NUMERIC;
    }

    const float applied =
        pidr_clampf(requested, model->output_min, model->output_max);
    const float sat_error = applied - requested;
    if (!isfinite(sat_error)) {
        return PIDR_ERR_NUMERIC;
    }

    /* Phase 3 provisional coordination: global saturation is active, while
     * centralized post-sample anti-windup correction belongs to Phase 6. */
    pidr_pid_commit(controller, step, step->candidate_integral, 0.0f,
                    requested, applied, sat_error, 0.0f, 0.0f);
    *output = applied;
    return PIDR_OK;
}

pidr_err_t pidr_update(pidr_controller_t *controller,
                       float reference,
                       float measurement,
                       float *output) {
    if (controller == NULL || !controller->initialized ||
        controller->model == NULL || !controller->model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }
    if (output == NULL || !isfinite(reference) || !isfinite(measurement)) {
        return PIDR_ERR_INVALID_ARG;
    }

    const pidr_model_t *model = controller->model;
    if (model->resonator_count > 0U) {
        /* Resonator execution and PIDR unification belong to Phases 4–5. */
        return PIDR_ERR_UNSUPPORTED;
    }
    if (model->timing_mode != PIDR_TIMING_FIXED) {
        return PIDR_ERR_INVALID_STATE;
    }

    pidr_pid_step_t step;
    const pidr_err_t err =
        pidr_pid_eval_fixed(model, controller, reference, measurement, &step);
    if (err != PIDR_OK) {
        return err;
    }
    return finish_pid_only_step(controller, model, &step, output);
}

pidr_err_t pidr_update_variable_dt(pidr_controller_t *controller,
                                   float reference,
                                   float measurement,
                                   float dt_s,
                                   float *output) {
    if (controller == NULL || !controller->initialized ||
        controller->model == NULL || !controller->model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }
    if (output == NULL || !isfinite(reference) || !isfinite(measurement) ||
        !isfinite(dt_s)) {
        return PIDR_ERR_INVALID_ARG;
    }

    const pidr_model_t *model = controller->model;
    if (model->resonator_count > 0U) {
        return PIDR_ERR_UNSUPPORTED;
    }
    if (model->timing_mode != PIDR_TIMING_VARIABLE) {
        return PIDR_ERR_INVALID_STATE;
    }

    pidr_pid_step_t step;
    const pidr_err_t err = pidr_pid_eval_variable_dt(
        model, controller, reference, measurement, dt_s, &step);
    if (err != PIDR_OK) {
        return err;
    }
    return finish_pid_only_step(controller, model, &step, output);
}

/* External tracking application belongs to Phase 6 (ADR-008 contracts ready). */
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
