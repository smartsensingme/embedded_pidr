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

    /* Provisional coordination: global saturation is active; centralized
     * post-sample anti-windup correction belongs to Phase 6. */
    pidr_pid_commit(controller, step, step->candidate_integral, 0.0f,
                    requested, applied, sat_error, 0.0f, 0.0f);
    *output = applied;
    return PIDR_OK;
}

static pidr_err_t update_pr_only_provisional(pidr_controller_t *controller,
                                             const pidr_model_t *model,
                                             float reference,
                                             float measurement,
                                             float *output) {
    /* Phase 4 provisional PR-only path (no I, no D, no centralized AW yet).
     * Full PIDR unification belongs to Phase 5; centralized AW to Phase 6. */
    const float error = reference - measurement;
    if (!isfinite(error)) {
        return PIDR_ERR_NUMERIC;
    }
    const float u_p = (model->kp != 0.0f) ? (model->kp * error) : 0.0f;
    if (!isfinite(u_p)) {
        return PIDR_ERR_NUMERIC;
    }

    float resonant_total = 0.0f;
    const pidr_err_t res_err = pidr_resonator_eval(
        model, controller, controller->workspace, error, &resonant_total);
    if (res_err != PIDR_OK) {
        return res_err;
    }

    const float requested = u_p + resonant_total;
    if (!isfinite(requested)) {
        return PIDR_ERR_NUMERIC;
    }
    const float applied =
        pidr_clampf(requested, model->output_min, model->output_max);
    const float sat_error = applied - requested;
    if (!isfinite(sat_error)) {
        return PIDR_ERR_NUMERIC;
    }

    const pidr_pid_step_t step = {
        .error = error,
        .u_p = u_p,
        .u_i = 0.0f,
        .u_d = 0.0f,
        .candidate_integral = 0.0f,
        .candidate_filtered_derivative = 0.0f,
        .previous_error = error,
        .previous_measurement = measurement,
        .step_dt_s = model->dt_s,
        .previous_input_valid = true,
        .dt_valid = true,
    };

    /* Commit both resonator states and scalar controller state atomically. */
    pidr_resonator_commit(controller, controller->workspace);
    pidr_pid_commit(controller, &step, 0.0f, resonant_total,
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
    if (model->timing_mode != PIDR_TIMING_FIXED) {
        return PIDR_ERR_INVALID_STATE;
    }

    if (model->resonator_count == 0U) {
        pidr_pid_step_t step;
        const pidr_err_t err = pidr_pid_eval_fixed(
            model, controller, reference, measurement, &step);
        if (err != PIDR_OK) {
            return err;
        }
        return finish_pid_only_step(controller, model, &step, output);
    }

    /* Phase 4: pure R / PR supported; full PIDR (I or D + R) belongs to Phase 5. */
    if (model->has_integral || model->has_derivative) {
        return PIDR_ERR_UNSUPPORTED;
    }
    return update_pr_only_provisional(controller, model, reference, measurement,
                                      output);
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
