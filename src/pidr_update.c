#include "pidr_internal.h"

#include <math.h>

static pidr_err_t finish_pid_only_step(pidr_controller_t *controller,
                                       const pidr_model_t *model,
                                       const pidr_pid_step_t *step,
                                       float *output) {
    /* Global sum order for PID-only: (u_p + u_i) + u_d. */
    const float requested = (step->u_p + step->u_i) + step->u_d;
    if (!isfinite(requested)) {
        return PIDR_ERR_NUMERIC;
    }

    const float applied =
        pidr_clampf(requested, model->output_min, model->output_max);
    const float sat_error = applied - requested;
    if (!isfinite(sat_error)) {
        return PIDR_ERR_NUMERIC;
    }

    /* Phase 6 integration point: centralized post-sample anti-windup will
     * adjust final_integral before commit when sat_error != 0 and aw_enabled. */
    const float final_integral = step->candidate_integral;

    pidr_pid_commit(controller, step, final_integral, 0.0f,
                    requested, applied, sat_error, 0.0f, 0.0f);
    *output = applied;
    return PIDR_OK;
}

static pidr_err_t update_pr_only_path(pidr_controller_t *controller,
                                      const pidr_model_t *model,
                                      float reference,
                                      float measurement,
                                      float *output) {
    /* Specialized R / PR path: skips integral and derivative completely. */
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

    /* Global sum order for PR: u_p + sum(u_{R,j}). */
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

    /* Phase 6 integration point: centralized post-sample anti-windup will
     * adjust workspace->candidate_states before commit when sat_error != 0. */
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

    pidr_resonator_commit(controller, controller->workspace);
    pidr_pid_commit(controller, &step, 0.0f, resonant_total,
                    requested, applied, sat_error, 0.0f, 0.0f);
    *output = applied;
    return PIDR_OK;
}

static pidr_err_t update_unified_pidr_path(pidr_controller_t *controller,
                                           const pidr_model_t *model,
                                           float reference,
                                           float measurement,
                                           float *output) {
    /* Unified PIDR path (IR, DR, PIR, PDR, IDR, PIDR):
     * 1. Evaluate PID candidate states using untouched shared history.
     * 2. Evaluate resonator candidate states using the SAME shared error and
     *    the SAME untouched controller->previous_error.
     * 3. Sum globally, saturate once, compute residual, validate all scalars.
     * 4. Commit both PID and resonator states atomically. */
    pidr_pid_step_t step;
    const pidr_err_t pid_err =
        pidr_pid_eval_fixed(model, controller, reference, measurement, &step);
    if (pid_err != PIDR_OK) {
        return pid_err;
    }

    float resonant_total = 0.0f;
    const pidr_err_t res_err = pidr_resonator_eval(
        model, controller, controller->workspace, step.error, &resonant_total);
    if (res_err != PIDR_OK) {
        return res_err;
    }

    /* Explicit global sum order: ((u_p + u_i) + u_d) + sum(u_{R,j}). */
    const float requested = ((step.u_p + step.u_i) + step.u_d) + resonant_total;
    if (!isfinite(requested)) {
        return PIDR_ERR_NUMERIC;
    }

    const float applied =
        pidr_clampf(requested, model->output_min, model->output_max);
    const float sat_error = applied - requested;
    if (!isfinite(sat_error)) {
        return PIDR_ERR_NUMERIC;
    }

    /* Phase 6 integration point: centralized post-sample anti-windup will
     * distribute aw_alpha * sat_error to final_integral and
     * workspace->candidate_states before the atomic commit below. */
    const float final_integral = step.candidate_integral;

    pidr_resonator_commit(controller, controller->workspace);
    pidr_pid_commit(controller, &step, final_integral, resonant_total,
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

    /* Specialized fast path for pure P/I/D/PI/PD/ID/PID (N == 0):
     * never touches resonator pointers, buffers, workspace, or loops. */
    if (model->resonator_count == 0U) {
        pidr_pid_step_t step;
        const pidr_err_t err = pidr_pid_eval_fixed(
            model, controller, reference, measurement, &step);
        if (err != PIDR_OK) {
            return err;
        }
        return finish_pid_only_step(controller, model, &step, output);
    }

    /* Specialized path for pure R / PR (no integral or derivative actions). */
    if (!model->has_integral && !model->has_derivative) {
        return update_pr_only_path(controller, model, reference, measurement,
                                   output);
    }

    /* Unified PIDR path (IR, DR, PIR, PDR, IDR, PIDR). */
    return update_unified_pidr_path(controller, model, reference, measurement,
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
