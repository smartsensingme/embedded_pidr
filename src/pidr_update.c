#include "pidr_internal.h"

#include <math.h>

static pidr_err_t finish_pid_only_step(pidr_controller_t *controller,
                                       const pidr_model_t *model,
                                       pidr_pid_step_t *step,
                                       float *output) {
    /* Global sum order for PID-only: (u_p + u_i) + u_d. */
    float requested = (step->u_p + step->u_i) + step->u_d;
    if (!isfinite(requested)) {
        return PIDR_ERR_NUMERIC;
    }

    float applied =
        pidr_clampf(requested, model->output_min, model->output_max);
    float sat_error = applied - requested;
    if (!isfinite(sat_error)) {
        return PIDR_ERR_NUMERIC;
    }

    float final_integral = step->candidate_integral;
    float correction = 0.0f;
    float step_alpha = (model->timing_mode == PIDR_TIMING_FIXED &&
                        model->aw_enabled && step->dt_valid)
                           ? model->aw_alpha
                           : 0.0f;

    /* Fast-path: skip all AW math when unsaturated, AW disabled, or invalid dt. */
    if (sat_error != 0.0f && model->aw_enabled && step->dt_valid) {
        step_alpha = pidr_aw_step_alpha(model, step->step_dt_s, step->dt_valid);
        if (!isfinite(step_alpha)) {
            return PIDR_ERR_NUMERIC;
        }

        if (model->anti_windup_mode == PIDR_AW_EULER_LEGACY) {
            /* ADR-014: exact esp_pid (6f0e509) legacy Euler + same-sample recomposition. */
            correction =
                (model->timing_mode == PIDR_TIMING_FIXED)
                    ? (sat_error * step_alpha)
                    : ((sat_error * step->step_dt_s) /
                       model->anti_windup_tracking_time_s);
            if (!isfinite(correction)) {
                return PIDR_ERR_NUMERIC;
            }
            if (correction != 0.0f && model->aw_weight_i != 0.0f) {
                final_integral =
                    (model->aw_weight_i == 1.0f)
                        ? (step->candidate_integral + correction)
                        : fmaf(model->aw_weight_i, correction,
                               step->candidate_integral);
                if (!isfinite(final_integral)) {
                    return PIDR_ERR_NUMERIC;
                }
            }
            requested = (step->u_p + final_integral) + step->u_d;
            if (!isfinite(requested)) {
                return PIDR_ERR_NUMERIC;
            }
            applied =
                pidr_clampf(requested, model->output_min, model->output_max);
            sat_error = applied - requested;
            if (!isfinite(sat_error)) {
                return PIDR_ERR_NUMERIC;
            }
            step->u_i = final_integral;
        } else {
            /* Default ADR-002 exponential post-sample back-calculation (no output recomposition). */
            correction = step_alpha * sat_error;
            if (!isfinite(correction)) {
                return PIDR_ERR_NUMERIC;
            }
            if (correction != 0.0f) {
                const pidr_err_t aw_err = pidr_aw_apply_integral(
                    model, step->candidate_integral, correction, &final_integral);
                if (aw_err != PIDR_OK) {
                    return aw_err;
                }
            }
        }
    }

    pidr_pid_commit(controller, step, final_integral, 0.0f,
                    requested, applied, sat_error, correction, step_alpha);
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
    const float correction = model->aw_alpha * sat_error;
    if (!isfinite(sat_error) || !isfinite(correction)) {
        return PIDR_ERR_NUMERIC;
    }

    /* Mandatory fast-path: skip resonator AW loop completely when correction == 0.0f. */
    if (correction != 0.0f) {
        const pidr_err_t aw_err =
            pidr_aw_apply_resonators(model, controller->workspace, correction);
        if (aw_err != PIDR_OK) {
            return aw_err;
        }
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

    pidr_resonator_commit(controller, controller->workspace);
    pidr_pid_commit(controller, &step, 0.0f, resonant_total,
                    requested, applied, sat_error, correction, model->aw_alpha);
    *output = applied;
    return PIDR_OK;
}

static pidr_err_t update_unified_pidr_path(pidr_controller_t *controller,
                                           const pidr_model_t *model,
                                           float reference,
                                           float measurement,
                                           float *output) {
    /* Unified PIDR path (IR, DR, PIR, PDR, IDR, PIDR). */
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
    const float correction = model->aw_alpha * sat_error;
    if (!isfinite(sat_error) || !isfinite(correction)) {
        return PIDR_ERR_NUMERIC;
    }

    float final_integral = step.candidate_integral;
    /* Mandatory fast-path: skip integral and resonator AW when correction == 0.0f. */
    if (correction != 0.0f) {
        const pidr_err_t aw_i_err = pidr_aw_apply_integral(
            model, step.candidate_integral, correction, &final_integral);
        if (aw_i_err != PIDR_OK) {
            return aw_i_err;
        }
        const pidr_err_t aw_r_err =
            pidr_aw_apply_resonators(model, controller->workspace, correction);
        if (aw_r_err != PIDR_OK) {
            return aw_r_err;
        }
    }

    pidr_resonator_commit(controller, controller->workspace);
    pidr_pid_commit(controller, &step, final_integral, resonant_total,
                    requested, applied, sat_error, correction, model->aw_alpha);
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

    /* Specialized fast path for pure P/I/D/PI/PD/ID/PID (N == 0). */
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

/* External tracking application belongs to Phase 6C (ADR-008/015). */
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
