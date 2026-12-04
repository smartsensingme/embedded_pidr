#include "pidr_internal.h"

#include <math.h>

pidr_err_t pidr_pid_eval_fixed(const pidr_model_t *model,
                               const pidr_controller_t *controller,
                               float reference,
                               float measurement,
                               pidr_pid_step_t *step) {
    const float error = reference - measurement;
    if (!isfinite(error)) {
        return PIDR_ERR_NUMERIC;
    }

    step->error = error;
    step->u_p = 0.0f;
    step->u_i = 0.0f;
    step->u_d = 0.0f;
    step->candidate_integral = controller->integral_state;
    step->candidate_filtered_derivative = controller->filtered_derivative;
    step->previous_error = error;
    step->previous_measurement = measurement;
    step->step_dt_s = model->dt_s;
    step->previous_input_valid = true;
    step->dt_valid = true;

    switch (model->exec_path) {
    case PIDR_PATH_NONE:
        return PIDR_OK;

    case PIDR_PATH_P:
        step->u_p = model->kp * error;
        return isfinite(step->u_p) ? PIDR_OK : PIDR_ERR_NUMERIC;

    case PIDR_PATH_PI:
        if (model->kp != 0.0f) {
            step->u_p = model->kp * error;
        }
        step->candidate_integral =
            controller->integral_state + (model->ki_dt * error);
        step->u_i = step->candidate_integral;
        return (isfinite(step->u_p) && isfinite(step->candidate_integral))
                   ? PIDR_OK
                   : PIDR_ERR_NUMERIC;

    case PIDR_PATH_PID:
    case PIDR_PATH_PR_NO_PHASE:
    case PIDR_PATH_PR_PHASE:
    case PIDR_PATH_PIDR_NO_PHASE:
    case PIDR_PATH_PIDR_PHASE:
    default:
        if (model->kp != 0.0f) {
            step->u_p = model->kp * error;
        }
        if (model->has_integral) {
            step->candidate_integral =
                controller->integral_state + (model->ki_dt * error);
            step->u_i = step->candidate_integral;
        }
        if (model->has_derivative) {
            if (controller->previous_input_valid) {
                const float delta =
                    (model->derivative_source == PIDR_DERIVATIVE_ON_MEASUREMENT)
                        ? (measurement - controller->previous_measurement)
                        : (error - controller->previous_error);
                const float raw_d = delta * model->sample_rate_hz;
                step->candidate_filtered_derivative =
                    controller->filtered_derivative +
                    model->derivative_alpha *
                        (raw_d - controller->filtered_derivative);
            }
            step->u_d = model->kd_signed * step->candidate_filtered_derivative;
        }
        return (isfinite(step->u_p) &&
                isfinite(step->candidate_integral) &&
                isfinite(step->candidate_filtered_derivative) &&
                isfinite(step->u_d))
                   ? PIDR_OK
                   : PIDR_ERR_NUMERIC;
    }
}

pidr_err_t pidr_pid_eval_variable_dt(const pidr_model_t *model,
                                     const pidr_controller_t *controller,
                                     float reference,
                                     float measurement,
                                     float dt_s,
                                     pidr_pid_step_t *step) {
    const float error = reference - measurement;
    if (!isfinite(error)) {
        return PIDR_ERR_NUMERIC;
    }

    const bool valid_dt =
        (dt_s > 0.0f) &&
        (model->maximum_dt_s == 0.0f || dt_s < model->maximum_dt_s);

    step->error = error;
    step->u_p = (model->kp != 0.0f) ? (model->kp * error) : 0.0f;
    step->u_i = 0.0f;
    step->u_d = 0.0f;
    step->candidate_integral = controller->integral_state;
    step->candidate_filtered_derivative = controller->filtered_derivative;
    step->previous_error = error;
    step->previous_measurement = measurement;
    step->step_dt_s = valid_dt ? dt_s : 0.0f;
    step->previous_input_valid = true;
    step->dt_valid = valid_dt;

    if (model->has_derivative) {
        if (valid_dt && controller->previous_input_valid) {
            const float delta =
                (model->derivative_source == PIDR_DERIVATIVE_ON_MEASUREMENT)
                    ? (measurement - controller->previous_measurement)
                    : (error - controller->previous_error);
            const float raw_d = delta / dt_s;
            const float alpha_d =
                (model->derivative_filter_tau_s > 0.0f)
                    ? (dt_s / (model->derivative_filter_tau_s + dt_s))
                    : 1.0f;
            step->candidate_filtered_derivative =
                controller->filtered_derivative +
                alpha_d * (raw_d - controller->filtered_derivative);
        }
        step->u_d = model->kd_signed * step->candidate_filtered_derivative;
    }

    if (model->has_integral) {
        if (valid_dt) {
            step->candidate_integral =
                controller->integral_state + (model->ki * error * dt_s);
        }
        step->u_i = step->candidate_integral;
    }

    return (isfinite(step->u_p) &&
            isfinite(step->candidate_integral) &&
            isfinite(step->candidate_filtered_derivative) &&
            isfinite(step->u_d))
               ? PIDR_OK
               : PIDR_ERR_NUMERIC;
}

void pidr_pid_commit(pidr_controller_t *controller,
                     const pidr_pid_step_t *step,
                     float final_integral,
                     float resonant_total,
                     float requested,
                     float applied,
                     float sat_error,
                     float aw_correction,
                     float step_aw_alpha) {
    const uint32_t next_id = pidr_next_sample_id(controller->sample_id);

    controller->integral_state = final_integral;
    controller->filtered_derivative = step->candidate_filtered_derivative;
    controller->previous_error = step->previous_error;
    controller->previous_measurement = step->previous_measurement;
    controller->last_step_dt_s = step->step_dt_s;
    controller->last_step_aw_alpha = step_aw_alpha;
    controller->previous_input_valid = step->previous_input_valid;
    controller->sample_id = next_id;
    controller->has_valid_sample = true;
    controller->tracking_applied = false;

    controller->diagnostics.error = step->error;
    controller->diagnostics.proportional = step->u_p;
    controller->diagnostics.integral = step->u_i;
    controller->diagnostics.derivative = step->u_d;
    controller->diagnostics.resonant_total = resonant_total;
    controller->diagnostics.unsaturated_output = requested;
    controller->diagnostics.output = applied;
    controller->diagnostics.saturation_error = sat_error;
    controller->diagnostics.aw_correction = aw_correction;
    controller->diagnostics.external_tracking_residual = 0.0f;
    controller->diagnostics.sample_id = next_id;
    controller->diagnostics.saturated = (applied != requested);
    controller->diagnostics.last_dt_valid = step->dt_valid;
    controller->diagnostics.external_tracking_applied = false;
}
