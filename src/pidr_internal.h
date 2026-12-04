#ifndef PIDR_INTERNAL_H_
#define PIDR_INTERNAL_H_

/**
 * @file pidr_internal.h
 * @brief Internal contracts and portable C99 helpers for embedded_pidr.
 *
 * Pure ISO C99. Zero framework dependencies, zero compiler attributes.
 */

#include "embedded_pidr.h"

#include <math.h>
#include <stdint.h>

/** @brief Candidate PID evaluation results prior to global saturation and commit. */
typedef struct {
    float error;
    float u_p;
    float u_i;
    float u_d;
    float candidate_integral;
    float candidate_filtered_derivative;
    float previous_error;
    float previous_measurement;
    float step_dt_s;
    bool previous_input_valid;
    bool dt_valid;
} pidr_pid_step_t;

/** @brief Clamp scalar to [lo, hi] without branching on NaN silently. */
static inline float pidr_clampf(float value, float lo, float hi) {
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

/**
 * @brief Advance monotonic 32-bit sample counter, skipping 0 on wrap-around
 * so that 0 is reserved exclusively for "no valid sample yet".
 */
static inline uint32_t pidr_next_sample_id(uint32_t current) {
    const uint32_t next = current + 1U;
    return (next == 0U) ? 1U : next;
}

/**
 * @brief Check whether count * elem_size would overflow size_t.
 */
static inline bool pidr_mul_overflow_size(size_t count, size_t elem_size) {
    return elem_size != 0U && count > (SIZE_MAX / elem_size);
}

/**
 * @brief Portable C99 base-pointer equality check (avoids UB from relational
 * comparisons between pointers to distinct objects).
 */
static inline bool pidr_ptrs_same(const void *a, const void *b) {
    return a != NULL && a == b;
}

/**
 * @brief Validate a single resonator configuration entry (excluding Nyquist).
 */
static inline bool pidr_resonator_config_valid(const pidr_resonator_config_t *r) {
    return r != NULL &&
           isfinite(r->frequency_hz) && r->frequency_hz > 0.0f &&
           isfinite(r->kr) && r->kr >= 0.0f &&
           isfinite(r->damping_hz) && r->damping_hz > 0.0f &&
           isfinite(r->phase_lead_rad) &&
           isfinite(r->aw_weight) && r->aw_weight >= 0.0f;
}

/**
 * @brief Validate workspace compatibility for a given model and controller.
 */
pidr_err_t pidr_validate_workspace_for_controller(
    const pidr_model_t *model,
    const pidr_resonator_state_t *inst_states,
    const float *inst_diag_outputs,
    const pidr_workspace_t *workspace);

/* --- PID Core Internal Contracts (src/pidr_pid_core.c) --- */

pidr_err_t pidr_pid_eval_fixed(const pidr_model_t *model,
                               const pidr_controller_t *controller,
                               float reference,
                               float measurement,
                               pidr_pid_step_t *step);

pidr_err_t pidr_pid_eval_variable_dt(const pidr_model_t *model,
                                     const pidr_controller_t *controller,
                                     float reference,
                                     float measurement,
                                     float dt_s,
                                     pidr_pid_step_t *step);

void pidr_pid_commit(pidr_controller_t *controller,
                     const pidr_pid_step_t *step,
                     float final_integral,
                     float resonant_total,
                     float requested,
                     float applied,
                     float sat_error,
                     float aw_correction,
                     float step_aw_alpha);

/* --- Resonator Core Internal Contracts (src/pidr_resonator_core.c) --- */

pidr_err_t pidr_resonator_eval(const pidr_model_t *model,
                               const pidr_controller_t *controller,
                               pidr_workspace_t *workspace,
                               float error,
                               float *out_resonant_total);

void pidr_resonator_commit(pidr_controller_t *controller,
                           const pidr_workspace_t *workspace);

/* --- Centralized Anti-Windup Internal Contracts (src/pidr_anti_windup.c) --- */

float pidr_aw_step_alpha(const pidr_model_t *model,
                         float dt_s,
                         bool dt_valid);

pidr_err_t pidr_aw_apply_integral(const pidr_model_t *model,
                                  float candidate_integral,
                                  float correction,
                                  float *out_integral);

pidr_err_t pidr_aw_apply_resonators(const pidr_model_t *model,
                                    pidr_workspace_t *workspace,
                                    float correction);

#endif /* PIDR_INTERNAL_H_ */
