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

#endif /* PIDR_INTERNAL_H_ */
