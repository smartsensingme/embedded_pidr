#include "pidr_internal.h"

#include <string.h>

pidr_err_t pidr_get_diagnostics(const pidr_controller_t *controller,
                                pidr_diagnostics_t *diagnostics,
                                float *resonator_outputs,
                                size_t resonator_capacity) {
    if (controller == NULL || !controller->initialized ||
        controller->model == NULL || !controller->model->prepared) {
        return PIDR_ERR_INVALID_STATE;
    }
    if (diagnostics == NULL) {
        return PIDR_ERR_INVALID_ARG;
    }

    const size_t n = controller->model->resonator_count;
    if (resonator_outputs != NULL) {
        if (pidr_mul_overflow_size(resonator_capacity, sizeof(float))) {
            return PIDR_ERR_INVALID_ARG;
        }
        if (n > 0U) {
            if (controller->diag_resonator_outputs == NULL) {
                return PIDR_ERR_UNSUPPORTED;
            }
            if (resonator_capacity < n) {
                return PIDR_ERR_INSUFFICIENT_CAPACITY;
            }
            if (pidr_ptrs_same(resonator_outputs,
                               controller->diag_resonator_outputs)) {
                return PIDR_ERR_INVALID_ARG;
            }
        }
    } else if (resonator_capacity != 0U) {
        return PIDR_ERR_INVALID_ARG;
    }

    *diagnostics = controller->diagnostics;
    if (resonator_outputs != NULL && n > 0U) {
        memcpy(resonator_outputs, controller->diag_resonator_outputs,
               n * sizeof(float));
    }
    return PIDR_OK;
}
