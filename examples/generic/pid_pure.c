/*
 * Copyright (c) 2026 Smart Sensing
 * SPDX-License-Identifier: MIT
 *
 * Pure PID example (N == 0): requires no resonator buffers or workspace.
 */

#include <stdio.h>
#include <stdlib.h>

#include "embedded_pidr.h"

int main(void)
{
    pidr_config_t cfg = {
        .sample_rate_hz = 10000.0f,
        .kp = 1.5f,
        .ki = 40.0f,
        .kd = 0.0005f,
        .derivative_filter_tau_s = 0.002f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .maximum_dt_s = 0.0f,
        .aw_weight_i = 0.0f,
        .resonators = NULL,
        .resonator_count = 0U,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    pidr_err_t err = pidr_prepare(&model, &cfg, NULL);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_prepare failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    pidr_controller_t ctrl;
    err = pidr_init(&ctrl, &model, NULL, NULL);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_init failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    float measurement = 0.0f;
    const float reference = 1.0f;
    for (int k = 0; k < 5; ++k) {
        float output = 0.0f;
        err = pidr_update(&ctrl, reference, measurement, &output);
        if (err != PIDR_OK) {
            fprintf(stderr, "pidr_update failed at k=%d: %d\n", k, (int)err);
            return EXIT_FAILURE;
        }
        /* Simple first-order illustrative plant step */
        measurement += 0.02f * (output - measurement);
        printf("k=%d u=%.6f y=%.6f\n", k, (double)output, (double)measurement);
    }

    pidr_diagnostics_t diag;
    err = pidr_get_diagnostics(&ctrl, &diag, NULL, 0U);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_get_diagnostics failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }
    printf("sample_id=%u saturated=%d\n", (unsigned)diag.sample_id, (int)diag.saturated);
    return EXIT_SUCCESS;
}
