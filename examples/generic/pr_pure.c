/*
 * Copyright (c) 2026 Smart Sensing
 * SPDX-License-Identifier: MIT
 *
 * Pure Proportional-Resonant (PR) example (N == 1, 60 Hz with phase lead).
 * Illustrative gains only; tune for the target plant and sampling rate.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "embedded_pidr.h"

#define PR_RESONATOR_COUNT 1U

PIDR_DECLARE_RESONATOR_BUFFERS(pr60, PR_RESONATOR_COUNT);

int main(void)
{
    const pidr_resonator_config_t res_cfg[PR_RESONATOR_COUNT] = {
        {
            .frequency_hz = 60.0f,
            .kr = 25.0f,
            .damping_hz = 1.5f,
            .phase_lead_rad = 0.15f,
            .aw_weight = 0.0f,
        },
    };

    const pidr_config_t cfg = {
        .sample_rate_hz = 20000.0f,
        .kp = 1.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .derivative_filter_tau_s = 0.0f,
        .output_min = -15.0f,
        .output_max = 15.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .maximum_dt_s = 0.0f,
        .aw_weight_i = 0.0f,
        .resonators = res_cfg,
        .resonator_count = PR_RESONATOR_COUNT,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    pidr_err_t err = pidr_prepare(&model, &cfg, &pr60_model_storage);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_prepare failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    pidr_controller_t ctrl;
    err = pidr_init(&ctrl, &model, &pr60_instance_storage, &pr60_workspace);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_init failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    for (int k = 0; k < 5; ++k) {
        const float t = (float)k / 20000.0f;
        const float ref = sinf(2.0f * 3.14159265f * 60.0f * t);
        float output = 0.0f;
        err = pidr_update(&ctrl, ref, 0.0f, &output);
        if (err != PIDR_OK) {
            fprintf(stderr, "pidr_update failed at k=%d: %d\n", k, (int)err);
            return EXIT_FAILURE;
        }
        printf("k=%d ref=%.6f u=%.6f\n", k, (double)ref, (double)output);
    }

    return EXIT_SUCCESS;
}
