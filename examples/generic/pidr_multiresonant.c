/*
 * Copyright (c) 2026 Smart Sensing
 * SPDX-License-Identifier: MIT
 *
 * Multi-resonant PIDR example: 60 Hz fundamental + 3rd, 5th, 7th harmonics
 * (60, 180, 300, 420 Hz) with phase lead, automatic anti-windup, and optional
 * external actuator tracking guarded by sample_id.
 *
 * Note: Gains below are illustrative only and are NOT a universal tuning.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "embedded_pidr.h"

#define PIDR_HARMONIC_COUNT 4U

PIDR_DECLARE_RESONATOR_BUFFERS(grid60, PIDR_HARMONIC_COUNT);

static float simulate_actuator_slew_limit(float prev_u, float cmd_u, float max_step)
{
    const float delta = cmd_u - prev_u;
    if (delta > max_step) {
        return prev_u + max_step;
    }
    if (delta < -max_step) {
        return prev_u - max_step;
    }
    return cmd_u;
}

int main(void)
{
    const unsigned orders[PIDR_HARMONIC_COUNT] = { 1U, 3U, 5U, 7U };
    const float kr[PIDR_HARMONIC_COUNT] = { 20.0f, 12.0f, 8.0f, 5.0f };
    const float damping_hz[PIDR_HARMONIC_COUNT] = { 1.5f, 2.0f, 2.5f, 3.0f };
    const float phase_lead_rad[PIDR_HARMONIC_COUNT] = { 0.05f, 0.15f, 0.25f, 0.35f };

    pidr_resonator_config_t res_cfg[PIDR_HARMONIC_COUNT];
    pidr_err_t err = pidr_make_harmonics(
        res_cfg,
        PIDR_HARMONIC_COUNT,
        60.0f,
        orders,
        kr,
        damping_hz,
        phase_lead_rad,
        NULL
    );
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_make_harmonics failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    const pidr_config_t cfg = {
        .sample_rate_hz = 20000.0f,
        .kp = 1.25f,
        .ki = 30.0f,
        .kd = 0.0002f,
        .derivative_filter_tau_s = 0.001f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .maximum_dt_s = 0.0f,
        .aw_weight_i = 0.0f,
        .resonators = res_cfg,
        .resonator_count = PIDR_HARMONIC_COUNT,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    err = pidr_prepare(&model, &cfg, &grid60_model_storage);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_prepare failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    pidr_controller_t ctrl;
    err = pidr_init(&ctrl, &model, &grid60_instance_storage, &grid60_workspace);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_init failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    float applied_u = 0.0f;
    for (int k = 0; k < 5; ++k) {
        const float t = (float)k / 20000.0f;
        const float ref = 10.0f * sinf(2.0f * 3.14159265f * 60.0f * t) + 1.0f;
        float cmd_u = 0.0f;

        err = pidr_update(&ctrl, ref, 0.0f, &cmd_u);
        if (err != PIDR_OK) {
            fprintf(stderr, "pidr_update failed at k=%d: %d\n", k, (int)err);
            return EXIT_FAILURE;
        }

        const uint32_t sid = pidr_get_sample_id(&ctrl);
        applied_u = simulate_actuator_slew_limit(applied_u, cmd_u, 1.5f);

        err = pidr_apply_tracking_for_sample(&ctrl, sid, applied_u);
        if (err != PIDR_OK) {
            fprintf(stderr, "pidr_apply_tracking_for_sample failed: %d\n", (int)err);
            return EXIT_FAILURE;
        }

        printf("k=%d sid=%u cmd=%.4f actual=%.4f\n",
               k, (unsigned)sid, (double)cmd_u, (double)applied_u);
    }

    pidr_diagnostics_t diag;
    float branch_out[PIDR_HARMONIC_COUNT];
    err = pidr_get_diagnostics(&ctrl, &diag, branch_out, PIDR_HARMONIC_COUNT);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_get_diagnostics failed: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    printf("u_sat=%.4f ext_res=%.4f r[0..3]=[%.4f, %.4f, %.4f, %.4f]\n",
           (double)diag.output, (double)diag.external_tracking_residual,
           (double)branch_out[0], (double)branch_out[1],
           (double)branch_out[2], (double)branch_out[3]);
    return EXIT_SUCCESS;
}
