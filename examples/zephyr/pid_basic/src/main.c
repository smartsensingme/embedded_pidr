/*
 * SPDX-License-Identifier: MIT
 *
 * Zephyr RTOS example: Basic fixed-step PID controller (N = 0 resonators).
 * Demonstrates zero resonant buffer requirements, internal anti-windup,
 * and return-code validation with logging strictly outside the control loop.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "embedded_pidr.h"

static pidr_model_t g_model;
static pidr_controller_t g_ctrl;

int main(void)
{
    pidr_config_t cfg;
    pidr_err_t err;
    float y = 0.0f;
    float u = 0.0f;
    int k;

    memset(&cfg, 0, sizeof(cfg));
    cfg.timing_mode = PIDR_TIMING_FIXED;
    cfg.sample_rate_hz = 10000.0f;
    cfg.kp = 1.5f;
    cfg.ki = 250.0f;
    cfg.kd = 0.0005f;
    cfg.derivative_filter_tau_s = 0.002f;
    cfg.derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.01f;
    cfg.anti_windup_mode = PIDR_AW_EXPONENTIAL;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

    /* Pure PID (N = 0): no resonator config, coeff, state, or workspace buffers */
    err = pidr_prepare(&g_model, &cfg, NULL);
    if (err != PIDR_OK) {
        printk("pidr_prepare failed: %d\n", (int)err);
        return -1;
    }

    err = pidr_init(&g_ctrl, &g_model, NULL, NULL);
    if (err != PIDR_OK) {
        printk("pidr_init failed: %d\n", (int)err);
        return -1;
    }

    /* Deterministic control loop: zero logging inside the loop */
    for (k = 0; k < 200; ++k) {
        err = pidr_update(&g_ctrl, 1.0f, y, &u);
        if (err != PIDR_OK) {
            printk("pidr_update failed at k=%d: %d\n", k, (int)err);
            return -1;
        }
        /* Simple first-order discrete plant */
        y = 0.98f * y + 0.02f * u;
    }

    printk("embedded_pidr pid_basic done: y=%.4f u=%.4f\n", (double)y, (double)u);
    return 0;
}
