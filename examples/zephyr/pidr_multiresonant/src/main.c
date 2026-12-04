/*
 * SPDX-License-Identifier: MIT
 *
 * Zephyr RTOS example: Multiresonant PIDR controller (60/180/300 Hz)
 * with phase-lead compensation, centralized internal anti-windup,
 * external actuator tracking via sample_id, and 100% static buffers.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "embedded_pidr.h"

#define APP_NUM_RESONATORS 3U

PIDR_DECLARE_RESONATOR_BUFFERS(g_pidr, APP_NUM_RESONATORS);

static pidr_model_t g_model;
static pidr_controller_t g_ctrl;

int main(void)
{
    static const unsigned orders[APP_NUM_RESONATORS] = { 1U, 3U, 5U };
    static const float kr[APP_NUM_RESONATORS] = { 40.0f, 15.0f, 8.0f };
    static const float damping_hz[APP_NUM_RESONATORS] = { 0.5f, 1.0f, 1.5f };
    static const float phase_lead_rad[APP_NUM_RESONATORS] = { 0.05f, 0.15f, 0.25f };
    pidr_resonator_config_t res_cfgs[APP_NUM_RESONATORS];
    float diag_res_copy[APP_NUM_RESONATORS];
    pidr_config_t cfg;
    pidr_diagnostics_t diag;
    pidr_err_t err;
    float u = 0.0f;
    float y = 0.0f;
    int k;

    err = pidr_make_harmonics(res_cfgs, APP_NUM_RESONATORS, 60.0f,
                              orders, kr, damping_hz, phase_lead_rad, NULL);
    if (err != PIDR_OK) {
        printk("pidr_make_harmonics failed: %d\n", (int)err);
        return -1;
    }

    memset(&cfg, 0, sizeof(cfg));
    cfg.timing_mode = PIDR_TIMING_FIXED;
    cfg.sample_rate_hz = 20000.0f;
    cfg.kp = 1.2f;
    cfg.ki = 120.0f;
    cfg.kd = 0.0f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.005f;
    cfg.anti_windup_mode = PIDR_AW_EXPONENTIAL;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;
    cfg.resonators = res_cfgs;
    cfg.resonator_count = APP_NUM_RESONATORS;

    err = pidr_prepare(&g_model, &cfg, &g_pidr_model_storage);
    if (err != PIDR_OK) {
        printk("pidr_prepare failed: %d\n", (int)err);
        return -1;
    }

    err = pidr_init(&g_ctrl, &g_model, &g_pidr_instance_storage, &g_pidr_workspace);
    if (err != PIDR_OK) {
        printk("pidr_init failed: %d\n", (int)err);
        return -1;
    }

    for (k = 0; k < 400; ++k) {
        uint32_t sid;
        float u_actual;

        err = pidr_update(&g_ctrl, 2.0f, y, &u);
        if (err != PIDR_OK) {
            printk("pidr_update failed at k=%d: %d\n", k, (int)err);
            return -1;
        }

        /* Simulate external actuator clamp tighter than controller limits */
        u_actual = u;
        if (u_actual > 6.0f) {
            u_actual = 6.0f;
        } else if (u_actual < -6.0f) {
            u_actual = -6.0f;
        }

        sid = pidr_get_sample_id(&g_ctrl);
        err = pidr_apply_tracking_for_sample(&g_ctrl, sid, u_actual);
        if (err != PIDR_OK) {
            printk("pidr_apply_tracking_for_sample failed: %d\n", (int)err);
            return -1;
        }

        y = 0.99f * y + 0.01f * u_actual;
    }

    err = pidr_get_diagnostics(&g_ctrl, &diag, diag_res_copy, APP_NUM_RESONATORS);
    if (err != PIDR_OK) {
        printk("pidr_get_diagnostics failed: %d\n", (int)err);
        return -1;
    }

    printk("embedded_pidr pidr_multiresonant done: u=%.4f unsat=%.4f res=%.4f\n",
           (double)diag.output, (double)diag.unsaturated_output,
           (double)diag.resonant_total);
    return 0;
}
