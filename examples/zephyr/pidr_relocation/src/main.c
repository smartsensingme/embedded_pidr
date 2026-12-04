/*
 * SPDX-License-Identifier: MIT
 *
 * Zephyr RTOS example: Selective relocation of embedded_pidr critical path
 * to CCM SRAM (STM32G474) or ITCM (STM32H743), with optional DTCM placement
 * of application-owned buffers on STM32H743.
 *
 * Exercises fixed-step PIDR (with phase compensation, internal anti-windup,
 * external tracking via sample_id) and variable-dt PID so the ELF/MAP audit
 * inspects all critical and non-critical symbols.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/sys/printk.h>

#include "embedded_pidr.h"

#define APP_NUM_RESONATORS 3U

#if defined(CONFIG_APP_PIDR_DATA_IN_DTCM)
#if !DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_dtcm))
#error "CONFIG_APP_PIDR_DATA_IN_DTCM=y requires chosen { zephyr,dtcm = &dtcm; } in Devicetree"
#endif
#define APP_PIDR_DATA_ATTR __dtcm_bss_section
#else
#define APP_PIDR_DATA_ATTR
#endif

/* Application-owned buffers (in SRAM by default, or DTCM when enabled) */
APP_PIDR_DATA_ATTR static pidr_model_t g_pidr_model;
APP_PIDR_DATA_ATTR static pidr_resonator_coeff_t g_pidr_coeffs[APP_NUM_RESONATORS];
APP_PIDR_DATA_ATTR static pidr_controller_t g_pidr_ctrl;
APP_PIDR_DATA_ATTR static pidr_resonator_state_t g_pidr_states[APP_NUM_RESONATORS];
APP_PIDR_DATA_ATTR static float g_pidr_diag_res[APP_NUM_RESONATORS];
APP_PIDR_DATA_ATTR static pidr_workspace_t g_pidr_ws;
APP_PIDR_DATA_ATTR static pidr_resonator_state_t g_pidr_ws_states[APP_NUM_RESONATORS];
APP_PIDR_DATA_ATTR static float g_pidr_ws_outputs[APP_NUM_RESONATORS];

/* Secondary pure-PID variable-dt instance for complete symbol audit */
APP_PIDR_DATA_ATTR static pidr_model_t g_var_model;
APP_PIDR_DATA_ATTR static pidr_controller_t g_var_ctrl;

int main(void)
{
    static const unsigned orders[APP_NUM_RESONATORS] = { 1U, 3U, 5U };
    static const float kr[APP_NUM_RESONATORS] = { 50.0f, 20.0f, 10.0f };
    static const float damping_hz[APP_NUM_RESONATORS] = { 0.5f, 1.0f, 1.5f };
    static const float phase_lead_rad[APP_NUM_RESONATORS] = { 0.05f, 0.15f, 0.25f };
    pidr_resonator_config_t res_cfgs[APP_NUM_RESONATORS];
    pidr_model_storage_t model_storage;
    pidr_instance_storage_t inst_storage;
    float diag_res_copy[APP_NUM_RESONATORS];
    pidr_config_t cfg;
    pidr_diagnostics_t diag;
    pidr_err_t err;
    float u = 0.0f;
    float y = 0.0f;
    int k;

    /* 1. Prepare and run fixed-step multiresonant PIDR */
    err = pidr_make_harmonics(res_cfgs, APP_NUM_RESONATORS, 60.0f,
                              orders, kr, damping_hz, phase_lead_rad, NULL);
    if (err != PIDR_OK) {
        return -1;
    }

    memset(&cfg, 0, sizeof(cfg));
    cfg.timing_mode = PIDR_TIMING_FIXED;
    cfg.sample_rate_hz = 20000.0f;
    cfg.kp = 1.5f;
    cfg.ki = 100.0f;
    cfg.kd = 0.0002f;
    cfg.derivative_filter_tau_s = 0.001f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.005f;
    cfg.anti_windup_mode = PIDR_AW_EXPONENTIAL;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;
    cfg.resonators = res_cfgs;
    cfg.resonator_count = APP_NUM_RESONATORS;

    model_storage.coeffs = g_pidr_coeffs;
    model_storage.capacity = APP_NUM_RESONATORS;

    err = pidr_prepare(&g_pidr_model, &cfg, &model_storage);
    if (err != PIDR_OK) {
        return -1;
    }

    g_pidr_ws.candidate_states = g_pidr_ws_states;
    g_pidr_ws.candidate_outputs = g_pidr_ws_outputs;
    g_pidr_ws.capacity = APP_NUM_RESONATORS;

    inst_storage.states = g_pidr_states;
    inst_storage.state_capacity = APP_NUM_RESONATORS;
    inst_storage.diag_resonator_outputs = g_pidr_diag_res;
    inst_storage.diag_capacity = APP_NUM_RESONATORS;

    err = pidr_init(&g_pidr_ctrl, &g_pidr_model, &inst_storage, &g_pidr_ws);
    if (err != PIDR_OK) {
        return -1;
    }

    for (k = 0; k < 200; ++k) {
        uint32_t sid;
        float u_act;

        err = pidr_update(&g_pidr_ctrl, 3.0f, y, &u);
        if (err != PIDR_OK) {
            return -1;
        }
        u_act = (u > 5.0f) ? 5.0f : ((u < -5.0f) ? -5.0f : u);
        sid = pidr_get_sample_id(&g_pidr_ctrl);
        if ((k & 1) == 0) {
            err = pidr_apply_tracking_for_sample(&g_pidr_ctrl, sid, u_act);
        } else {
            err = pidr_apply_tracking(&g_pidr_ctrl, u_act);
        }
        if (err != PIDR_OK) {
            return -1;
        }
        y = 0.98f * y + 0.02f * u_act;
    }

    /* 2. Exercise variable-dt pure PID path */
    memset(&cfg, 0, sizeof(cfg));
    cfg.timing_mode = PIDR_TIMING_VARIABLE;
    cfg.kp = 1.0f;
    cfg.ki = 50.0f;
    cfg.kd = 0.001f;
    cfg.derivative_filter_tau_s = 0.005f;
    cfg.output_min = -5.0f;
    cfg.output_max = 5.0f;
    cfg.anti_windup_tracking_time_s = 0.01f;
    cfg.anti_windup_mode = PIDR_AW_EXPONENTIAL;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;
    cfg.maximum_dt_s = 0.01f;

    err = pidr_prepare(&g_var_model, &cfg, NULL);
    if (err != PIDR_OK) {
        return -1;
    }
    err = pidr_init(&g_var_ctrl, &g_var_model, NULL, NULL);
    if (err != PIDR_OK) {
        return -1;
    }
    err = pidr_update_variable_dt(&g_var_ctrl, 10.0f, 0.0f, 0.0001f, &u);
    if (err != PIDR_OK) {
        return -1;
    }

    (void)pidr_get_diagnostics(&g_pidr_ctrl, &diag, diag_res_copy,
                               APP_NUM_RESONATORS);

    printk("embedded_pidr relocation check: u=%.4f var_u=%.4f\n",
           (double)diag.output, (double)u);
    printk("sizeof: model=%zu ctrl=%zu ws=%zu diag=%zu coeff=%zu state=%zu\n",
           sizeof(pidr_model_t), sizeof(pidr_controller_t),
           sizeof(pidr_workspace_t), sizeof(pidr_diagnostics_t),
           sizeof(pidr_resonator_coeff_t), sizeof(pidr_resonator_state_t));
    return 0;
}
