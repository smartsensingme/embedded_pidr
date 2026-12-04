/**
 * @file cpp_compat_check.cpp
 * @brief Verifies C++ compilation and linkage with embedded_pidr in ESP-IDF.
 */

#include "embedded_pidr.h"

extern "C" pidr_err_t pidr_cpp_smoke_check(float *out_u)
{
    if (out_u == nullptr) {
        return PIDR_ERR_INVALID_ARG;
    }

    pidr_config_t cfg = {};
    cfg.sample_rate_hz = 1000.0f;
    cfg.kp = 1.0f;
    cfg.ki = 10.0f;
    cfg.output_min = -5.0f;
    cfg.output_max = 5.0f;
    cfg.anti_windup_tracking_time_s = 0.05f;
    cfg.timing_mode = PIDR_TIMING_FIXED;
    cfg.anti_windup_mode = PIDR_AW_EXPONENTIAL;
    cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO;

    pidr_model_t model = {};
    pidr_controller_t ctrl = {};

    pidr_err_t err = pidr_prepare(&model, &cfg, nullptr);
    if (err != PIDR_OK) {
        return err;
    }
    err = pidr_init(&ctrl, &model, nullptr, nullptr);
    if (err != PIDR_OK) {
        return err;
    }
    return pidr_update(&ctrl, 1.0f, 0.25f, out_u);
}
