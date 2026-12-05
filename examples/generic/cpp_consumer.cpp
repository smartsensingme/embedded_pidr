/*
 * Copyright (c) 2026 Smart Sensing
 * SPDX-License-Identifier: MIT
 *
 * Minimal C++17 consumer verifying extern "C" compatibility of embedded_pidr.h.
 */

#include <cstdlib>
#include <iostream>

#include "embedded_pidr.h"

int main()
{
    pidr_config_t cfg{};
    cfg.sample_rate_hz = 10000.0f;
    cfg.kp = 2.0f;
    cfg.ki = 10.0f;
    cfg.output_min = -5.0f;
    cfg.output_max = 5.0f;
    cfg.anti_windup_tracking_time_s = 0.01f;

    pidr_model_t model{};
    if (pidr_prepare(&model, &cfg, nullptr) != PIDR_OK) {
        return EXIT_FAILURE;
    }

    pidr_controller_t ctrl{};
    if (pidr_init(&ctrl, &model, nullptr, nullptr) != PIDR_OK) {
        return EXIT_FAILURE;
    }

    float out = 0.0f;
    if (pidr_update(&ctrl, 1.0f, 0.25f, &out) != PIDR_OK) {
        return EXIT_FAILURE;
    }

    std::cout << "C++17 PI output: " << out << '\n';
    return EXIT_SUCCESS;
}
