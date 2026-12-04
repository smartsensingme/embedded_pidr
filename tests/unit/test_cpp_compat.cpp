/*
 * Phase 2 C++ Compatibility Test: verifies embedded_pidr.h compiles cleanly
 * under C++ and links against the C99 embedded_pidr library via extern "C".
 */

#include "embedded_pidr.h"
#include <cstdio>

int main() {
    pidr_config_t cfg{};
    cfg.sample_rate_hz = 1000.0f;
    cfg.kp = 1.0f;
    cfg.ki = 2.0f;
    cfg.output_min = -5.0f;
    cfg.output_max = 5.0f;

    pidr_model_t model{};
    pidr_controller_t ctrl{};
    if (pidr_prepare(&model, &cfg, nullptr) != PIDR_OK) {
        return 1;
    }
    if (pidr_init(&ctrl, &model, nullptr, nullptr) != PIDR_OK) {
        return 1;
    }
    if (pidr_reset(&ctrl) != PIDR_OK) {
        return 1;
    }
    pidr_diagnostics_t diag{};
    if (pidr_get_diagnostics(&ctrl, &diag, nullptr, 0U) != PIDR_OK) {
        return 1;
    }
    std::printf("[test_cpp_compat] PASS\n");
    return 0;
}
