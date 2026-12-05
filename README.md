# embedded_pidr

> **Languages**: **English** | [Português (Brasil)](README.pt-br.md)

**Version**: `0.1.0` | **License**: [MIT](LICENSE) | **Standard**: ISO C99 (C++ compatible)

`embedded_pidr` is a standalone, portable ISO C99 library implementing a unified **Proportional-Integral-Derivative Multi-Resonant (PIDR)** digital controller for embedded and general-purpose systems.

> **Validation Scope Notice (`v0.1.0`)**: `embedded_pidr v0.1.0` is functionally complete within its planned scope and extensively verified through host execution (AppleClang and GNU GCC, including ASan/UBSan and prolonged numerical tests), cross-compilation, and automated ELF/MAP binary audits for ESP-IDF and Zephyr RTOS. **Physical execution and cycle benchmarking on microcontroller hardware have not been performed yet** (deferred to Phase 12). This release is not certified for safety-critical applications and does not claim experimentally measured on-target MCU execution cycles.

---

## Key Features

- **Pure ISO C99 Core**: Zero dependencies on operating systems, frameworks (ESP-IDF, Zephyr, FreeRTOS), HALs, CMSIS, timers, interrupts, or compiler/section attributes. Full C++ compatibility (`extern "C"`).
- **Zero Dynamic Allocation**: No `malloc`, `calloc`, `realloc`, `free`, `alloca`, or VLAs. All memory is explicitly sized and owned by the application.
- **No Global Resonator Limit**: Arbitrary resonator count `N >= 0` using `size_t` capacities. Pure PID (`N == 0`) requires zero resonator buffers, zero workspace, and executes no resonant loops.
- **Unified Controller Structure**: All 16 combinations of `(P, I, D, R)` with a single common proportional action, a single global saturation stage, and static execution-path specialization selected during preparation.
- **High-Precision Incremental SOGI-Tustin Resonators**:
  - Preserves the incremental SOGI-Tustin realization (`k1, k2, ke, g, cp, cq, track_p, track_q`) with individual frequency prewarping (`g = tan(pi * f / fs)`).
  - Double-precision coefficient preparation (`pidr_prepare`) and single-precision `float` periodic execution using `fmaf()` with zero transcendentals or divisions in the fixed-interval critical path.
  - Optional per-branch phase-lead compensation (`cp = cos(phi)`, `cq = -sin(phi)`) with specialized no-phase fast path.
  - Strict post-quantization Jury stability validation directly on quantized `float` coefficients.
- **Centralized Internal Anti-Windup**: Post-sample exponential back-calculation (`alpha_aw = -expm1(-Ts / Tt)`) distributed across eligible dynamic states (integrator and active resonators; never P or D) via automatic hierarchical or explicit weights, plus optional `PIDR_AW_EULER_LEGACY` for pure PID (`N == 0`).
- **Optional External Actuator Tracking**: Residual-based tracking (`actual_output - u_sat`) avoiding double correction, with both simple (`pidr_apply_tracking`) and sample-ID guarded (`pidr_apply_tracking_for_sample`) APIs.
- **Shareable Models & Transactional Atomicity**: Immutable `pidr_model_t` shared across independent `pidr_controller_t` instances, with `pidr_workspace_t` ensuring that invalid arguments or numeric overflows leave all state unchanged.
- **External Selective Code Relocation**: Optional placement of only the real-time critical path into low-latency RAM via external framework mechanisms — ESP-IDF `linker.lf` (IRAM/DRAM) and Zephyr `zephyr_code_relocate()` (STM32G474 CCM SRAM, STM32H743 ITCM/DTCM) — without modifying any core C99 source file.

---

## Supported Controller Configurations

Any combination of P, I, D (filtered, on error or measurement), and `N >= 0` resonant branches is supported:
- **Pure PID family (`N == 0`)**: `P`, `PI`, `PD`, `PID` (fixed interval or variable `dt_s`).
- **Pure PR family (`ki == 0`, `kd == 0`, `N > 0`)**: `R`, `PR` (with or without phase lead).
- **Unified PIDR family (`N > 0`)**: `IR`, `DR`, `PIR`, `PDR`, `IDR`, `PIDR` (fixed interval, with or without phase lead).

---

## Minimal Working Example (Pure PID)

Compiled and verified from [examples/generic/pid_pure.c](examples/generic/pid_pure.c):

```c
#include <stdio.h>
#include "embedded_pidr.h"

int main(void) {
    pidr_config_t cfg = {
        .sample_rate_hz = 10000.0f,
        .kp = 1.5f,
        .ki = 40.0f,
        .kd = 0.0005f,
        .derivative_filter_tau_s = 0.002f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .resonators = NULL,
        .resonator_count = 0U,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    pidr_controller_t ctrl;
    if (pidr_prepare(&model, &cfg, NULL) != PIDR_OK) return 1;
    if (pidr_init(&ctrl, &model, NULL, NULL) != PIDR_OK) return 1;

    float output = 0.0f;
    if (pidr_update(&ctrl, 1.0f, 0.0f, &output) != PIDR_OK) return 1;
    printf("u = %.6f\n", (double)output);
    return 0;
}
```

For complete compilable **PID**, **PR**, and **60/180/300/420 Hz PIDR** examples, see the [Quick Start Guide](docs/user/QUICK_START.md).

---

## Architecture Overview

| Concept | Summary | Detailed Guide |
|---|---|---|
| **Memory Management** | Strict separation of immutable `pidr_model_t`, mutable `pidr_controller_t`, transactional `pidr_workspace_t`, and optional per-resonator diagnostics. `0 B` preparation workspace. | [Memory Sizing](docs/user/MEMORY_SIZING.md) |
| **Internal Anti-Windup** | Post-sample exponential back-calculation with automatic hierarchical (50%/50% in PIDR) or explicit weights; orthogonal `(p, q)` projection. | [Anti-Windup Guide](docs/user/ANTI_WINDUP.md) |
| **External Tracking** | Optional residual-based actuator feedback (`actual_output - u_sat`) with retry-on-error and `sample_id` protection. | [External Tracking Guide](docs/user/EXTERNAL_TRACKING.md) |
| **Code Relocation** | Disabled by default. Enabled externally via `CONFIG_EMBEDDED_PIDR_IN_IRAM` (ESP-IDF) or `CONFIG_EMBEDDED_PIDR_RELOCATE` (Zephyr). | [ESP-IDF](docs/user/ESP_IDF_INTEGRATION.md) / [Zephyr](docs/user/ZEPHYR_INTEGRATION.md) |

---

## Verified Compatibility and Validation Status

| Category | Verified Scope |
|---|---|
| **1. Host Execution** | macOS arm64 with **AppleClang 21.0.0** (Release, Debug, ASan+UBSan, prolonged numerical tests up to 2.5M samples) and **GNU GCC 16.2.0** (Release), static & shared libraries, standalone C99 and C++17 consumers without `.references/`. |
| **2. Cross-Compilation** | **ESP-IDF v6.0** (`esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6`) and **Zephyr 4.4.99 / SDK 1.0.1** (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`). |
| **3. ELF/MAP Binary Audit** | Automated verification of IRAM/DRAM, CCM SRAM, ITCM/DTCM placement, 18× hardware FMA instructions (`madd.s`/`fmadd.s`/`vfma.f32`), external Flash dependencies, and static ARM stack usage (`<= 132 B` in `pidr_update`). |
| **4. Compatibility by Analysis** | Linux GCC/Clang, ESP-IDF `5.x` (`>=5.0`), and Zephyr `3.7 LTS` (`>=3.7`) — CI workflows provided in `.github/workflows/` (not yet executed remotely). |
| **5. Physical Hardware Execution** | **Not yet executed.** Deferred to Phase 12. |

See [Validation Status and Limitations](docs/user/VALIDATION_AND_LIMITATIONS.md) for the complete evidence matrix and operational constraints.

---

## Documentation

- **Getting Started**: [Quick Start (EN)](docs/user/QUICK_START.md) | [Início Rápido (PT-BR)](docs/user/QUICK_START.pt-br.md)
- **API & Design**:
  - [Complete API Reference](docs/user/API_REFERENCE.md) (plus optional `doxygen Doxyfile`)
  - [Mathematical Architecture](docs/user/MATHEMATICAL_ARCHITECTURE.md)
  - [Centralized Anti-Windup](docs/user/ANTI_WINDUP.md)
  - [External Actuator Tracking](docs/user/EXTERNAL_TRACKING.md)
  - [Memory Management & Sizing](docs/user/MEMORY_SIZING.md)
- **Build & Framework Integrations**:
  - [Generic CMake Integration](docs/user/CMAKE_INTEGRATION.md)
  - [ESP-IDF Integration](docs/user/ESP_IDF_INTEGRATION.md)
  - [Zephyr RTOS Integration](docs/user/ZEPHYR_INTEGRATION.md)
- **Migration, Benchmarks & Validation**:
  - [Migration Guide (`esp_pid`, `esp_pr`, `esp_anti_windup`)](docs/user/MIGRATION_GUIDE.md)
  - [Benchmarks Infrastructure](docs/user/BENCHMARKS.md)
  - [Validation Status & Limitations](docs/user/VALIDATION_AND_LIMITATIONS.md)
  - [Changelog](CHANGELOG.md)

---

## Relationship to Original Projects & Licensing

`embedded_pidr` unifies and evolves three prior ESP-IDF components while removing all framework dependencies and fixed resonator limits:
- `esp_pid` (`6f0e5092a8a86089511c4040ce7396d34c43cef6`)
- `esp_pr` (`9203077344b0701a07ee18d96d42019bb94763fe`)
- `esp_anti_windup` (`ba7b730507b0d64069be29a1cc1d0da25bb3f2b8`)

`embedded_pidr` has **zero build-time or runtime dependency** on those components. It is licensed under the **MIT License** — see [LICENSE](LICENSE) and [NOTICE](NOTICE) for full copyright and attribution details.
