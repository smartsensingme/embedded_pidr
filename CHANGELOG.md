# Changelog

All notable changes to `embedded_pidr` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.1.0] - 2026-12-04

Initial public release preparation of `embedded_pidr`, a standalone ISO C99
proportional-integral-derivative multi-resonant (PIDR) digital controller library.

### Added

- **Portable ISO C99 core (`include/embedded_pidr.h`, `src/*.c`)**:
  - Zero dependencies on operating systems, frameworks (ESP-IDF, Zephyr, FreeRTOS),
    HALs, CMSIS, timers, interrupts, or compiler/section attributes.
  - Full C++ compatibility (`extern "C"`).
  - Zero internal dynamic allocation (`malloc`/`calloc`/`realloc`/`free`/`alloca`)
    and zero VLAs.
- **Unified PID core (`src/pidr_pid_core.c`, `src/pidr_prepare.c`, `src/pidr_update.c`)**:
  - Single common proportional action, discrete integral action, and first-order
    low-pass filtered derivative action selectable on error or on measurement.
  - Fixed-interval mode (`pidr_update`) with full coefficient precomputation and
    zero divisions or transcendentals in the critical path.
  - Variable-interval mode (`pidr_update_variable_dt`, pure PID `N == 0` only)
    with `maximum_dt_s` protection, dynamic state retention on invalid `dt_s`,
    and `last_dt_valid` signaling.
- **Incremental SOGI-Tustin multi-resonant core (`src/pidr_resonator_core.c`)**:
  - Arbitrary resonator count `N >= 0` (`size_t` capacities, no fixed global limit).
  - Preserves the incremental SOGI-Tustin numerical realization (`k1, k2, ke, g,
    cp, cq, track_p, track_q`) with individual frequency prewarping,
    double-precision preparation, float `fmaf()` execution, optional per-branch
    phase-lead compensation, and post-quantization strict Jury stability validation.
  - Harmonic configuration helper `pidr_make_harmonics()` with optional phase
    lead and anti-windup weight arrays.
- **Unified PIDR controller and specialization**:
  - Supports all 16 combinations of `(P, I, D, R)` with single global saturation
    and static execution path selection (`pidr_exec_path_t`) at preparation time.
  - Pure PID (`N == 0`) requires no resonator buffers, no execution workspace,
    and executes no resonator loops.
- **Centralized internal anti-windup (`src/pidr_anti_windup.c`)**:
  - Post-sample exponential back-calculation (`alpha_aw = -expm1(-Ts / Tt)`)
    with weighted distribution across eligible dynamic states (integrator and
    active resonators only; never applied to P or D).
  - Orthogonal projection onto `(p, q)` states respecting phase compensation,
    with zero-correction fast-path.
  - Automatic hierarchical weight policy (`PIDR_AW_WEIGHTS_AUTO`, 50%/50% split
    between integral and resonant group in PIDR) and explicit scale-invariant
    weights (`PIDR_AW_WEIGHTS_EXPLICIT`).
  - Optional `PIDR_AW_EULER_LEGACY` mode for pure PID (`N == 0`) compatibility
    with `esp_pid`.
- **Optional external actuator tracking (`pidr_apply_tracking`, `pidr_apply_tracking_for_sample`, `pidr_get_sample_id`)**:
  - Residual-based tracking (`actual_output - u_sat`) avoiding duplication of
    internal anti-windup correction.
  - Safe retry after failed calls, single-application guard per sample, and
    monotonic `sample_id` guard against delayed or out-of-order calls.
- **Memory architecture and transactional guarantees (`src/pidr_lifecycle.c`, `src/pidr_diagnostics.c`)**:
  - Explicit separation of immutable shareable `pidr_model_t`, mutable
    `pidr_controller_t`, transactional `pidr_workspace_t`, and optional
    per-resonator diagnostic storage.
  - Two-pass `pidr_prepare()` requiring 0 bytes of preparation workspace.
  - Transactional failure atomicity across `prepare`, `init`, `attach_workspace`,
    `update`, `update_variable_dt`, and `apply_tracking*`.
  - Convenience macro `PIDR_DECLARE_RESONATOR_BUFFERS(prefix, count)`.
- **External framework integrations**:
  - Generic CMake (`CMakeLists.txt`, static/shared libraries, `embedded_pidr::embedded_pidr`
    target, CTest suite).
  - Native ESP-IDF component (`idf_component.yml`, `Kconfig`, `esp_idf/linker.lf`)
    with optional selective IRAM relocation (`CONFIG_EMBEDDED_PIDR_IN_IRAM=n` by
    default), examples, and automated ELF/MAP auditor (`scripts/verify_esp_idf_elf.py`).
  - Native Zephyr RTOS module (`zephyr/module.yml`, `zephyr/Kconfig`,
    `zephyr/CMakeLists.txt`) with optional selective CCM SRAM (STM32G474) and
    ITCM (STM32H743) relocation (`CONFIG_EMBEDDED_PIDR_RELOCATE=n` by default),
    Devicetree safety guards, examples, and automated ELF/MAP auditor
    (`scripts/verify_zephyr_elf.py`).
- **Benchmark and numerical validation infrastructure (`benchmarks/`, `scripts/analyze_benchmarks.py`)**:
  - 46 standardized cases (`N = 0..128`), 10 original-component comparison cases,
    embedded numerical validation suite `V1..V9` (2,453 checks), coefficient
    binary digest auditing, and host/ESP-IDF/Zephyr runners ready for future
    physical hardware characterization.
- **Public documentation and CI**:
  - English (`README.md`) and Brazilian Portuguese (`README.pt-br.md`) READMEs,
    complete user guides under `docs/user/`, Doxygen configuration (`Doxyfile`),
    MIT `LICENSE` and `NOTICE`, and GitHub Actions workflows (`.github/workflows/`).

### Validation Status

- **Host execution**: Verified on macOS arm64 with AppleClang 21.0.0 (Release,
  Debug, ASan+UBSan, prolonged numerical tests) and GNU GCC 16.2.0 (Release),
  static and shared libraries, C99 and C++17 external consumers without `.references/`.
- **Cross-compilation and ELF/MAP audit**: Verified on ESP-IDF v6.0
  (`esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6`) and Zephyr 4.4.99 /
  SDK 1.0.1 (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`).
- **Not yet executed on physical microcontroller hardware**: On-target execution,
  cycle measurements, jitter, and hardware-informed optimizations are deferred
  to the future Phase 12 and are not part of v0.1.0.
