# Validation Status and Known Limitations (`v0.1.0`)

`embedded_pidr v0.1.0` strictly distinguishes between verified evidence categories so users can make informed engineering decisions.

---

## 1. Validation Matrix by Evidence Category

### 1. Host Execution and Automated Tests
- **Environments**: macOS arm64 with **AppleClang 21.0.0** (Release, Debug, `-O2`/`-O3`/`-Os`/`-O3 -flto`, ASan+UBSan, prolonged numerical tests up to 2.5M samples) and **GNU GCC 16.2.0** (Release, 0 warnings under strict C99 flags).
- **Coverage**: 24/24 CTest suites covering all 16 `(P, I, D, R)` combinations, memory lifecycle & aliasing, transactional atomicity (`memcmp`), 0-ULP regression vs `esp_pr` (`9203077`), regression vs `esp_pid` (`6f0e509`) and `esp_anti_windup` (`ba7b730`), scalability `N = 0..128`, closed-loop DFT harmonic recovery, subnormals/FTZ, 200k-sample intermittent AW/tracking stress (`NRMSE = 1.07e-06`), C++17 compatibility, static/shared builds, and standalone external consumers without `.references/`.

### 2. Cross-Compilation
- **ESP-IDF v6.0** (`xtensa-esp-elf-gcc 15.2.0`, `riscv32-esp-elf-gcc 15.2.0`): `esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6` (Flash and IRAM modes, examples + benchmarks).
- **Zephyr 4.4.99 / SDK 1.0.1** (`arm-zephyr-eabi-gcc 14.3.0`): `nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze` (Flash, CCM SRAM, ITCM+DTCM, examples + benchmarks + 7/7 negative CMake safety tests).

### 3. Automated ELF/MAP Memory Placement Audit
- Verified with `scripts/verify_esp_idf_elf.py` and `scripts/verify_zephyr_elf.py`: selective relocation of critical units, 18× hardware FMA instructions (`madd.s`/`fmadd.s`/`vfma.f32`) on FPU targets, Flash dependency mapping, and static ARM stack frames (`<= 132 B` in `pidr_update`).

### 4. Compatibility Evaluated by Technical Analysis
- **Linux GCC / LLVM Clang**, **ESP-IDF 5.x (`>=5.0`)**, and **Zephyr 3.7 LTS (`>=3.7`)**: APIs and build constructs are standard and stable across these versions; GitHub Actions workflows are provided in `.github/workflows/` but have not yet been executed remotely.

### 5. Physical Hardware Execution (Not Yet Performed)
- **On-target execution on physical ESP32/S3/P4/C3/C6 and STM32G474/H743 boards has not been performed yet.** Physical validation, cycle measurements, jitter, and hardware-informed optimizations are explicitly deferred to **Phase 12** and do not block `v0.1.0`.

---

## 2. Known Numerical and Operational Limitations

- **`float` precision and extreme $f_s / f_j$**: States `(p, q)` and periodic arithmetic use IEEE-754 single precision (24-bit mantissa). At extreme ratios ($f_s / f_j \gg 10^4$) with tiny damping, quantized coefficients may fail the strict post-quantization Jury check (`PIDR_ERR_UNSTABLE`).
- **Subnormals and Flush-to-Zero (FTZ)**: Library behavior is verified in standard IEEE-754 and ARM64 FTZ modes; however, enabling FTZ may truncate very small decaying resonant states to zero earlier than IEEE-754 gradual underflow.
- **Variable-dt restriction**: `pidr_update_variable_dt()` is supported **only** for pure PID (`N == 0`). Resonators require fixed sampling period `PIDR_TIMING_FIXED`.
- **Legacy Euler AW restriction**: `PIDR_AW_EULER_LEGACY` is supported **only** for pure PID (`N == 0`), recomposes output on the same sample, and rejects `pidr_apply_tracking*()`.
- **Global anti-windup cancellation**: Global back-calculation acts only on $u_{\text{sat}} - v$; opposing internal states that cancel each other below the saturation rails do not generate a global residual. Anti-windup does not guarantee closed-loop stability for arbitrary plants.
- **Memory and aliasing contracts**: Distinct caller buffers must not partially overlap; `pidr_model_t` and `coeffs[]` must outlive all bound instances.
- **Concurrency**: The library performs no internal locking or ISR masking. Each `pidr_controller_t` (and any shared `pidr_workspace_t`) must be accessed serially by the application.
- **External Flash dependencies in relocated code**: `memcpy()` in Flash on STM32 (`N > 0`), `expm1f()` in Flash for variable-dt exponential AW, `__divsf3` in Flash on ESP32 (variable-dt/Euler legacy), and `libm fmaf()` in Flash on FPU-less ESP32-C3/C6. Cache-off execution is not physically verified.
- **No `-ffast-math` / `-Ofast`**: Prohibited because they invalidate `isfinite()` checks and IEEE-754 rounding guarantees.
