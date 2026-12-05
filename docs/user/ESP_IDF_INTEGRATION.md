# ESP-IDF Integration Guide

`embedded_pidr` integrates natively as an ESP-IDF component via external metadata (`CMakeLists.txt`, `idf_component.yml`, `Kconfig`, `esp_idf/linker.lf`) without modifying any core C99 source file in `include/` or `src/`.

---

## 1. Compatibility Status

| ESP-IDF Version | Status | Verified Targets |
|---|---|---|
| **ESP-IDF 6.0** | **Cross-compiled and ELF/MAP audited** | `esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6` |
| **ESP-IDF 5.x (`>=5.0`)** | **Declared minimum in `idf_component.yml`; compatible by technical analysis** *(pending empirical CI confirmation)* | `esp32`, `esp32s3`, `esp32c3` (`>=5.0`); `esp32c6` (`>=5.1`); `esp32p4` (`>=5.3`) |
| **Physical execution** | **Not yet executed** (deferred to Phase 12) | — |

---

## 2. Adding `embedded_pidr` to an ESP-IDF Project

1. Place `embedded_pidr` under `components/embedded_pidr`, or add it via `EXTRA_COMPONENT_DIRS` in your root `CMakeLists.txt`:
   ```cmake
   set(EXTRA_COMPONENT_DIRS "/path/to/embedded_pidr")
   ```
2. Declare `REQUIRES embedded_pidr` in `main/CMakeLists.txt`.
3. Include `#include "embedded_pidr.h"` in C or C++ files.

---

## 3. Selective IRAM Relocation (`Kconfig` & `esp_idf/linker.lf`)

IRAM relocation is **disabled by default** (`CONFIG_EMBEDDED_PIDR_IN_IRAM=n`, consuming `0 B` of IRAM).

To relocate the real-time critical path into IRAM/DRAM, add to `sdkconfig.defaults`:

```ini
CONFIG_EMBEDDED_PIDR_IN_IRAM=y
```

When enabled, `esp_idf/linker.lf` applies the `noflash` scheme (`text -> iram0_text`, `rodata -> dram0_data`) selectively to:
- `pidr_update`, `pidr_pid_core`, `pidr_resonator_core`, `pidr_anti_windup`
- `pidr_lifecycle: pidr_get_sample_id`

Preparation, lifecycle management, and diagnostics (`pidr_prepare`, the remainder of `pidr_lifecycle`, `pidr_diagnostics`) remain in Flash. Enabling `CONFIG_EMBEDDED_PIDR_IN_IRAM=y` on an unsupported target (e.g., `IDF_TARGET=linux`) fails with `FATAL_ERROR` rather than silently falling back to Flash.

---

## 4. Critical Operational Constraints

- **Data placement (DRAM vs. PSRAM)**: `CONFIG_EMBEDDED_PIDR_IN_IRAM=y` relocates library code and constants only. For cache-off safety, application-owned `pidr_model_t`, `pidr_controller_t`, `coeffs[]`, `states[]`, `pidr_workspace_t`, and diagnostic buffers **must** reside in internal DRAM (e.g., `DRAM_ATTR` or `MALLOC_CAP_INTERNAL`) and **never** in PSRAM/SPIRAM.
- **Not universally cache-off safe**:
  - In fixed-interval `PIDR_AW_EXPONENTIAL` mode on **ESP32, ESP32-S3, and ESP32-P4**, audited ELFs show 18× hardware FMA instructions (`madd.s`/`fmadd.s`) and zero Flash calls in the hot path (`memcpy` is in ROM/IRAM).
  - **Exceptions**: `PIDR_TIMING_VARIABLE` + `PIDR_AW_EXPONENTIAL` calls `libm expm1f()` in Flash; `PIDR_AW_EULER_LEGACY` calls `__divsf3` in Flash on ESP32; FPU-less targets (**ESP32-C3 / ESP32-C6**) call `libm fmaf()` in Flash. Physical cache-off execution has not yet been tested on hardware.
- **FPU in ISRs**: On ESP32 and ESP32-S3 (Xtensa lazy FPU context save), executing `float` instructions inside standard ISRs triggers `CoprocessorException` unless target-specific ESP-IDF ISR FPU rules are satisfied. Prefer a high-priority control task notified via `xTaskNotifyFromISR()`.

---

## 5. Building Examples and Running ELF/MAP Audit

Three examples are provided in `examples/esp_idf/`: `pid_basic`, `pidr_multiresonant` (includes C++ check), and `pidr_iram_relocation`.

```sh
# Build with IRAM relocation enabled
idf.py -C examples/esp_idf/pidr_iram_relocation -B build-esp32s3-iram \
  -DIDF_TARGET=esp32s3 build

# Verify ELF/MAP section placement and external dependencies
python3 scripts/verify_esp_idf_elf.py \
  --elf build-esp32s3-iram/embedded_pidr_iram_relocation.elf \
  --map build-esp32s3-iram/embedded_pidr_iram_relocation.map \
  --toolchain-prefix xtensa-esp32s3-elf- \
  --expect-iram
```
