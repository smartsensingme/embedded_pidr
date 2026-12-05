# Benchmark and Embedded Validation Infrastructure

`embedded_pidr` ships a complete, shared C99 benchmark and embedded numerical validation harness under [`benchmarks/`](../../benchmarks/) and [`scripts/analyze_benchmarks.py`](../../scripts/analyze_benchmarks.py), prepared for host characterization and future physical MCU execution (Phase 12).

> **Transparency Notice (`v0.1.0`)**: Only **host execution**, **cross-compilation**, and **ELF/MAP binary audits** have been executed for `v0.1.0`. **On-target MCU cycle counts, latency, jitter, WCET, and maximum achievable control frequency are NOT reported here because physical hardware execution has not yet been performed.**

---

## 1. Architecture of `benchmarks/`

- **`benchmarks/common/`** (zero `malloc`, shared across Host, ESP-IDF, and Zephyr):
  - **46 standardized `embedded_pidr` cases** (`P`, `PI`, `PID`, `PID_VAR_DT`, `PR`, `PIR`, `PIDR`; `N = 0, 1, 3, 5, 16, 32, 64, 128`; with/without phase lead, per-resonator diagnostics, internal AW, and external tracking) + **10 optional comparison cases** against pinned originals (`PIDR_BENCH_ENABLE_ORIGINALS=ON`).
  - **Precomputed deterministic input tables** (256 samples, zero `sin`/`cos` inside timed regions).
  - **Path verification (`path_verified`)**: confirms runtime saturation, AW, and tracking counts match each case contract.
  - **Coefficient binary digest (`coeff_hash`)**: 32-bit FNV-1a over IEEE-754 `float` bit patterns to isolate `libm` differences across platforms.
  - **Embedded numerical validation suite `V1..V9`** (2,453 checks against precomputed `double` golden vectors).
  - **43-column CSV schema** with statistical engine (overhead-calibrated mean, median, min, max_obs, stddev, P95, P99, jitter, and 1,024-call block throughput).
- **Platform runners**:
  - Host: `benchmarks/generic/bench_generic_runner.c` (`CLOCK_MONOTONIC` ns, `timer_unit=ns`)
  - ESP-IDF: `benchmarks/esp_idf/` (`esp_cpu_get_cycle_count()`, Core 0, `DRAM_ATTR`, Flash/IRAM/`-O2`/`-O3`/`-Os`/`-Og` presets)
  - Zephyr: `benchmarks/zephyr/` (`DWT->CYCCNT` with Cortex-M7 LAR unlock, STM32G474 CCM / STM32H743 ITCM+DTCM overlays)

---

## 2. Verified Evidence Available in `v0.1.0`

| Evidence Type | Verified Results |
|---|---|
| **Host Runner (`AppleClang 21.0.0`, macOS arm64)** | `V1..V9`: **2,453/2,453 PASS**; 46/46 `embedded_pidr` + 10/10 original cases `path_verified=1`; `analyze_benchmarks.py --strict` **PASS**. |
| **Cross-Compiled Code Footprint (`libembedded_pidr.a`)** | ESP32/S3 (`-O2`): `~4.00 KB` IRAM / `~5.73 KB` Flash; ESP32-P4 (`-O2`): `3.45 KB` IRAM; STM32G474 (`-Os`/`-O2`): `3.89 / 4.29 KB` CCM; STM32H743 (`-Os`/`-O2`): `3.85 / 4.83 KB` ITCM. |
| **ELF/MAP Audits** | 7/7 ESP-IDF benchmark builds (`verify_esp_idf_elf.py`) + 7/7 Zephyr benchmark builds (`verify_zephyr_elf.py`) passed; 18× HW FMA confirmed; ARM static stack `<= 132 B` (`pidr_update`). |
| **Physical MCU Measurements** | **Pending (Phase 12)** — no MCU cycles, latency, jitter, or WCET claimed in `v0.1.0`. |

---

## 3. Running Locally and Future Flashing Commands (Phase 12)

```sh
# 1. Host benchmark + strict CSV validation
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPIDR_BUILD_TESTS=ON
cmake --build build --target bench_generic_runner
./build/tests/bench_generic_runner --csv > host_bench.csv
python3 scripts/analyze_benchmarks.py --strict host_bench.csv -o host_report.md

# 2. Future ESP-IDF build + flash + monitor (example: ESP32-S3, IRAM, -O2)
idf.py -C benchmarks/esp_idf -B build-esp32s3-iram-o2 -DIDF_TARGET=esp32s3 \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.iram.defaults;sdkconfig.opt_o2.defaults" \
  build flash monitor

# 3. Future Zephyr build + flash (example: STM32G474, CCM, -O2)
west build -p always -b nucleo_g474re -d build-g474-ccm-o2 benchmarks/zephyr -- \
  -DZEPHYR_EXTRA_MODULES="$(pwd)" -DEXTRA_CONF_FILE="prj_relocate.conf;prj_opt_o2.conf"
west flash -d build-g474-ccm-o2
```
