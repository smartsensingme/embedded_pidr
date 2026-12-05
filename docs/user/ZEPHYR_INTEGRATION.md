# Zephyr RTOS Integration Guide

`embedded_pidr` integrates natively as a Zephyr module via `zephyr/module.yml`, `zephyr/Kconfig`, and `zephyr/CMakeLists.txt` without adding any Zephyr/CMSIS headers or section attributes to `include/` or `src/`.

---

## 1. Compatibility Status

| Zephyr Version | Status | Verified Boards |
|---|---|---|
| **Zephyr 4.4.99 / SDK 1.0.1** | **Cross-compiled and ELF/MAP audited** (+ 7/7 negative safety tests) | `nucleo_g474re` (STM32G474), `nucleo_h743zi` (STM32H743), `nucleo_f446ze` (STM32F446) |
| **Zephyr 3.7 LTS / 4.0–4.3** | **Proposed minimum `>=3.7 LTS`; compatible by technical analysis** *(pending empirical CI confirmation)* | — |
| **Physical execution** | **Not yet executed** (deferred to Phase 12) | — |

---

## 2. Including as a Native Zephyr Module

### Option A: `ZEPHYR_EXTRA_MODULES`

```sh
west build -b nucleo_g474re examples/zephyr/pid_basic -- \
  -DZEPHYR_EXTRA_MODULES=/path/to/embedded_pidr
```

### Option B: West Manifest (`west.yml`)

```yaml
manifest:
  projects:
    - name: embedded_pidr
      url: <repository-url>
      revision: v0.1.0
      path: modules/lib/embedded_pidr
```

In `prj.conf`, enable `CONFIG_EMBEDDED_PIDR=y` and `#include "embedded_pidr.h"` in C or C++.

---

## 3. Kconfig Options and Selective Relocation

Relocation is **disabled by default** (`CONFIG_EMBEDDED_PIDR_RELOCATE=n`).

| Kconfig Symbol | Default | Description |
|---|---|---|
| `CONFIG_EMBEDDED_PIDR` | `n` | Enable the `embedded_pidr` module. |
| `CONFIG_EMBEDDED_PIDR_RELOCATE` | `n` | Enable selective `zephyr_code_relocate()` of the 4 critical RT units (+ `pidr_get_sample_id()`). |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_AUTO` | `y` *(if RELOCATE=y)* | Auto-selects `ITCM` (`arm,itcm`), then executable `CCM` SRAM (STM32G4/F3). Fails with `FATAL_ERROR` if unavailable (no silent fallback to Flash/SRAM). |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_MANUAL` | `n` | Explicitly choose region via `CONFIG_EMBEDDED_PIDR_MEMORY_REGION` (e.g., `"ITCM"`, `"CCM"`, `"RAM"`). |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_RODATA` | `y` | Relocate `.rodata`/literal pools alongside `.text`. |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_GET_SAMPLE_ID` | `y` | Relocate only `pidr_get_sample_id()` from `pidr_lifecycle.c` via `FILTER`. |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_NOKEEP` | `y` | Pass `NOKEEP` so `--gc-sections` discards unused functions. |

---

## 4. Target Configurations: STM32G474 and STM32H743

### STM32G474 (`nucleo_g474re`) — Code in CCM SRAM, Data in SRAM

On STM32G474 (ST AN4296 / RM0440), the 32 KiB executable CCM SRAM at `0x10000000` is physically aliased at `0x20018000..0x2001FFFF` inside Zephyr's default 128 KiB `sram0`. The overlay in [`examples/zephyr/pidr_relocation/boards/nucleo_g474re.overlay`](../../examples/zephyr/pidr_relocation/boards/nucleo_g474re.overlay) shrinks `&sram0` to `96 KiB` to prevent physical aliasing (enforced by a CMake `FATAL_ERROR` guard):

```dts
&sram0 {
    reg = <0x20000000 DT_SIZE_K(96)>;
};
/ {
    ccm0: memory@10000000 {
        compatible = "zephyr,memory-region";
        reg = <0x10000000 DT_SIZE_K(32)>;
        zephyr,memory-region = "CCM";
        zephyr,memory-region-flags = "rwx";
    };
};
```

### STM32H743 (`nucleo_h743zi`) — Code in ITCM, Optional Data in DTCM

Zephyr's STM32H7 startup (`soc_m7.c`) initializes 64-bit ITCM ECC on reset **only** when `chosen { zephyr,itcm = &itcm; }` is declared (enforced by a CMake `FATAL_ERROR` guard). See [`examples/zephyr/pidr_relocation/boards/nucleo_h743zi.overlay`](../../examples/zephyr/pidr_relocation/boards/nucleo_h743zi.overlay):

```dts
/ {
    chosen {
        zephyr,itcm = &itcm;
    };
};
```

Application buffers may optionally be placed in DTCM with `__dtcm_bss_section` (`<zephyr/linker/section_tags.h>`). Note that STM32G4 CCM (`0x10000000`) and STM32H7 DTCM (`0x20000000`) are not accessible by standard DMA1/DMA2 peripherals.

---

## 5. Known Constraints & ELF/MAP Audit

- **`memcpy()` in Flash (`N > 0`)**: Audited ARM ELFs show 18× hardware `vfma.f32` instructions, but `pidr_resonator_commit()` and `pidr_apply_tracking*()` call `picolibc memcpy()` in Flash via `__memcpy_veneer` when `N > 0`. Pure PID (`N == 0`, fixed-dt) makes zero Flash calls.
- **FPU in ISRs**: Calling `float` control loops from an ISR requires `CONFIG_FPU=y` and `CONFIG_FPU_SHARING=y` (and verifying target ISR FPU rules).
- **LTO incompatibility**: In Zephyr 4.4.99, `CONFIG_LTO` has `depends on !CODE_DATA_RELOCATION`, so LTO and relocation are mutually exclusive.

```sh
# Build relocation example for STM32G474 (CCM SRAM)
west build -p always -b nucleo_g474re -d build-g474-ccm \
  examples/zephyr/pidr_relocation -- \
  -DZEPHYR_EXTRA_MODULES="$(pwd)" -DEXTRA_CONF_FILE=prj_relocate.conf

# Audit ELF/MAP placement
python3 scripts/verify_zephyr_elf.py \
  --elf build-g474-ccm/zephyr/zephyr.elf \
  --map build-g474-ccm/zephyr/zephyr.map \
  --linker-cmd build-g474-ccm/zephyr/linker.cmd \
  --expect-region CCM \
  --expect-get-sample-id-relocated \
  --expect-fma
```
