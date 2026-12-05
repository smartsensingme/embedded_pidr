# Memory Management and Sizing Guide

`embedded_pidr` performs **zero internal dynamic memory allocation** (`malloc`/`free`/`alloca`) and uses **zero VLAs**. Every object and resonator array is allocated, placed, and owned by the application.

---

## 1. Memory Entities and Ownership

| Entity | Mutability | Lifetime & Sharing | Required for `N == 0`? |
|---|---|---|---|
| `pidr_model_t` | Immutable after `pidr_prepare()` | Shared across multiple instances; must outlive all instances | Yes |
| `pidr_resonator_coeff_t[N]` | Immutable after `pidr_prepare()` | Borrowed by `pidr_model_t` via `pidr_model_storage_t` | **No** (`NULL`) |
| `pidr_controller_t` | Mutable (per stream) | Single serialized owner | Yes |
| `pidr_resonator_state_t[N]` | Mutable (per stream) | Borrowed by `pidr_controller_t` via `pidr_instance_storage_t` | **No** (`NULL`) |
| `float diag_resonator_outputs[N]` | Mutable (optional) | Permanent per-resonator diagnostics; pass `NULL` to omit | **No** (`NULL`) |
| `pidr_workspace_t` + `candidate_states[N]` (+ optional `candidate_outputs[N]`) | Scratchpad | Transactional commit buffer; shareable **only** under serialized access | **No** (`NULL`) |
| Preparation workspace | — | **0 bytes** (two-pass validation in `pidr_prepare()`) | No |

---

## 2. Static Allocation Patterns

### Option A: Convenience Macro (`PIDR_DECLARE_RESONATOR_BUFFERS`)

```c
#define NUM_RES 4U
PIDR_DECLARE_RESONATOR_BUFFERS(inv, NUM_RES);
/* Declares inv_model_storage, inv_instance_storage (with diag), and inv_workspace */
```

### Option B: Explicit Buffers (Omitting Optional Per-Resonator Diagnostics)

```c
static pidr_resonator_coeff_t my_coeffs[4];
static pidr_resonator_state_t my_states[4];
static pidr_resonator_state_t my_ws_states[4];

static const pidr_model_storage_t my_model_storage = { my_coeffs, 4U };
static const pidr_instance_storage_t my_inst_storage = {
    my_states, 4U, NULL, 0U /* saves 4*N bytes per instance */
};
static pidr_workspace_t my_ws = {
    my_ws_states, NULL, 4U /* saves 4*N bytes in workspace */
};
```

---

## 3. Measured Structure Sizes (`sizeof`)

Directly verified by compilation on each target ABI:

| Structure | Host 64-bit (`AppleClang`) | ESP-IDF 32-bit (`xtensa`/`riscv32`) | Zephyr ARM 32-bit (`arm-zephyr-eabi`, `-fshort-enums`) |
|---|---:|---:|---:|
| `pidr_model_t` | `112 B` | `96 B` | `84 B` |
| `pidr_controller_t` | `128 B` | `104 B` | `104 B` |
| `pidr_workspace_t` | `24 B` | `12 B` | `12 B` |
| `pidr_diagnostics_t` | `48 B` | `48 B` | `48 B` |
| `pidr_resonator_coeff_t` | `32 B` | `32 B` | `32 B` |
| `pidr_resonator_state_t` | `8 B` | `8 B` | `8 B` |
| `pidr_config_t` | `72 B` | `64 B` | `52 B` |
| `pidr_resonator_config_t` | `20 B` | `20 B` | `20 B` |

### Why Zephyr ARM `pidr_model_t` is 12 B Smaller (`-fshort-enums`)

`pidr_model_t` and `pidr_config_t` each contain 4 enum fields. Under ARM EABI (`arm-zephyr-eabi-gcc`), `-fshort-enums` is enabled by default, packing each enum into `1 B` instead of `4 B`, reducing both structs by `4 × 3 B = 12 B` (`96 B -> 84 B`, `64 B -> 52 B`). With `-fno-short-enums`, ARM yields `96 B` and `64 B`, matching ESP-IDF.

---

## 4. Sizing Formulas as a Function of $N$

Let $M = \text{sizeof}(\text{pidr\_model\_t})$, $C = \text{sizeof}(\text{pidr\_controller\_t})$, $W = \text{sizeof}(\text{pidr\_workspace\_t})$:

- **Model**: $M + 32N\text{ B}$
- **Instance (without per-resonator diag)**: $C + 8N\text{ B}$
- **Instance (with per-resonator diag)**: $C + 12N\text{ B}$
- **Workspace ($N = 0$)**: $0\text{ B}$
- **Workspace ($N > 0$, without per-resonator diag)**: $W + 8N\text{ B}$
- **Workspace ($N > 0$, with per-resonator diag)**: $W + 12N\text{ B}$

---

## 5. Worked Sizing Examples (Library RAM Only)

> These numbers cover **library objects and buffers only** — do not confuse them with benchmark harness buffers (`benchmarks/`).

| Scenario | Host 64-bit | ESP-IDF 32-bit | Zephyr ARM 32-bit |
|---|---:|---:|---:|
| **1. Pure PID (`N = 0`)**: 1 model + 1 instance, no workspace | `240 B` | `200 B` | `188 B` |
| **2. Pure PR (`N = 1`, no per-res diag)**: 1 model + 1 inst + 1 ws | `312 B` | `260 B` | `248 B` |
| **3. PIDR (`N = 4`, with per-res diag)**: 1 model + 1 inst + 1 ws | `488 B` | `436 B` | `424 B` |
| **4. 3-phase PIDR (`N = 4`, no diag), 1 shared model + 3 instances + 3 workspaces** | `784 B` | `668 B` | `656 B` |
| **5. 3-phase PIDR (`N = 4`, no diag), 1 shared model + 3 instances + 1 serialized shared workspace** | `672 B` | `580 B` | `568 B` |
