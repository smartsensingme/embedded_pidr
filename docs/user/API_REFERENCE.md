# Complete API Reference (`embedded_pidr.h`)

This reference documents every public type, macro, and function exposed by [`include/embedded_pidr.h`](../../include/embedded_pidr.h) in `embedded_pidr v0.1.0`. Optional HTML documentation can also be generated via `doxygen Doxyfile`.

---

## 1. Controller Lifecycle

1. **Configuration**: Populate `pidr_config_t` (and optionally `pidr_resonator_config_t[]`, directly or via `pidr_make_harmonics()`).
2. **Model Preparation (Flash)**: Call `pidr_prepare(&model, &cfg, &model_storage)` (pass `NULL` storage when `resonator_count == 0`).
3. **Buffer Association & Instance Initialization (Flash)**: Call `pidr_init(&ctrl, &model, &inst_storage, &workspace)` (both `NULL` when `N == 0`). Optionally attach/reattach a shared workspace via `pidr_attach_workspace()`.
4. **Periodic Real-Time Update (Hot Path)**: Call `pidr_update()` (fixed interval) or `pidr_update_variable_dt()` (variable `dt_s`, pure PID `N == 0` only).
5. **Optional External Tracking (Hot Path)**: Call `pidr_apply_tracking()` or `pidr_get_sample_id()` + `pidr_apply_tracking_for_sample()`.
6. **On-Demand Diagnostics (Flash)**: Call `pidr_get_diagnostics()` to inspect scalar and optional per-resonator snapshots.
7. **Reset or Invalidation (Flash)**: Call `pidr_reset()` to zero states, or `pidr_invalidate_controller()` / `pidr_invalidate_model()` before reclaiming backing buffers.

## 2. Responsibilities & Concurrency Contract

- **Immutable Model (`pidr_model_t`)**: Read-only after `pidr_prepare()`. May be shared concurrently across multiple `pidr_controller_t` instances and must outlive all of them.
- **Mutable Instance (`pidr_controller_t`)**: Owned by a single serialized execution context. **The library provides no internal mutexes, locks, or ISR synchronization.**
- **Transactional Workspace (`pidr_workspace_t`)**: Scratchpad for `N > 0`. May be shared across multiple instances **only** under strictly serialized, non-overlapping access.
- **Diagnostics (`pidr_diagnostics_t`)**: Pre-anti-windup snapshot of the last committed sample.
- **Buffer Aliasing**: Exact base-pointer aliasing is rejected at runtime (`PIDR_ERR_INVALID_ARG`). Non-overlapping distinct caller buffers are a mandatory C99 contract.

---

## 3. Public Enumerations (6)

| Enum | Values | Description |
|---|---|---|
| `pidr_err_t` | `PIDR_OK` (`0`), `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_INSUFFICIENT_CAPACITY`, `PIDR_ERR_UNSTABLE`, `PIDR_ERR_NUMERIC`, `PIDR_ERR_UNSUPPORTED` | Framework-independent status codes. |
| `pidr_derivative_source_t` | `PIDR_DERIVATIVE_ON_ERROR` (`0`), `PIDR_DERIVATIVE_ON_MEASUREMENT` | Signal differentiated by the D term. |
| `pidr_timing_mode_t` | `PIDR_TIMING_FIXED` (`0`), `PIDR_TIMING_VARIABLE` | Fixed `Ts = 1/fs` (required if `N > 0`) or variable `dt_s` (`N == 0` only). |
| `pidr_anti_windup_mode_t` | `PIDR_AW_EXPONENTIAL` (`0`), `PIDR_AW_EULER_LEGACY` | Default post-sample exponential (`N >= 0`), or legacy pure-PID Euler (`N == 0` only; recomposes output; rejects external tracking). |
| `pidr_aw_weight_mode_t` | `PIDR_AW_WEIGHTS_AUTO` (`0`), `PIDR_AW_WEIGHTS_EXPLICIT` | Automatic hierarchical distribution or caller-supplied normalized weights. |
| `pidr_exec_path_t` | `PIDR_PATH_NONE`, `PIDR_PATH_P`, `PIDR_PATH_PI`, `PIDR_PATH_PID`, `PIDR_PATH_PR_NO_PHASE`, `PIDR_PATH_PR_PHASE`, `PIDR_PATH_PIDR_NO_PHASE`, `PIDR_PATH_PIDR_PHASE` | Specialized execution path selected during `pidr_prepare()`. |

---

## 4. Public Structures (10) and Macro (1)

| Symbol | Role |
|---|---|
| `pidr_resonator_config_t` | Continuous-time resonator parameters: `frequency_hz` (Hz), `kr` (dimensionless), `damping_hz` (Hz), `phase_lead_rad` (rad), `aw_weight` (dimensionless). |
| `pidr_config_t` | Full controller config: `sample_rate_hz` (Hz), `kp`, `ki` (1/s), `kd` (s), `derivative_filter_tau_s` (s), `output_min`, `output_max`, `anti_windup_tracking_time_s` (s), `maximum_dt_s` (s), `aw_weight_i`, `resonators`, `resonator_count`, and mode enums. |
| `pidr_resonator_coeff_t` | Prepared 8-float incremental SOGI-Tustin coefficients (`k1, k2, ke, g, cp, cq, track_p, track_q`; `32 B`). |
| `pidr_resonator_state_t` | Output-scaled state pair `(p, q)` (`8 B`). |
| `pidr_model_storage_t` | Caller buffer descriptor `{ coeffs, capacity }` for `pidr_prepare()` (`NULL` if `N == 0`). |
| `pidr_instance_storage_t` | Caller buffer descriptor `{ states, state_capacity, diag_resonator_outputs, diag_capacity }` (`NULL` if `N == 0`; `diag_resonator_outputs` optional even when `N > 0`). |
| `pidr_workspace_t` | Scratchpad descriptor `{ candidate_states, candidate_outputs, capacity }` (`NULL` if `N == 0`; `candidate_outputs` required only if `diag_resonator_outputs != NULL`). |
| `pidr_model_t` | Immutable prepared model (`prepared == true` when valid). Treat all fields as read-only after `pidr_prepare()`. |
| `pidr_diagnostics_t` | Scalar pre-AW snapshot: `error`, `proportional`, `integral`, `derivative`, `resonant_total`, `unsaturated_output`, `output`, `saturation_error`, `aw_correction`, `external_tracking_residual`, `sample_id`, `saturated`, `last_dt_valid`, `external_tracking_applied`. |
| `pidr_controller_t` | Mutable controller instance holding scalar states (`integral_state`, `filtered_derivative`, `previous_error`, `previous_measurement`), `diagnostics`, `sample_id`, lifecycle flags, and borrowed pointers. |
| `PIDR_DECLARE_RESONATOR_BUFFERS(prefix, count)` | Convenience macro declaring static typed arrays and descriptors (`<prefix>_model_storage`, `<prefix>_instance_storage`, `<prefix>_workspace`) for `count > 0` resonators. |

---

## 5. Public Functions (14)

### 5.1. Preparation and Lifecycle (Flash Context)

#### `pidr_prepare`
```c
pidr_err_t pidr_prepare(pidr_model_t *model,
                        const pidr_config_t *config,
                        const pidr_model_storage_t *storage);
```
- **Purpose**: Validates continuous-time configuration, computes all coefficients in `double`, quantizes to `float`, and validates post-quantization Jury stability.
- **Units**: `sample_rate_hz`, `frequency_hz`, `damping_hz` in Hz; `derivative_filter_tau_s`, `anti_windup_tracking_time_s`, `maximum_dt_s` in s; `phase_lead_rad` in rad.
- **Memory**: `0 B` preparation workspace (two-pass). `storage` may be `NULL` if `resonator_count == 0`; otherwise `storage->coeffs != NULL` and `storage->capacity >= resonator_count`.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INSUFFICIENT_CAPACITY`, `PIDR_ERR_UNSTABLE`, `PIDR_ERR_NUMERIC`, `PIDR_ERR_UNSUPPORTED` (e.g., `N > 0` with `PIDR_TIMING_VARIABLE` or `PIDR_AW_EULER_LEGACY`).
- **Transactional guarantee**: Any failure leaves `*model` and `storage->coeffs[]` completely unchanged.

#### `pidr_validate_model`
```c
pidr_err_t pidr_validate_model(const pidr_model_t *model);
```
- **Purpose**: Verifies structural integrity of a prepared model (`model != NULL`, `prepared == true`, valid limits, capacities, and coefficients).
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`. Does not mutate `*model`.

#### `pidr_invalidate_model`
```c
pidr_err_t pidr_invalidate_model(pidr_model_t *model);
```
- **Purpose**: Marks `model->prepared = false` and clears internal references before reclaiming memory. Caller must ensure no active `pidr_controller_t` references `model`.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`.

#### `pidr_init`
```c
pidr_err_t pidr_init(pidr_controller_t *controller,
                     const pidr_model_t *model,
                     const pidr_instance_storage_t *storage,
                     pidr_workspace_t *workspace);
```
- **Purpose**: Initializes an independent controller instance bound to `model`, zeroing all dynamic states, diagnostics, and `sample_id`.
- **Memory**: Both `storage` and `workspace` may be `NULL` when `model->resonator_count == 0`. When `N > 0`, `storage->states` requires `state_capacity >= N`; `workspace` may be `NULL` at `init` time if attached later via `pidr_attach_workspace()` before the first update.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_INSUFFICIENT_CAPACITY`.
- **Transactional guarantee**: Failure leaves `*controller` and caller buffers unchanged.

#### `pidr_attach_workspace`
```c
pidr_err_t pidr_attach_workspace(pidr_controller_t *controller,
                                 pidr_workspace_t *workspace);
```
- **Purpose**: Attaches or replaces the transactional workspace bound to `controller` (enables serialized workspace sharing across instances). Passing `NULL` detaches.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_INSUFFICIENT_CAPACITY`.
- **Transactional guarantee**: Failure leaves the previously attached workspace unchanged.

#### `pidr_reset`
```c
pidr_err_t pidr_reset(pidr_controller_t *controller);
```
- **Purpose**: Resets all dynamic states, diagnostics, tracking flags, and `sample_id` to `0`, keeping the bound model, storage, and workspace.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`.

#### `pidr_invalidate_controller`
```c
pidr_err_t pidr_invalidate_controller(pidr_controller_t *controller);
```
- **Purpose**: Marks `controller->initialized = false` and clears borrowed pointers prior to reclaiming storage.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`.

#### `pidr_make_harmonics`
```c
pidr_err_t pidr_make_harmonics(pidr_resonator_config_t *destination,
                               size_t count,
                               float fundamental_hz,
                               const unsigned *orders,
                               const float *kr,
                               const float *damping_hz,
                               const float *phase_lead_rad,
                               const float *aw_weight);
```
- **Purpose**: Populates `destination[0..count-1]` with `frequency_hz = fundamental_hz * orders[j]`. Optional `phase_lead_rad` and `aw_weight` may be `NULL` (defaulting to `0.0f`).
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`.
- **Transactional guarantee**: Two-pass validation leaves `destination` unchanged on error.

---

### 5.2. Real-Time Execution and Tracking (Relocatable Hot Path)

#### `pidr_update`
```c
pidr_err_t pidr_update(pidr_controller_t *controller,
                       float reference,
                       float measurement,
                       float *output);
```
- **Purpose**: Executes one fixed-interval control step (`PIDR_TIMING_FIXED`), applies global saturation and internal anti-windup, increments `sample_id`, and writes `*output`.
- **Preconditions**: `controller` initialized, `model->timing_mode == PIDR_TIMING_FIXED`, valid workspace attached if `N > 0`, finite `reference` and `measurement`, `output != NULL`.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_UNSUPPORTED`, `PIDR_ERR_NUMERIC`.
- **Transactional guarantee**: Any failure leaves all states, diagnostics, `sample_id`, and `*output` unchanged (no automatic reset).

#### `pidr_update_variable_dt`
```c
pidr_err_t pidr_update_variable_dt(pidr_controller_t *controller,
                                   float reference,
                                   float measurement,
                                   float dt_s,
                                   float *output);
```
- **Purpose**: Executes one variable-interval PID step (`PIDR_TIMING_VARIABLE`, `N == 0` only).
- **Invalid `dt_s` behavior**: If `dt_s <= 0` or (`maximum_dt_s > 0 && dt_s >= maximum_dt_s`), retains dynamic I and filtered-D states, updates P and output, and sets `diagnostics.last_dt_valid = false`.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_UNSUPPORTED`, `PIDR_ERR_NUMERIC`.
- **Transactional guarantee**: Failure leaves all states and `*output` unchanged.

#### `pidr_apply_tracking`
```c
pidr_err_t pidr_apply_tracking(pidr_controller_t *controller,
                               float actual_output);
```
- **Purpose**: Applies optional external tracking using residual `actual_output - u_sat` to the most recently committed sample.
- **Contracts**: `actual_output` is **not** clamped automatically. Allowed at most once successfully per sample (`PIDR_ERR_INVALID_STATE` on duplicate). Rejected with `PIDR_ERR_UNSUPPORTED` in `PIDR_AW_EULER_LEGACY`. Failed calls leave all state unchanged and may be retried.
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_UNSUPPORTED`, `PIDR_ERR_NUMERIC`.

#### `pidr_get_sample_id`
```c
uint32_t pidr_get_sample_id(const pidr_controller_t *controller);
```
- **Purpose**: Returns the monotonic `uint32_t` sample identifier of the latest committed update (`0` if `NULL`, uninitialized, or before the first update / after `pidr_reset()`). Skips `0` on `uint32_t` wrap-around (`0xFFFFFFFF -> 1`).

#### `pidr_apply_tracking_for_sample`
```c
pidr_err_t pidr_apply_tracking_for_sample(pidr_controller_t *controller,
                                          uint32_t sample_id,
                                          float actual_output);
```
- **Purpose**: Same as `pidr_apply_tracking()`, but first verifies `sample_id != 0 && sample_id == controller->sample_id`, rejecting delayed, out-of-order, or post-reset calls with `PIDR_ERR_INVALID_STATE` without mutating state.

---

### 5.3. Diagnostics (Flash / Task Context)

#### `pidr_get_diagnostics`
```c
pidr_err_t pidr_get_diagnostics(const pidr_controller_t *controller,
                                pidr_diagnostics_t *diagnostics,
                                float *resonator_outputs,
                                size_t resonator_capacity);
```
- **Purpose**: Copies scalar diagnostics into `*diagnostics` and, if `resonator_outputs != NULL`, copies per-resonator pre-AW contributions (`resonator_capacity >= N` and permanent `diag_resonator_outputs` configured at `pidr_init()`).
- **Returns**: `PIDR_OK`, `PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_INSUFFICIENT_CAPACITY`, `PIDR_ERR_UNSUPPORTED`.
- **Transactional guarantee**: Failure leaves `*diagnostics` and `resonator_outputs[]` unchanged.
