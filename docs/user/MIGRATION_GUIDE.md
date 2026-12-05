# Migration Guide (`esp_pid`, `esp_pr`, `esp_anti_windup` -> `embedded_pidr`)

`embedded_pidr` unifies the mathematical formulations of `esp_pid` (`6f0e509`), `esp_pr` (`9203077`), and `esp_anti_windup` (`ba7b730`) into a single framework-independent ISO C99 library.

> **Important Distinction**: `embedded_pidr` preserves **mathematical compatibility** (exact 0-ULP SOGI-Tustin parity with `esp_pr` and controlled equivalence with `esp_pid`/`esp_anti_windup`), **not drop-in API compatibility**. Application code must be updated to use the new `pidr_` API and caller-owned memory model.

---

## 1. Key Architectural Differences

| Aspect | Legacy (`esp_pid`, `esp_pr`, `esp_anti_windup`) | `embedded_pidr v0.1.0` |
|---|---|---|
| **Headers & Error Codes** | `esp_err_t`, `IRAM_ATTR`, ESP-IDF only | `pidr_err_t`, pure ISO C99, external relocation |
| **Model vs. Instance** | `esp_pid`: single struct; `esp_pr`: fixed 16-branch model | Immutable shareable `pidr_model_t` + mutable `pidr_controller_t` + `pidr_workspace_t` |
| **Resonator Limit** | `ESP_PR_MAX_RESONATORS = 16` fixed | Arbitrary `N >= 0` (`size_t`); `N == 0` needs zero resonator RAM |
| **Saturation & AW** | Separate loops or `esp_anti_windup` coordinator (max 8 participants) | Single common P, single global saturation, centralized post-sample exponential AW |
| **PID Anti-Windup** | `esp_pid` uses linear Euler `dt/Tt` + same-sample output recomposition | Default: post-sample exponential `-expm1(-Ts/Tt)`; opt-in `PIDR_AW_EULER_LEGACY` for `N == 0` |
| **External Tracking** | `EXTERNAL` mode disabling internal AW; mandatory 1:1 raw increment call | Optional `pidr_apply_tracking(&ctrl, actual_output)` using residual `actual - u_sat` |
| **Failure Recovery** | `esp_anti_windup` resets all participants on error | Transactional preservation of all prior state (no automatic reset) |

---

## 2. Migrating from `esp_pid`

1. Populate `pidr_config_t` with `.resonators = NULL`, `.resonator_count = 0U`.
2. Call `pidr_prepare(&model, &cfg, NULL)` once, then `pidr_init(&ctrl, &model, NULL, NULL)`.
3. Call `pidr_update(&ctrl, ref, meas, &out)` (fixed `Ts`) or `pidr_update_variable_dt(&ctrl, ref, meas, dt_s, &out)` (`PIDR_TIMING_VARIABLE`).
4. **Deliberate difference**: Default `PIDR_AW_EXPONENTIAL` uses $-\operatorname{expm1}(-T_s/T_t)$ post-sample instead of `esp_pid`'s linear Euler `dt/Tt` with same-sample output recomposition. If strict legacy `esp_pid` AW behavior is required for `N == 0`, set `.anti_windup_mode = PIDR_AW_EULER_LEGACY` (note: external tracking is disallowed in legacy mode).

---

## 3. Migrating from `esp_pr` (`9203077`)

1. Allocate typed resonator buffers for your exact `N` (e.g., `PIDR_DECLARE_RESONATOR_BUFFERS(pr, N);`) instead of fixed 16-slot arrays.
2. Convert `esp_pr_make_harmonics()` to `pidr_make_harmonics(dest, count, f0, orders, kr, damping_hz, phase_lead_rad, NULL)`.
3. Set `cfg.ki = 0.0f`, `cfg.kd = 0.0f`, `cfg.aw_weight_mode = PIDR_AW_WEIGHTS_AUTO` (automatically reproduces `esp_pr`'s `kr_j / sum(kr)` weight distribution).
4. Call `pidr_prepare(&model, &cfg, &pr_model_storage)` and `pidr_init(&ctrl, &model, &pr_instance_storage, &pr_workspace)`.
5. Numerical coefficients, states, and outputs match `esp_pr` (`9203077`) to **0 ULP** under identical compiler/FMA settings.

---

## 4. Migrating from `esp_pid + esp_pr + esp_anti_windup`

Replace the three separate objects and coordinator with a single `embedded_pidr` instance:
- Combine `kp` (single common proportional gain — do not double-count `kp` from both `esp_pid` and `esp_pr`), `ki`, `kd`, and `resonators[0..N-1]` into one `pidr_config_t`.
- `PIDR_AW_WEIGHTS_AUTO` assigns `w_I = 0.5` and `sum(w_R) = 0.5` (matching a 1:1 `esp_anti_windup` split between PID and PR), or use `PIDR_AW_WEIGHTS_EXPLICIT` for custom weights.
- Replace raw `esp_anti_windup` external actuator feedback with optional `pidr_apply_tracking(&ctrl, actual_output)` or `pidr_apply_tracking_for_sample(&ctrl, sid, actual_output)`.
- Handle errors explicitly in the application: `embedded_pidr` never auto-resets states on error.
