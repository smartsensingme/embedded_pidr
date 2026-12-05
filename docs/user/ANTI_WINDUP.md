# Centralized Internal Anti-Windup Guide

When the unsaturated command $v[k]$ exceeds $[u_{\min}, u_{\max}]$, dynamic states (the integrator and resonant states) continue accumulating error if left uncorrected, causing overshoot and slow recovery (**windup**). `embedded_pidr` solves this with a single global saturation stage and centralized back-calculation.

---

## 1. Exponential Back-Calculation Law (Default: `PIDR_AW_EXPONENTIAL`)

The saturation residual is:

$$\Delta u_{\text{sat}}[k] = u_{\text{sat}}[k] - v[k]$$

Given tracking time constant $T_t > 0$ (`anti_windup_tracking_time_s`), the back-calculation gain is:

$$\alpha_{aw} = 1 - e^{-T_s / T_t} = -\operatorname{expm1}\!\left(-\frac{T_s}{T_t}\right)$$

- In **fixed-interval mode**, $\alpha_{aw}$ is precomputed once in `double` during `pidr_prepare()` and stored as `float` (zero transcendentals in `pidr_update()`).
- In **variable-interval mode** (`N == 0`), $\alpha_{aw} = -\operatorname{expm1f}(-dt_s / T_t)$ is computed only when needed.
- $\alpha_{aw} \in [0, 1)$ is strictly bounded even when $T_t \ll T_s$, preventing over-correction oscillations.

The internal anti-windup correction is:

$$\delta_{\text{int}}[k] = \alpha_{aw}\,(u_{\text{sat}}[k] - v[k])$$

### Post-Sample Temporal Convention

In `PIDR_AW_EXPONENTIAL`, $\delta_{\text{int}}[k]$ is applied **after** computing $u_{\text{sat}}[k]$:
- The output returned for sample $k$ remains $u_{\text{sat}}[k]$.
- `pidr_diagnostics_t` (`integral`, `resonant_total`, and optional `diag_resonator_outputs[]`) records the **pre-AW** term contributions so their sum equals `unsaturated_output` ($v[k]$).
- The corrected dynamic states take effect starting at sample $k+1$ and are stored in `controller->integral_state` and `controller->states[]`.
- **Zero-correction fast path**: when $\delta_{\text{int}}[k] = 0$ (unsaturated or $T_t = 0$), the resonator correction loop is skipped completely.

---

## 2. State Distribution and Orthogonal Resonator Projection

Correction is applied **only** to eligible dynamic states — **never** to P or D:

- **Integrator** (if $K_i \neq 0$ and $w_I > 0$):
  $$I[k] \leftarrow \operatorname{fmaf}(w_I, \delta_{\text{int}}[k], I[k])$$
- **Resonator branch $j$** (if $K_{r,j} > 0$ and $w_{R,j} > 0$):
  - Without phase compensation (`!phase_compensated`):
    $$p_j[k] \leftarrow \operatorname{fmaf}(\text{track\_p}_j, \delta_{\text{int}}[k], p_j[k]), \quad q_j[k] \text{ unchanged}$$
  - With phase compensation (`phase_compensated`):
    $$p_j[k] \leftarrow \operatorname{fmaf}(\text{track\_p}_j, \delta_{\text{int}}[k], p_j[k]), \quad q_j[k] \leftarrow \operatorname{fmaf}(\text{track\_q}_j, \delta_{\text{int}}[k], q_j[k])$$
    where $\text{track\_p}_j = w_{R,j}\cos\phi_j$ and $\text{track\_q}_j = -w_{R,j}\sin\phi_j$. Because $\cos^2\phi_j + \sin^2\phi_j = 1$, this orthogonal projection produces an exact output shift $\Delta u_{R,j} = w_{R,j}\,\delta_{\text{int}}[k]$ with minimum state norm change, satisfying $\Delta I + \sum_j \Delta u_{R,j} = \delta_{\text{int}}[k]$.

---

## 3. Weight Policies and Branch Eligibility

Only the integrator when $K_i \neq 0$ and resonators with $K_{r,j} > 0$ are **eligible**.

### Automatic Hierarchical Policy (`PIDR_AW_WEIGHTS_AUTO = 0`, Default)

| Active Dynamic Actions | Resulting Normalized Weights |
|---|---|
| Pure PID ($K_i \neq 0$, no active resonators) | $w_I = 1$ |
| Pure PR ($K_i = 0$, $\sum K_r > 0$) | $w_{R,j} = K_{r,j} / \sum_m K_{r,m}$ (matches `esp_pr`) |
| Unified PIDR ($K_i \neq 0$, $\sum K_r > 0$) | $w_I = 0.5$, $\;w_{R,j} = 0.5 \cdot K_{r,j} / \sum_m K_{r,m}$ |

> **Important**: The 50% / 50% automatic split between the integral action and the resonant bank in PIDR is a **scale-invariant default policy** (preventing integrator dilution as $N$ grows), **not** a universally optimal choice for every plant or disturbance profile.

#### Quantitative Example (`AUTO`)

For a PIDR controller with $K_i = 30$ and four harmonics $K_r = [20, 12, 8, 5]$ ($\sum K_r = 45$):
- $w_I = 0.5000$
- $w_{R,0} = 0.5 \times 20/45 = 0.2222$
- $w_{R,1} = 0.5 \times 12/45 = 0.1333$
- $w_{R,2} = 0.5 \times 8/45 = 0.0889$
- $w_{R,3} = 0.5 \times 5/45 = 0.0556$
- Total: $0.5000 + 0.2222 + 0.1333 + 0.0889 + 0.0556 = 1.0000$.

### Explicit Weight Policy (`PIDR_AW_WEIGHTS_EXPLICIT`)

- Caller supplies nonnegative `cfg.aw_weight_i` and `cfg.resonators[j].aw_weight`.
- Normalized jointly in `double` during `pidr_prepare()` (scale-invariant: `[2, 1, 1]` and `[0.5, 0.25, 0.25]` yield identical normalized weights).
- Setting a branch weight to `0.0f` explicitly excludes that branch from correction.
- Setting **all** weights to `0.0f` disables state correction while keeping global saturation active (never falls back silently to `AUTO`).
- Assigning a positive weight to an inactive action ($K_i = 0$ or $K_{r,j} = 0$) is rejected with `PIDR_ERR_INVALID_ARG`.

### Disabling Anti-Windup

Set `anti_windup_tracking_time_s = 0.0f` (or all explicit weights to `0.0f` under `PIDR_AW_WEIGHTS_EXPLICIT`). Global saturation `[output_min, output_max]` remains active.

---

## 4. Legacy Pure-PID Mode (`PIDR_AW_EULER_LEGACY`)

Provided exclusively for backward compatibility with `esp_pid`:
- Allowed **only** when `resonator_count == 0` (`pidr_prepare()` returns `PIDR_ERR_UNSUPPORTED` if `N > 0`).
- Uses linear Euler factor `dt_s / T_t` (unclamped) and **recomposes** `unsaturated_output` and `output` within the same sample.
- Rejects `pidr_apply_tracking()` and `pidr_apply_tracking_for_sample()` with `PIDR_ERR_UNSUPPORTED`.

---

## 5. Known Limitations

- **Internal state cancellation**: Global anti-windup responds only to the net residual $u_{\text{sat}} - v$. If two internal states (e.g., an integrator and a resonator, or two resonators) grow with opposite signs and cancel each other so that $|v| < u_{\max}$, no global saturation residual is generated.
- **Closed-loop stability**: Anti-windup mitigates windup transients but does **not** guarantee global stability for arbitrary plants, delays, or tunings.
