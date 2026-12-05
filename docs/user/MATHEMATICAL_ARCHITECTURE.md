# Mathematical Architecture

This document describes the exact discrete-time equations implemented in `embedded_pidr`. Every symbol below corresponds directly to the fields and operations in `src/pidr_prepare.c`, `src/pidr_pid_core.c`, `src/pidr_resonator_core.c`, `src/pidr_anti_windup.c`, and `src/pidr_update.c`.

---

## 1. Unified PIDR Controller Structure

![Unified PIDR Controller Block Diagram](images/pidr_block_diagram.svg)

At sample $k$ with reference $r[k]$ and measurement $y[k]$, the common error is:

$$e[k] = r[k] - y[k]$$

The unsaturated control command is the global sum of all active actions:

$$v[k] = \left(\left(u_P[k] + u_I[k]\right) + u_D[k]\right) + \sum_{j=0}^{N-1} u_{R,j}[k]$$

A single global saturation stage produces the commanded controller output:

$$u_{\text{sat}}[k] = \operatorname{clamp}(v[k], u_{\min}, u_{\max}), \quad \Delta u_{\text{sat}}[k] = u_{\text{sat}}[k] - v[k]$$

---

## 2. PID Core

- **Proportional**: $u_P[k] = K_p \cdot e[k]$ (single common proportional term shared across PID and PR).
- **Integral (rectangular Euler)**:
  - Fixed interval ($T_s = 1/f_s$, precomputed `ki_dt = (float)((double)ki * dt)`):
    $$u_I[k] = I[k-1] + \text{ki\_dt} \cdot e[k]$$
  - Variable interval (`pidr_update_variable_dt`, $N = 0$ only):
    $$u_I[k] = I[k-1] + \begin{cases} K_i \cdot e[k] \cdot dt_s & \text{if } \text{valid\_dt} \\ 0 & \text{otherwise} \end{cases}$$
    where $\text{valid\_dt} = (dt_s > 0) \land (\text{maximum\_dt\_s} == 0 \lor dt_s < \text{maximum\_dt\_s})$.
- **Filtered Derivative (first-order low-pass, skipped on the first sample when `previous_input_valid == false`)**:
  - Signal differentiated:
    - `PIDR_DERIVATIVE_ON_ERROR`: $d_{\text{raw}} = (e[k] - e[k-1]) / dt$, sign $= +1$.
    - `PIDR_DERIVATIVE_ON_MEASUREMENT`: $d_{\text{raw}} = (y[k] - y[k-1]) / dt$, sign $= -1$.
  - Filter coefficient ($\tau_d = 0 \Rightarrow \alpha_d = 1$):
    $$\alpha_d = \frac{dt}{\tau_d + dt}, \quad d_f[k] = d_f[k-1] + \alpha_d \left(d_{\text{raw}} - d_f[k-1]\right)$$
  - Contribution: $u_D[k] = \text{sign} \cdot K_d \cdot d_f[k]$ (fixed mode precomputes `kd_signed` and `derivative_alpha` in `double`).
  - When `valid_dt == false` in variable-dt mode, $I$ and $d_f$ are retained unchanged while $u_P$, output, and input history are updated and `last_dt_valid = false`.

---

## 3. Incremental SOGI-Tustin Resonant Core

![Incremental SOGI-Tustin Resonator Realization](images/sogi_tustin_incremental.svg)

### 3.1. Continuous-Time Model and SOGI State-Space

Each resonant branch $j \in \{0, \dots, N-1\}$ implements a damped resonant transfer function with center frequency $\omega_j = 2\pi f_j$, damping $\omega_{c,j} = 2\pi f_{c,j}$, gain $K_{r,j} \ge 0$, and optional phase lead $\phi_j$:

$$R_j(s) = \frac{2 K_{r,j} \omega_{c,j} (s \cos\phi_j - \omega_j \sin\phi_j)}{s^2 + 2 \omega_{c,j} s + \omega_j^2}$$

Using output-scaled Second-Order Generalized Integrator (SOGI) states $(p_j, q_j)$:

$$\dot{q}_j = \omega_j p_j, \quad \dot{p}_j = -\omega_j q_j - 2\omega_{c,j} p_j + 2\omega_{c,j} K_{r,j} e, \quad u_{R,j} = \cos(\phi_j)\, p_j - \sin(\phi_j)\, q_j$$

### 3.2. Double-Precision Tustin Discretization with Prewarping (`pidr_prepare`)

All transcendental functions and divisions are executed exclusively in `double` during `pidr_prepare()` with individual frequency prewarping:

$$g_j = \tan\!\left(\frac{\pi f_j}{f_s}\right), \quad c_j = \frac{2 f_{c,j}}{f_j} g_j, \quad d_j = 1 + c_j + g_j^2$$

$$k_{1,j} = -\frac{2(c_j + g_j^2)}{d_j}, \quad k_{2,j} = -\frac{2 g_j}{d_j}, \quad k_{e,j} = \frac{K_{r,j} c_j}{d_j}$$

$$c_{p,j} = \begin{cases} 1 & \text{if } \phi_j = 0 \\ \cos(\phi_j) & \text{otherwise} \end{cases}, \qquad c_{q,j} = \begin{cases} 0 & \text{if } \phi_j = 0 \\ -\sin(\phi_j) & \text{otherwise} \end{cases}$$

$$\text{track\_p}_j = w_{R,j} c_{p,j}, \qquad \text{track\_q}_j = w_{R,j} c_{q,j}$$

Only after computing all 8 parameters in `double` are they quantized to `float` in `pidr_resonator_coeff_t`.

### 3.3. Why Incremental Form Matters at High $f_s / f_j$

In a direct 2×2 state transition matrix or Direct Form I/II biquad, diagonal entries approach $1 - \epsilon$ as $f_s / f_j$ grows (e.g., 60 Hz at 20–100 kHz). In 32-bit IEEE 754 `float` (24-bit mantissa), storing $1 - \epsilon$ discards the least significant bits of $\epsilon$, degrading steady-state accuracy and pushing quantized poles onto or outside the unit circle.

The **incremental SOGI-Tustin** form stores $k_1 = a_{pp} - 1$ directly as a small number with full 24-bit mantissa precision and computes $\Delta p$ via fused multiply-add (`fmaf()`), preserving both pole placement and steady-state accuracy across high $f_s / f_j$ ratios.

### 3.4. Periodic Execution in `float` with FMA (`src/pidr_resonator_core.c`)

Given shared trapezoidal error sum $\text{input} = e[k] + e[k-1]$:

$$\Delta p_j = \operatorname{fmaf}\!\left(k_{1,j}, p_{j,\text{prev}}, \operatorname{fmaf}(k_{2,j}, q_{j,\text{prev}}, k_{e,j} \cdot \text{input})\right)$$

$$p_{j,\text{new}} = p_{j,\text{prev}} + \Delta p_j$$

$$q_{j,\text{new}} = \operatorname{fmaf}\!\left(g_j, p_{j,\text{new}} + p_{j,\text{prev}}, q_{j,\text{prev}}\right)$$

Phase-compensation dispatch is hoisted outside the resonator loop:
- **No phase (`!phase_compensated`)**: $u_{R,j}[k] = p_{j,\text{new}}$ (zero extra multiplications).
- **With phase (`phase_compensated`)**: $u_{R,j}[k] = \operatorname{fmaf}(c_{p,j}, p_{j,\text{new}}, c_{q,j} \cdot q_{j,\text{new}})$.

### 3.5. Post-Quantization Strict Jury Stability Validation

After quantizing `(k1, k2, g)` to `float`, `pidr_prepare()` evaluates the strict 2nd-order Jury stability criteria in `double` directly on the quantized `float` coefficients:

$$g_j k_{2,j} - k_{1,j} > 0 \;\land\; -2 g_j k_{2,j} > 0 \;\land\; 4 + 2 k_{1,j} > 0$$

If any branch violates these inequalities (for example due to `float` underflow at extreme $f_s / f_j$ and tiny damping), `pidr_prepare()` returns `PIDR_ERR_UNSTABLE` without modifying `*model` or `coeffs[]`.

> **Important Distinction**: The Jury check verifies **open-loop stability of each isolated discrete resonator branch** after `float` quantization. It does **not** guarantee closed-loop stability of the complete controller coupled to a specific physical plant, which depends on plant dynamics, delays, phase margins, and controller tuning.
