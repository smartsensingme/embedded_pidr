# External Actuator Tracking Guide

In real control loops, the actuator often applies an effective output $u_{\text{actual}}[k]$ that differs from the controller's saturated command $u_{\text{sat}}[k]$. External tracking feeds this additional discrepancy back into the controller's dynamic states.

---

## 1. Residual Formulation

`pidr_update()` already applies internal anti-windup for the internal saturation discrepancy $u_{\text{sat}}[k] - v[k]$. External tracking therefore operates exclusively on the **additional external residual**:

$$\Delta u_{\text{ext}}[k] = u_{\text{actual}}[k] - u_{\text{sat}}[k]$$

$$\delta_{\text{ext}}[k] = \alpha_{aw}\,(u_{\text{actual}}[k] - u_{\text{sat}}[k])$$

**Why $u_{\text{sat}}[k]$ instead of $v[k]$?**
Because $\delta_{\text{int}} + \delta_{\text{ext}} = \alpha_{aw}(u_{\text{sat}} - v) + \alpha_{aw}(u_{\text{actual}} - u_{\text{sat}}) = \alpha_{aw}(u_{\text{actual}} - v)$. Using $u_{\text{sat}}$ avoids double-correcting the internal saturation already handled during `pidr_update()`.

---

## 2. Typical Use Cases

1. **Dynamic voltage/current limits**: e.g., DC-bus voltage droop or temperature-derated current ceiling narrower than `[output_min, output_max]`.
2. **Actuator slew-rate limiting**: rate limiter between controller output and PWM/DAC.
3. **Actuator quantization**: coarse PWM/DAC or discrete tap-changer steps.
4. **Cascade control**: outer-loop controller tracking the saturated or clamped inner-loop reference.
5. **Bumpless manual-to-auto / override**: feeding the active override command back into the standby controller.

---

## 3. Simple vs. Sample-ID Guarded APIs

### Simple API (Synchronous Loop)

```c
float cmd_u = 0.0f;
if (pidr_update(&ctrl, ref, meas, &cmd_u) == PIDR_OK) {
    float actual_u = apply_actuator_limits(cmd_u);
    (void)pidr_apply_tracking(&ctrl, actual_u);
}
```

### Sample-ID Guarded API (Pipeline / Asynchronous Feedback)

```c
float cmd_u = 0.0f;
if (pidr_update(&ctrl, ref, meas, &cmd_u) == PIDR_OK) {
    uint32_t sid = pidr_get_sample_id(&ctrl);
    float actual_u = apply_actuator_limits(cmd_u);
    pidr_err_t tr = pidr_apply_tracking_for_sample(&ctrl, sid, actual_u);
    /* Returns PIDR_ERR_INVALID_STATE if a newer update already occurred */
}
```

---

## 4. Behavioral Contracts and Edge Cases

| Scenario | Guaranteed Behavior |
|---|---|
| **Tracking omitted** | Completely optional; the next `pidr_update()` executes normally without error. |
| **Duplicate call in same sample** | Rejected with `PIDR_ERR_INVALID_STATE` after one successful call; no state mutation. |
| **Retry after failure** | A failed call (e.g., `NaN`/`Inf`, overflow, invalid `sample_id`) leaves all state unchanged and does **not** consume the sample's tracking slot, allowing retry with a valid value. |
| **Delayed / out-of-order call** | `pidr_apply_tracking_for_sample()` rejects `sample_id == 0` or `sample_id != current_sample_id` with `PIDR_ERR_INVALID_STATE`. |
| **Failed `pidr_update()`** | Does not advance `sample_id` or open a new tracking slot. |
| **Zero correction (`actual == u_sat`, $T_t = 0$, or invalid `dt_s`)** | Accepted as a safe no-op returning `PIDR_OK` and marking the sample as tracked (`tracking_applied = true`). |
| **`actual_output` outside `[output_min, output_max]`** | **Not** automatically clamped; caller is responsible for passing a physically valid finite value. |
| **`PIDR_AW_EULER_LEGACY`** | **Not supported**: returns `PIDR_ERR_UNSUPPORTED` without mutating state. |
| **`sample_id` limitations** | 32-bit monotonic counter skipping `0` on wrap-around (`0xFFFFFFFF -> 1`, i.e., $2^{32} - 1$ samples); `pidr_reset()` resets `sample_id` back to `0`. |
| **Serialization** | Caller must serialize `pidr_update()`, `pidr_apply_tracking*()`, and `pidr_reset()` on the same `pidr_controller_t`. |
