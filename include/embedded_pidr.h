/*
 * Copyright (c) 2026 Smart Sensing
 * SPDX-License-Identifier: MIT
 */

#ifndef EMBEDDED_PIDR_H_
#define EMBEDDED_PIDR_H_

/**
 * @file embedded_pidr.h
 * @brief Portable C99 unified PID + Multi-Resonant (PIDR) digital controller.
 *
 * Key architectural properties:
 * - Pure ISO C99 core with zero framework, OS, HAL, or compiler-attribute
 *   dependencies; compatible with C++.
 * - Zero internal dynamic memory allocation and zero VLAs.
 * - No global fixed limit on resonator count (size_t capacities supplied by the
 *   application; N = 0 requires no resonator buffers or workspace).
 * - Explicit separation between immutable shared Model (pidr_model_t),
 *   mutable independent Controller Instance (pidr_controller_t), and
 *   transactional execution Workspace (pidr_workspace_t).
 * - Preserves incremental SOGI-Tustin realization (k1, k2, ke, g, cp, cq,
 *   track_p, track_q), double-precision preparation, float FMA execution,
 *   post-quantization Jury stability validation, centralized post-sample
 *   exponential anti-windup, and residual-based optional external tracking.
 *
 * Memory and aliasing contract:
 * - All buffers (coeffs, states, diag_resonator_outputs, candidate_states,
 *   candidate_outputs) are owned by the caller and must meet capacity >= N
 *   when N > 0. Exact base-pointer aliasing is rejected at runtime; partial
 *   overlap between distinct caller buffers is forbidden by contract.
 *
 * Concurrency and serialization contract:
 * - A prepared pidr_model_t is immutable and may be shared concurrently by
 *   multiple pidr_controller_t instances once preparation completes.
 * - Each pidr_controller_t must have a single serialized owner; the library
 *   provides no internal mutexes, locks, or ISR synchronization.
 * - A pidr_workspace_t may be shared among multiple instances ONLY when the
 *   application guarantees strictly serialized, non-overlapping access.
 * - Failure atomicity protects logical state against invalid arguments and
 *   numeric overflow; it does not provide thread/ISR synchronization.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Library status and error codes (framework-independent). */
typedef enum {
    PIDR_OK = 0,
    PIDR_ERR_INVALID_ARG,
    PIDR_ERR_INVALID_STATE,
    PIDR_ERR_INSUFFICIENT_CAPACITY,
    PIDR_ERR_UNSTABLE,
    PIDR_ERR_NUMERIC,
    PIDR_ERR_UNSUPPORTED
} pidr_err_t;

/** @brief Signal differentiated by the derivative action. */
typedef enum {
    PIDR_DERIVATIVE_ON_ERROR = 0,
    PIDR_DERIVATIVE_ON_MEASUREMENT
} pidr_derivative_source_t;

/** @brief Sample-interval operating mode. */
typedef enum {
    /** Fixed period Ts = 1 / sample_rate_hz (default; required when N > 0). */
    PIDR_TIMING_FIXED = 0,
    /** Variable dt_s supplied per sample (permitted ONLY when N == 0). */
    PIDR_TIMING_VARIABLE
} pidr_timing_mode_t;

/** @brief Anti-windup back-calculation law. */
typedef enum {
    /**
     * Default: exponential back-calculation alpha = -expm1(-Ts / Tt) applied
     * as a post-sample correction (does not modify the current sample output).
     * Supported for all configurations (N >= 0) and required for external tracking.
     */
    PIDR_AW_EXPONENTIAL = 0,
    /**
     * Optional legacy compatibility mode for pure PID (N == 0 ONLY):
     * - Uses linear Euler factor dt / Tt (unclamped) and recomposes
     *   unsaturated_output and output within the same sample (matching esp_pid).
     * - Returns PIDR_ERR_UNSUPPORTED in pidr_prepare() if resonator_count > 0.
     * - Rejects external tracking (pidr_apply_tracking* returns
     *   PIDR_ERR_UNSUPPORTED).
     */
    PIDR_AW_EULER_LEGACY
} pidr_anti_windup_mode_t;

/** @brief Anti-windup weight assignment policy. */
typedef enum {
    /**
     * Default automatic distribution:
     * - Pure PID (ki != 0, N == 0): w_I = 1.
     * - Pure PR  (ki == 0, N > 0):  w_j = kr_j / sum(kr) (matches esp_pr).
     * - PIDR     (ki != 0, N > 0):  w_I = 0.5, sum(w_j) = 0.5 proportional to kr_j.
     */
    PIDR_AW_WEIGHTS_AUTO = 0,
    /**
     * Explicit caller-supplied nonnegative weights (aw_weight_i and
     * resonators[j].aw_weight), normalized once during preparation.
     * All-zero weights disable state correction while keeping saturation.
     */
    PIDR_AW_WEIGHTS_EXPLICIT
} pidr_aw_weight_mode_t;

/** @brief Specialized execution path selected once during pidr_prepare(). */
typedef enum {
    PIDR_PATH_NONE = 0,
    PIDR_PATH_P,
    PIDR_PATH_PI,
    PIDR_PATH_PID,
    PIDR_PATH_PR_NO_PHASE,
    PIDR_PATH_PR_PHASE,
    PIDR_PATH_PIDR_NO_PHASE,
    PIDR_PATH_PIDR_PHASE
} pidr_exec_path_t;

/** @brief Continuous-time design parameters for one resonant branch. */
typedef struct {
    /** Center frequency in Hz; finite, > 0, and strictly below sample_rate_hz / 2. */
    float frequency_hz;
    /** Nonnegative resonant gain at center frequency; 0 disables contribution. */
    float kr;
    /** Damping frequency wc / (2*pi) in Hz; finite and > 0. */
    float damping_hz;
    /** Phase-lead angle in radians; 0 selects fast uncompensated path. */
    float phase_lead_rad;
    /** Nonnegative anti-windup weight (used when aw_weight_mode == EXPLICIT). */
    float aw_weight;
} pidr_resonator_config_t;

/** @brief Complete controller configuration consumed by pidr_prepare(). */
typedef struct {
    /** Fixed update rate in Hz (> 0 for FIXED; may be 0 for VARIABLE). */
    float sample_rate_hz;
    /** Common proportional gain. */
    float kp;
    /** Integral gain (0 disables integral action). */
    float ki;
    /** Derivative gain (0 disables derivative action). */
    float kd;
    /** First-order derivative low-pass time constant in seconds (>= 0; 0 disables). */
    float derivative_filter_tau_s;
    /** Lower global saturation limit (strictly < output_max). */
    float output_min;
    /** Upper global saturation limit (strictly > output_min). */
    float output_max;
    /** Anti-windup tracking time Tt in seconds (>= 0; 0 disables AW correction). */
    float anti_windup_tracking_time_s;
    /** Maximum valid dt_s for VARIABLE mode (>= 0; 0 disables upper check). */
    float maximum_dt_s;
    /** Integrator anti-windup weight (used when aw_weight_mode == EXPLICIT). */
    float aw_weight_i;
    /** Resonator config array (may be NULL only when resonator_count == 0). */
    const pidr_resonator_config_t *resonators;
    /** Number of resonant branches (0 for pure P/PI/PD/PID). */
    size_t resonator_count;
    pidr_derivative_source_t derivative_source;
    pidr_timing_mode_t timing_mode;
    pidr_anti_windup_mode_t anti_windup_mode;
    pidr_aw_weight_mode_t aw_weight_mode;
} pidr_config_t;

/**
 * @brief Prepared float coefficients for one incremental SOGI-Tustin resonator.
 *
 * Stores the 8-float incremental SOGI-Tustin realization prepared in double
 * precision and validated for post-quantization Jury stability.
 * Caller allocates an array of these and provides it via pidr_model_storage_t.
 */
typedef struct {
    float k1;      /**< -2*(c + g^2) / (1 + c + g^2) */
    float k2;      /**< -2*g / (1 + c + g^2) */
    float ke;      /**< Kr*c / (1 + c + g^2) */
    float g;       /**< tan(pi * frequency_hz / sample_rate_hz) */
    float cp;      /**< cos(phase_lead_rad) */
    float cq;      /**< -sin(phase_lead_rad) */
    float track_p; /**< normalized_weight_j * cp */
    float track_q; /**< normalized_weight_j * cq */
} pidr_resonator_coeff_t;

/** @brief Mutable output-scaled state (p, q) of one resonant branch. */
typedef struct {
    float p; /**< In-phase state (also branch output when uncompensated). */
    float q; /**< Quadrature state. */
} pidr_resonator_state_t;

/** @brief Caller-provided coefficient storage for a prepared model (NULL if N == 0). */
typedef struct {
    pidr_resonator_coeff_t *coeffs; /**< Array of at least resonator_count entries. */
    size_t capacity;                /**< Number of elements in coeffs[]. */
} pidr_model_storage_t;

/**
 * @brief Caller-provided mutable storage for one controller instance (NULL if N == 0).
 *
 * diag_resonator_outputs is optional even when N > 0: pass NULL and
 * diag_capacity = 0 to omit permanent per-resonator diagnostic storage.
 */
typedef struct {
    pidr_resonator_state_t *states; /**< Required when N > 0: capacity >= N. */
    size_t state_capacity;          /**< Number of elements in states[]. */
    float *diag_resonator_outputs;  /**< Optional when N > 0: NULL or capacity >= N. */
    size_t diag_capacity;           /**< Number of elements in diag_resonator_outputs[]. */
} pidr_instance_storage_t;

/**
 * @brief Caller-provided transactional execution workspace (not required when N == 0).
 *
 * candidate_states must have capacity >= model->resonator_count and must not
 * alias any active controller's states[] buffer.
 * candidate_outputs is optional: required only when the controller instance
 * stores diag_resonator_outputs != NULL.
 */
typedef struct {
    pidr_resonator_state_t *candidate_states; /**< Scratchpad states (capacity >= N). */
    float *candidate_outputs;                 /**< Optional scratchpad outputs. */
    size_t capacity;                          /**< Number of elements in arrays. */
} pidr_workspace_t;

/**
 * @brief Immutable prepared controller model shared by one or more instances.
 *
 * Treat all fields as read-only after pidr_prepare(). Must outlive all
 * referencing pidr_controller_t instances and its coeffs[] backing buffer.
 */
typedef struct {
    pidr_resonator_coeff_t *coeffs; /**< Borrowed caller buffer (NULL if N == 0). */
    size_t resonator_count;
    size_t coeffs_capacity;
    float sample_rate_hz;
    float dt_s;
    float kp;
    float ki;
    float ki_dt;
    float kd;
    float kd_signed;
    float derivative_filter_tau_s;
    float derivative_alpha;
    float output_min;
    float output_max;
    float anti_windup_tracking_time_s;
    float aw_alpha;
    float aw_weight_i;
    float maximum_dt_s;
    pidr_derivative_source_t derivative_source;
    pidr_timing_mode_t timing_mode;
    pidr_anti_windup_mode_t anti_windup_mode;
    pidr_exec_path_t exec_path;
    bool has_integral;
    bool has_derivative;
    bool has_resonators;
    bool phase_compensated;
    bool aw_enabled;
    bool prepared;
} pidr_model_t;

/**
 * @brief Scalar diagnostic snapshot of the most recently committed update.
 *
 * Pre-anti-windup convention: @c proportional, @c integral, @c derivative,
 * @c resonant_total (and optional per-resonator @c diag_resonator_outputs[])
 * record the pre-anti-windup term contributions for the committed sample so
 * their sum matches @c unsaturated_output. Post-anti-windup and post-tracking
 * dynamic states reside in @c pidr_controller_t::integral_state and
 * @c pidr_controller_t::states[].
 */
typedef struct {
    float error;
    float proportional;
    float integral;
    float derivative;
    float resonant_total;
    float unsaturated_output;
    float output;
    float saturation_error;
    float aw_correction;
    float external_tracking_residual;
    uint32_t sample_id;
    bool saturated;
    bool last_dt_valid;
    bool external_tracking_applied;
} pidr_diagnostics_t;

/**
 * @brief Mutable state and diagnostics for one independent controller stream.
 *
 * Caller-owned static or automatic storage. Must not be moved while pointers
 * to its internal fields are held, and must be owned by one serialized caller.
 */
typedef struct {
    const pidr_model_t *model;      /**< Borrowed immutable prepared model. */
    pidr_resonator_state_t *states; /**< Borrowed caller buffer (NULL if N == 0). */
    float *diag_resonator_outputs;  /**< Optional borrowed buffer (may be NULL). */
    pidr_workspace_t *workspace;    /**< Optional bound execution workspace. */
    size_t state_capacity;
    size_t diag_capacity;
    /* Dynamic PID states */
    float integral_state;
    float filtered_derivative;
    float previous_error;
    float previous_measurement;
    float last_step_dt_s;
    float last_step_aw_alpha;
    /* Latest committed scalar diagnostics */
    pidr_diagnostics_t diagnostics;
    /* Lifecycle and external tracking state */
    uint32_t sample_id;
    bool previous_input_valid;
    bool has_valid_sample;
    bool tracking_applied;
    bool initialized;
} pidr_controller_t;

/** @brief Optional convenience macro declaring static typed storage for N resonators. */
#define PIDR_DECLARE_RESONATOR_BUFFERS(prefix, count)                          \
    static pidr_resonator_coeff_t prefix##_coeffs[(count)];                    \
    static pidr_resonator_state_t prefix##_states[(count)];                    \
    static pidr_resonator_state_t prefix##_ws_states[(count)];                 \
    static float prefix##_diag_outputs[(count)];                               \
    static float prefix##_ws_outputs[(count)];                                 \
    static const pidr_model_storage_t prefix##_model_storage = {               \
        prefix##_coeffs, (size_t)(count)                                       \
    };                                                                         \
    static const pidr_instance_storage_t prefix##_instance_storage = {         \
        prefix##_states, (size_t)(count),                                      \
        prefix##_diag_outputs, (size_t)(count)                                 \
    };                                                                         \
    static pidr_workspace_t prefix##_workspace = {                             \
        prefix##_ws_states, prefix##_ws_outputs, (size_t)(count)               \
    }

/* ============================================================================
 * Lifecycle, Preparation, and Validation APIs (Flash / initialization context)
 * ============================================================================ */

/**
 * @brief Prepare an immutable controller model from continuous configuration.
 *
 * Uses two-pass validation (zero preparation workspace RAM required) so that
 * any validation or stability failure leaves *model and storage->coeffs[]
 * completely unchanged.
 *
 * For pure PID (config->resonator_count == 0), @p storage may be NULL.
 */
pidr_err_t pidr_prepare(pidr_model_t *model,
                        const pidr_config_t *config,
                        const pidr_model_storage_t *storage);

/**
 * @brief Validate that a prepared model is structurally consistent and ready.
 */
pidr_err_t pidr_validate_model(const pidr_model_t *model);

/**
 * @brief Invalidate a prepared model before reusing or reclaiming its storage.
 *
 * Caller must ensure no active pidr_controller_t instances still reference it.
 */
pidr_err_t pidr_invalidate_model(pidr_model_t *model);

/**
 * @brief Initialize an independent controller instance bound to a prepared model.
 *
 * For pure PID (model->resonator_count == 0), both @p storage and @p workspace
 * may be NULL. Failure leaves *controller and caller state buffers unchanged.
 */
pidr_err_t pidr_init(pidr_controller_t *controller,
                     const pidr_model_t *model,
                     const pidr_instance_storage_t *storage,
                     pidr_workspace_t *workspace);

/**
 * @brief Attach or replace the execution workspace bound to a controller.
 *
 * Useful when sharing one workspace serially across multiple instances.
 * Failure leaves the previously attached workspace unchanged.
 */
pidr_err_t pidr_attach_workspace(pidr_controller_t *controller,
                                 pidr_workspace_t *workspace);

/**
 * @brief Reset all dynamic states, diagnostics, and tracking flags to zero.
 *
 * Retains the bound model, storage buffers, and workspace.
 */
pidr_err_t pidr_reset(pidr_controller_t *controller);

/**
 * @brief Invalidate a controller instance before reusing its storage buffers.
 */
pidr_err_t pidr_invalidate_controller(pidr_controller_t *controller);

/**
 * @brief Helper to populate explicit resonator configs from harmonic orders.
 *
 * Supports arbitrary @p count (no global fixed limit). Optional arrays
 * @p phase_lead_rad and @p aw_weight may be NULL (defaulting to 0.0f).
 * Failure leaves @p destination unchanged (two-pass validation).
 */
pidr_err_t pidr_make_harmonics(pidr_resonator_config_t *destination,
                               size_t count,
                               float fundamental_hz,
                               const unsigned *orders,
                               const float *kr,
                               const float *damping_hz,
                               const float *phase_lead_rad,
                               const float *aw_weight);

/* ============================================================================
 * Real-Time Execution and Tracking APIs (relocatable hot path)
 * ============================================================================ */

/** @brief Execute one fixed-interval controller step. */
pidr_err_t pidr_update(pidr_controller_t *controller,
                       float reference,
                       float measurement,
                       float *output);

/** @brief Execute one variable-interval step (valid ONLY when N == 0). */
pidr_err_t pidr_update_variable_dt(pidr_controller_t *controller,
                                   float reference,
                                   float measurement,
                                   float dt_s,
                                   float *output);

/**
 * @brief Apply optional external actuator tracking to the most recent sample.
 *
 * Computes residual Delta_u_ext = actual_output - u_sat to avoid duplicating
 * internal anti-windup correction. @p actual_output is NOT automatically
 * clamped to [output_min, output_max]. Omitting this call does not block the
 * next update. A repeated successful call for the same sample returns
 * PIDR_ERR_INVALID_STATE; a failed call leaves all state unchanged and may be
 * retried. Returns PIDR_ERR_UNSUPPORTED when the model uses
 * PIDR_AW_EULER_LEGACY. Caller must serialize access with update/reset calls.
 */
pidr_err_t pidr_apply_tracking(pidr_controller_t *controller,
                               float actual_output);

/**
 * @brief Return the monotonic sample identifier of the latest committed update.
 *
 * Returns 0 if controller is NULL, uninitialized, or has not yet committed a
 * sample since pidr_init() or pidr_reset(). Increments by 1 on each successful
 * update, skipping 0 on uint32_t wrap-around (0xFFFFFFFF -> 1). Resetting the
 * controller restores sample_id to 0.
 */
uint32_t pidr_get_sample_id(const pidr_controller_t *controller);

/**
 * @brief Apply external tracking guarded by an explicit sample identifier.
 *
 * Rejects delayed, out-of-order, or post-reset calls
 * (sample_id == 0 or sample_id != current sample_id) with
 * PIDR_ERR_INVALID_STATE without mutating controller state. Subject to the
 * same contracts as pidr_apply_tracking(): @p actual_output is not clamped,
 * failed calls may be retried, PIDR_AW_EULER_LEGACY returns
 * PIDR_ERR_UNSUPPORTED, and uint32_t wrap-around (2^32 - 1 samples) or
 * pidr_reset() reuses identifier values.
 */
pidr_err_t pidr_apply_tracking_for_sample(pidr_controller_t *controller,
                                          uint32_t sample_id,
                                          float actual_output);

/* ============================================================================
 * Diagnostics API (Flash / task context)
 * ============================================================================ */

/**
 * @brief Copy scalar diagnostics and optionally per-resonator contributions.
 *
 * Pass @p resonator_outputs == NULL and @p resonator_capacity == 0 to retrieve
 * scalar diagnostics only. If @p resonator_outputs != NULL, requires
 * @p resonator_capacity >= model->resonator_count and that the controller was
 * initialized with permanent diag_resonator_outputs storage (otherwise returns
 * PIDR_ERR_INSUFFICIENT_CAPACITY or PIDR_ERR_UNSUPPORTED).
 */
pidr_err_t pidr_get_diagnostics(const pidr_controller_t *controller,
                                pidr_diagnostics_t *diagnostics,
                                float *resonator_outputs,
                                size_t resonator_capacity);

#ifdef __cplusplus
}
#endif

#endif /* EMBEDDED_PIDR_H_ */
