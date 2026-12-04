#ifndef PIDR_TEST_REF_MODELS_H_
#define PIDR_TEST_REF_MODELS_H_

/*
 * Double-precision mathematical reference models for embedded_pidr Phase 1+.
 * Strictly for host testing, regression verification, and numerical analysis.
 * Never linked into the production embedded_pidr library.
 */

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define REF_PI 3.14159265358979323846

typedef struct {
    double frequency_hz;
    double kr;
    double damping_hz;
    double phase_lead_rad;
} ref_resonator_params_t;

/* ============================================================================
 * Reference B: Incremental SOGI-Tustin in double precision
 * Exact same equations and operation order as esp_pr (9203077), in double.
 * ============================================================================ */

typedef struct {
    double k1;
    double k2;
    double ke;
    double g;
    double cp;
    double cq;
    double track_p;
    double track_q;
    bool phase_compensated;
    /* State */
    double p;
    double q;
    double prev_error;
} ref_sogi_inc_double_t;

bool ref_sogi_inc_init(ref_sogi_inc_double_t *r,
                       double sample_rate_hz,
                       const ref_resonator_params_t *params,
                       double tracking_share);

void ref_sogi_inc_reset(ref_sogi_inc_double_t *r);

double ref_sogi_inc_step(ref_sogi_inc_double_t *r, double error);

void ref_sogi_inc_apply_tracking(ref_sogi_inc_double_t *r, double correction);

/* ============================================================================
 * Reference C: Independent mathematical model (Tustin 2nd-order transfer fn)
 * Derived directly from continuous R(s) = 2*Kr*wc*(s*cos(phi)-w0*sin(phi)) /
 * (s^2 + 2*wc*s + w0^2) via prewarped bilinear transform s = (w0/g)*(1-z^-1)/(1+z^-1).
 * ============================================================================ */

typedef struct {
    double b0;
    double b1;
    double b2;
    double a1;
    double a2;
    /* Direct-Form I history */
    double e1;
    double e2;
    double u1;
    double u2;
} ref_sogi_tf_double_t;

bool ref_sogi_tf_init(ref_sogi_tf_double_t *r,
                      double sample_rate_hz,
                      const ref_resonator_params_t *params);

void ref_sogi_tf_reset(ref_sogi_tf_double_t *r);

double ref_sogi_tf_step(ref_sogi_tf_double_t *r, double error);

/* Evaluate exact discrete frequency response R(e^(j*2*pi*f/fs)) of Reference C. */
void ref_sogi_tf_freq_response(const ref_sogi_tf_double_t *r,
                               double sample_rate_hz,
                               double eval_freq_hz,
                               double *out_mag,
                               double *out_phase_rad);

/* ============================================================================
 * Independent unified PIDR + centralized post-sample anti-windup reference
 * in double precision (models the approved ADR-002/003/004/006 architecture).
 * ============================================================================ */

#define REF_PIDR_MAX_BRANCHES 16U

typedef struct {
    double sample_rate_hz;
    double kp;
    double ki;
    double kd;
    double derivative_filter_tau_s;
    bool derivative_on_measurement;
    double output_min;
    double output_max;
    double tracking_time_s;
    double weight_i;
    size_t resonator_count;
    ref_resonator_params_t resonators[REF_PIDR_MAX_BRANCHES];
    double weight_r[REF_PIDR_MAX_BRANCHES];
} ref_pidr_config_t;

typedef struct {
    ref_pidr_config_t cfg;
    double dt_s;
    double aw_alpha;
    double norm_weight_i;
    double norm_weight_r[REF_PIDR_MAX_BRANCHES];
    ref_sogi_inc_double_t branches[REF_PIDR_MAX_BRANCHES];
    /* PID states */
    double integral;
    double filtered_derivative;
    double prev_error;
    double prev_measurement;
    bool prev_valid;
    /* Last step diagnostics */
    double last_u_p;
    double last_u_i;
    double last_u_d;
    double last_u_r[REF_PIDR_MAX_BRANCHES];
    double last_requested;
    double last_applied;
    double last_sat_error;
    double last_correction;
    bool tracking_applied;
} ref_pidr_double_t;

bool ref_pidr_init(ref_pidr_double_t *ctrl, const ref_pidr_config_t *cfg);
void ref_pidr_reset(ref_pidr_double_t *ctrl);
double ref_pidr_step(ref_pidr_double_t *ctrl, double reference, double measurement);
bool ref_pidr_apply_external_tracking(ref_pidr_double_t *ctrl, double actual_output);

#ifdef __cplusplus
}
#endif

#endif /* PIDR_TEST_REF_MODELS_H_ */
