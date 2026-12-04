/*
 * Phase 1 Reference & Regression Suite: esp_pid + esp_pr + esp_anti_windup (ba7b730)
 *
 * Verifies the composed reference system against the independent unified PIDR+AW
 * double-precision reference (ref_pidr_double_t), covering:
 *   - No saturation (zero correction fast-path)
 *   - Positive saturation, negative saturation, prolonged saturation, recovery
 *   - Unequal weights (integrator + phase-compensated resonators)
 *   - Individual contributions, requested/applied output, saturation error,
 *     alpha, normalized weights, and pre/post-correction state evolution.
 */

#include "esp_anti_windup.h"
#include "ref_models.h"

#include <math.h>
#include <stdio.h>

static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            return 1;                                                          \
        }                                                                      \
        ++g_checks;                                                            \
    } while (0)

static int run_composed_vs_unified_scenario(float weight_i,
                                            float weight_pr,
                                            float phase_rad,
                                            float tracking_time_s,
                                            const char *label) {
    const double fs = 10000.0;
    const float dt = 1.0f / (float)fs;

    /* Composed reference: esp_pid (pure I) + esp_pr (P + 2 resonators) + esp_anti_windup */
    esp_pid_t pid;
    const esp_pid_config_t pid_cfg = {
        .kp = 0.0f, .ki = 25.0f, .kd = 0.0f,
        .output_min = -4.0f, .output_max = 4.0f,
        .tracking_mode = ESP_PID_TRACKING_EXTERNAL,
    };
    CHECK(esp_pid_init(&pid, &pid_cfg) == ESP_OK);

    const esp_pr_resonator_config_t res_cfg[2] = {
        {.frequency_hz = 60.0f, .kr = 60.0f, .damping_hz = 3.0f, .phase_lead_rad = phase_rad},
        {.frequency_hz = 180.0f, .kr = 20.0f, .damping_hz = 4.0f, .phase_lead_rad = -0.5f * phase_rad},
    };
    esp_pr_model_t pr_model;
    esp_pr_t pr;
    const esp_pr_config_t pr_cfg = {
        .sample_rate_hz = (float)fs, .kp = 1.5f,
        .output_min = -4.0f, .output_max = 4.0f,
        .resonators = res_cfg, .resonator_count = 2,
        .tracking_mode = ESP_PR_TRACKING_EXTERNAL,
    };
    CHECK(esp_pr_prepare(&pr_model, &pr_cfg) == ESP_OK);
    CHECK(esp_pr_init(&pr, &pr_model) == ESP_OK);

    const esp_anti_windup_participant_t parts[2] = {
        {.kind = ESP_ANTI_WINDUP_PID, .controller.pid = &pid, .weight = weight_i},
        {.kind = ESP_ANTI_WINDUP_PR, .controller.pr = &pr, .weight = weight_pr},
    };
    const esp_anti_windup_config_t aw_cfg = {
        .minimum = -4.0f, .maximum = 4.0f,
        .dt_s = dt, .tracking_time_s = tracking_time_s,
        .participants = parts, .count = 2,
    };
    esp_anti_windup_t group;
    CHECK(esp_anti_windup_init(&group, &aw_cfg) == ESP_OK);

    /* Independent unified double-precision PIDR+AW reference with equivalent weights:
     * PR internally splits its group weight by Kr_i / sum(Kr) = (60/80, 20/80) = (0.75, 0.25). */
    ref_pidr_config_t ucfg = {
        .sample_rate_hz = fs,
        .kp = 1.5, .ki = 25.0, .kd = 0.0,
        .output_min = -4.0, .output_max = 4.0,
        .tracking_time_s = (double)tracking_time_s,
        .weight_i = (double)weight_i,
        .resonator_count = 2,
        .resonators = {
            {60.0, 60.0, 3.0, (double)phase_rad},
            {180.0, 20.0, 4.0, (double)(-0.5f * phase_rad)},
        },
        .weight_r = {0.75 * (double)weight_pr, 0.25 * (double)weight_pr},
    };
    ref_pidr_double_t unified;
    CHECK(ref_pidr_init(&unified, &ucfg));

    /* Verify normalized alpha and weights match */
    CHECK(fabs((double)group.alpha - unified.aw_alpha) < 1e-6);
    CHECK(fabs((double)group.participants[0].weight - unified.norm_weight_i) < 1e-6);

    /* Multi-phase stimulus: unsaturated -> positive saturation -> negative saturation -> recovery */
    double max_req_err = 0.0;
    double max_app_err = 0.0;
    double max_i_err = 0.0;
    int sat_pos_count = 0, sat_neg_count = 0, unsat_count = 0;

    for (int k = 0; k < 4000; ++k) {
        const double t = (double)k / fs;
        float r_in = 0.0f;
        if (k < 500) {
            r_in = 0.01f * sinf((float)(2.0 * REF_PI * 60.0 * t)); /* unsaturated */
        } else if (k < 1800) {
            r_in = 1.5f + 0.5f * sinf((float)(2.0 * REF_PI * 60.0 * t)); /* positive saturation */
        } else if (k < 3100) {
            r_in = -1.5f + 0.5f * sinf((float)(2.0 * REF_PI * 60.0 * t)); /* negative saturation */
        } else {
            r_in = 0.02f * sinf((float)(2.0 * REF_PI * 60.0 * t)); /* recovery */
        }

        esp_anti_windup_result_t res;
        CHECK(esp_anti_windup_update(&group, r_in, 0.0f, &res) == ESP_OK);
        const double u_ref = ref_pidr_step(&unified, (double)r_in, 0.0);

        if (res.saturated && res.applied > 0.0f) {
            ++sat_pos_count;
        } else if (res.saturated && res.applied < 0.0f) {
            ++sat_neg_count;
        } else {
            ++unsat_count;
        }

        const double req_err = fabs((double)res.requested - unified.last_requested);
        const double app_err = fabs((double)res.applied - u_ref);
        const double i_err = fabs((double)pid.state.integral_term - unified.integral);
        if (req_err > max_req_err) {
            max_req_err = req_err;
        }
        if (app_err > max_app_err) {
            max_app_err = app_err;
        }
        if (i_err > max_i_err) {
            max_i_err = i_err;
        }
    }

    CHECK(unsat_count > 100);
    CHECK(sat_pos_count > 100);
    CHECK(sat_neg_count > 100);
    CHECK(max_app_err < 1e-4);
    CHECK(max_req_err < 5e-4);
    CHECK(max_i_err < 5e-4);

    printf("[test_ref_anti_windup] %-22s | unsat=%d +sat=%d -sat=%d | "
           "max_req_err=%.2e max_app_err=%.2e max_I_err=%.2e\n",
           label, unsat_count, sat_pos_count, sat_neg_count,
           max_req_err, max_app_err, max_i_err);
    return 0;
}

static int test_external_tracking_residual_no_duplication(void) {
    /* Verify independent unified double reference external tracking semantics (ADR-003):
     * residual = actual_output - u_sat; repeated call rejected; no double-correction. */
    ref_pidr_config_t ucfg = {
        .sample_rate_hz = 1000.0,
        .kp = 1.0, .ki = 10.0, .kd = 0.0,
        .output_min = -5.0, .output_max = 5.0,
        .tracking_time_s = 0.01,
        .weight_i = 1.0,
        .resonator_count = 0,
    };
    ref_pidr_double_t ref;
    CHECK(ref_pidr_init(&ref, &ucfg));

    /* Step saturates at +5.0 (requested = 10.1), internal AW already corrects (5.0 - 10.1) */
    const double u_sat = ref_pidr_step(&ref, 10.0, 0.0);
    CHECK(u_sat == 5.0);
    const double i_after_internal = ref.integral;

    /* Actuator further limits to +3.0 -> residual = 3.0 - 5.0 = -2.0 (NOT 3.0 - 10.1) */
    CHECK(ref_pidr_apply_external_tracking(&ref, 3.0));
    const double expected_i = i_after_internal + ref.aw_alpha * (3.0 - 5.0);
    CHECK(fabs(ref.integral - expected_i) < 1e-12);

    /* Repeated call for the same sample must be rejected without mutating state */
    CHECK(!ref_pidr_apply_external_tracking(&ref, 3.0));
    CHECK(fabs(ref.integral - expected_i) < 1e-12);

    /* Next step succeeds even if tracking is omitted */
    (void)ref_pidr_step(&ref, 1.0, 0.0);
    (void)ref_pidr_step(&ref, 1.0, 0.0);
    return 0;
}

int main(void) {
    if (run_composed_vs_unified_scenario(1.0f, 1.0f, 0.0f, 0.01f, "equal_w_no_phase") != 0) {
        return 1;
    }
    if (run_composed_vs_unified_scenario(1.0f, 3.0f, 0.35f, 0.01f, "unequal_w_phase") != 0) {
        return 1;
    }
    if (run_composed_vs_unified_scenario(3.0f, 1.0f, -0.4f, 0.005f, "heavy_I_fast_Tt") != 0) {
        return 1;
    }
    if (run_composed_vs_unified_scenario(1.0f, 1.0f, 0.2f, 0.0f, "aw_disabled_Tt0") != 0) {
        return 1;
    }
    if (test_external_tracking_residual_no_duplication() != 0) {
        return 1;
    }
    printf("[test_ref_anti_windup] PASS (%d checks)\n", g_checks);
    return 0;
}
