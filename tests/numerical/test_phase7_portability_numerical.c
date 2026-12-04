/*
 * Phase 7 Portability, Subnormal/FTZ, Jury Boundary, Prolonged 200k-Sample &
 * Heterogeneous Multi-Instance Validation Suite
 *
 * Covers:
 *   - Section 8: FLT_MAX, FLT_MIN, FLT_EPSILON, subnormals, +/-0.0f, underflow,
 *                overflow, and experimental FTZ vs IEEE-754 subnormal check (host test only)
 *   - Section 9: Jury post-quantization stability across 10..100 kHz / 60..1 Hz
 *                and strict boundary rejection (PIDR_ERR_UNSTABLE)
 *   - Section 10: 200,000-sample (1,200 cycles) prolonged test with intermittent
 *                 dual saturation, phase compensation, 2-decade Kr vs double ref
 *   - Section 12: Interleaved heterogeneous instances (N=0, N=5, N=32) sharing
 *                 a single serialized workspace
 */

#include "embedded_pidr.h"
#include "ref_models.h"

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);  \
            ++g_failures;                                                      \
        }                                                                      \
    } while (0)

static float clampf_local(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 1. Section 8: Subnormals, signed zeros, tiny/huge gains, FTZ mode check (test-only) */
static void run_subnormal_and_limits_core(const char *mode_label)
{
    const pidr_resonator_config_t rcfg[2] = {
        { 60.0f,  50.0f, 1.0f, 0.25f, 0.0f },
        { 180.0f, 10.0f, 1.5f, 0.0f,  0.0f }
    };
    pidr_resonator_coeff_t coeffs[2];
    pidr_resonator_state_t states[2], ws_s[2];
    pidr_model_storage_t ms = { coeffs, 2U };
    pidr_instance_storage_t is = { states, 2U, NULL, 0U };
    pidr_workspace_t ws = { ws_s, NULL, 2U };

    pidr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = 10000.0f;
    cfg.kp = 1.0f;
    cfg.ki = 10.0f;
    cfg.kd = 0.001f;
    cfg.derivative_filter_tau_s = 0.002f;
    cfg.output_min = -10.0f;
    cfg.output_max = 10.0f;
    cfg.anti_windup_tracking_time_s = 0.005f;
    cfg.resonators = rcfg;
    cfg.resonator_count = 2U;

    pidr_model_t model;
    pidr_controller_t ctrl;
    CHECK(pidr_prepare(&model, &cfg, &ms) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, &is, &ws) == PIDR_OK);

    /* Signed zeros +0.0f / -0.0f */
    float out = 0.0f;
    CHECK(pidr_update(&ctrl, +0.0f, -0.0f, &out) == PIDR_OK);
    CHECK(isfinite(out) && out == 0.0f);
    CHECK(pidr_apply_tracking(&ctrl, -0.0f) == PIDR_OK);

    /* Subnormal inputs (below FLT_MIN = 1.175e-38) */
    const float sub_vals[4] = { FLT_MIN * 0.5f, 1e-40f, -1e-42f, FLT_TRUE_MIN };
    for (int i = 0; i < 4; ++i) {
        CHECK(pidr_update(&ctrl, sub_vals[i], 0.0f, &out) == PIDR_OK);
        CHECK(isfinite(out));
        CHECK(pidr_apply_tracking(&ctrl, out * 0.5f) == PIDR_OK);
    }

    /* Sub-ULP correction on large state (state = 1000, correction ~ 1e-8) */
    ctrl.integral_state = 1000.0f;
    CHECK(pidr_update(&ctrl, 0.0f, 0.0f, &out) == PIDR_OK);
    CHECK(isfinite(out));
    CHECK(pidr_apply_tracking(&ctrl, out - 1e-6f) == PIDR_OK);
    CHECK(isfinite(ctrl.integral_state));

    /* Tiny gains (FLT_EPSILON) */
    cfg.kp = FLT_EPSILON;
    cfg.ki = FLT_EPSILON;
    cfg.kd = 0.0f;
    cfg.resonator_count = 0U;
    cfg.resonators = NULL;
    CHECK(pidr_prepare(&model, &cfg, NULL) == PIDR_OK);
    CHECK(pidr_init(&ctrl, &model, NULL, NULL) == PIDR_OK);
    CHECK(pidr_update(&ctrl, 1.0f, 0.0f, &out) == PIDR_OK);
    CHECK(isfinite(out));
    printf("  [7_subnorm] mode=%-10s PASS (FLT_MIN=%.3e, FLT_EPS=%.3e)\n",
           mode_label, (double)FLT_MIN, (double)FLT_EPSILON);
}

static void test_subnormals_and_ftz(void)
{
    run_subnormal_and_limits_core("IEEE754");

#if defined(__aarch64__)
    /* Host-test-only experimental Flush-to-Zero (FPCR bit 24 = FZ) verification */
    uint64_t fpcr_orig = 0;
    __asm__ __volatile__("mrs %0, fpcr" : "=r"(fpcr_orig));
    uint64_t fpcr_ftz = fpcr_orig | (1ULL << 24);
    __asm__ __volatile__("msr fpcr, %0" : : "r"(fpcr_ftz));
    run_subnormal_and_limits_core("ARM64_FTZ");
    __asm__ __volatile__("msr fpcr, %0" : : "r"(fpcr_orig));
#endif
}

/* 2. Section 9: Jury post-quantization stability across 10..100 kHz / 60..1 Hz + boundary rejection */
static void test_jury_extreme_ratios_and_boundary(void)
{
    const struct {
        float fs;
        float f0;
        float damp;
    } valid_cases[6] = {
        {  10000.0f, 60.0f, 1.0f    },
        {  20000.0f, 60.0f, 0.5f    },
        {  50000.0f, 60.0f, 0.2f    },
        { 100000.0f, 60.0f, 0.1f    },
        { 100000.0f, 10.0f, 0.05f   },
        { 100000.0f,  1.0f, 0.005f  }
    };

    for (size_t i = 0U; i < 6U; ++i) {
        pidr_resonator_config_t r = { valid_cases[i].f0, 50.0f, valid_cases[i].damp, 0.1f, 0.0f };
        pidr_resonator_coeff_t c[1];
        pidr_model_storage_t ms = { c, 1U };
        pidr_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.sample_rate_hz = valid_cases[i].fs;
        cfg.kp = 1.0f;
        cfg.output_min = -10.0f;
        cfg.output_max = 10.0f;
        cfg.resonators = &r;
        cfg.resonator_count = 1U;

        pidr_model_t m;
        CHECK(pidr_prepare(&m, &cfg, &ms) == PIDR_OK);
        /* Verify all 3 strict post-quantization Jury inequalities directly on float coeffs */
        const float j1 = c[0].g * c[0].k2 - c[0].k1;
        const float j2 = -2.0f * c[0].g * c[0].k2;
        const float j3 = 4.0f + 2.0f * c[0].k1;
        CHECK(j1 > 0.0f && j2 > 0.0f && j3 > 0.0f);
    }

    /* Boundary rejection: ultra-tiny damping at 100 kHz / 1 Hz where c << FLT_EPSILON * g^2
     * so float quantization collapses g*k2 - k1 <= 0 -> MUST be rejected with PIDR_ERR_UNSTABLE */
    {
        pidr_resonator_config_t r = { 1.0f, 50.0f, 1e-13f, 0.0f, 0.0f };
        pidr_resonator_coeff_t c[1];
        pidr_model_storage_t ms = { c, 1U };
        pidr_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.sample_rate_hz = 100000.0f;
        cfg.kp = 1.0f;
        cfg.output_min = -10.0f;
        cfg.output_max = 10.0f;
        cfg.resonators = &r;
        cfg.resonator_count = 1U;
        pidr_model_t m;
        CHECK(pidr_prepare(&m, &cfg, &ms) == PIDR_ERR_UNSTABLE);
    }
}

/* 3. Section 10: Prolonged 200,000-sample (1,200 cycles) intermittent dual-saturation vs double */
static void test_prolonged_200k_intermittent_aw(void)
{
    enum { STEPS = 200000 };
    const float fs = 10000.0f;
    const float tt = 0.005f;
    const float lim_int = 6.0f;
    const float lim_ext = 3.5f;

    const pidr_resonator_config_t rcfg[3] = {
        { 60.0f,  100.0f, 1.0f,  0.30f, 0.0f },
        { 180.0f,  10.0f, 1.5f, -0.20f, 0.0f },
        { 300.0f,   1.0f, 2.0f,  0.15f, 0.0f }
    };
    pidr_resonator_coeff_t pc[3];
    pidr_resonator_state_t ps[3], pws[3];
    pidr_model_storage_t pms = { pc, 3U };
    pidr_instance_storage_t pis = { ps, 3U, NULL, 0U };
    pidr_workspace_t ws = { pws, NULL, 3U };

    pidr_config_t pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.sample_rate_hz = fs;
    pcfg.kp = 1.2f;
    pcfg.ki = 30.0f;
    pcfg.output_min = -lim_int;
    pcfg.output_max = lim_int;
    pcfg.anti_windup_tracking_time_s = tt;
    pcfg.resonators = rcfg;
    pcfg.resonator_count = 3U;

    pidr_model_t pm;
    pidr_controller_t pctrl;
    CHECK(pidr_prepare(&pm, &pcfg, &pms) == PIDR_OK);
    CHECK(pidr_init(&pctrl, &pm, &pis, &ws) == PIDR_OK);

    ref_pidr_config_t dcfg;
    memset(&dcfg, 0, sizeof(dcfg));
    dcfg.sample_rate_hz = (double)fs;
    dcfg.kp = 1.2;
    dcfg.ki = 30.0;
    dcfg.output_min = -(double)lim_ext;
    dcfg.output_max = (double)lim_ext;
    dcfg.tracking_time_s = (double)tt;
    dcfg.weight_i = 0.5;
    dcfg.resonator_count = 3U;
    for (size_t j = 0U; j < 3U; ++j) {
        dcfg.resonators[j].frequency_hz = (double)rcfg[j].frequency_hz;
        dcfg.resonators[j].kr = (double)rcfg[j].kr;
        dcfg.resonators[j].damping_hz = (double)rcfg[j].damping_hz;
        dcfg.resonators[j].phase_lead_rad = (double)rcfg[j].phase_lead_rad;
        dcfg.weight_r[j] = 0.5 * ((double)rcfg[j].kr / 111.0);
    }
    ref_pidr_double_t dref;
    CHECK(ref_pidr_init(&dref, &dcfg));

    double max_amp = 0.0, max_err = 0.0, sum_sq = 0.0;
    double early_err = 0.0, late_err = 0.0;
    double max_req = 0.0, max_app = 0.0;
    size_t n_stat = 0U;

    for (int k = 0; k < STEPS; ++k) {
        /* Intermittent saturation: burst amplitude 4.5 for 1000 samples, quiet 0.15 for 1000 samples */
        const float amp_in = ((k % 2000) < 1000) ? 4.5f : 0.15f;
        const float r_in = amp_in * sinf(2.0f * 3.14159265f * 60.0f * (float)k / fs);
        const float y_in = 0.1f * amp_in * cosf(2.0f * 3.14159265f * 180.0f * (float)k / fs);

        float u_int = 0.0f;
        CHECK(pidr_update(&pctrl, r_in, y_in, &u_int) == PIDR_OK);
        const float u_act = clampf_local(u_int, -lim_ext, lim_ext);
        CHECK(pidr_apply_tracking_for_sample(&pctrl, pidr_get_sample_id(&pctrl), u_act) == PIDR_OK);
        const double ud = ref_pidr_step(&dref, (double)r_in, (double)y_in);

        max_req = fmax(max_req, fabs((double)pctrl.diagnostics.unsaturated_output - dref.last_requested));
        max_app = fmax(max_app, fabs((double)u_act - ud));

        double step_max = fabs((double)pctrl.integral_state - dref.integral);
        max_amp = fmax(max_amp, fabs(dref.integral));
        sum_sq += step_max * step_max;
        n_stat++;
        for (size_t j = 0U; j < 3U; ++j) {
            const double ep = fabs((double)ps[j].p - dref.branches[j].p);
            const double eq = fabs((double)ps[j].q - dref.branches[j].q);
            max_amp = fmax(max_amp, fmax(fabs(dref.branches[j].p), fabs(dref.branches[j].q)));
            step_max = fmax(step_max, fmax(ep, eq));
            sum_sq += ep * ep + eq * eq;
            n_stat += 2U;
        }
        if (step_max > max_err) max_err = step_max;
        if (k < 20000 && step_max > early_err) early_err = step_max;
        if (k >= 180000 && step_max > late_err) late_err = step_max;
    }

    const double nrmse = sqrt(sum_sq / (double)n_stat) / fmax(max_amp, 1e-12);
    printf("  [7_200k] 200k steps (1200 cyc) | amp=%.2f max_err=%.2e nrmse=%.2e | "
           "early/late=%.2e/%.2e | req=%.2e app=%.2e\n",
           max_amp, max_err, nrmse, early_err, late_err, max_req, max_app);
    CHECK(nrmse < 5e-6);
    CHECK(late_err < 1e-3);
    CHECK(max_app < 5e-4);
}

/* 4. Section 12: Interleaved heterogeneous instances (N=0, N=5, N=32) with shared serialized workspace */
static void test_heterogeneous_interleaved_instances(void)
{
    static pidr_resonator_config_t r5[5], r32[32];
    static pidr_resonator_coeff_t c5[5], c32[32];
    static pidr_resonator_state_t s5[5], s32[32], ws_shared_s[32];
    for (size_t i = 0U; i < 5U; ++i) {
        r5[i] = (pidr_resonator_config_t){ 60.0f * (float)(i + 1U), 20.0f, 1.0f, 0.1f, 0.0f };
    }
    for (size_t i = 0U; i < 32U; ++i) {
        r32[i] = (pidr_resonator_config_t){ 50.0f * (float)(i + 1U), 15.0f, 1.0f, 0.0f, 0.0f };
    }

    pidr_config_t cfg0, cfg5, cfg32;
    memset(&cfg0, 0, sizeof(cfg0));
    cfg0.sample_rate_hz = 20000.0f;
    cfg0.kp = 2.0f; cfg0.ki = 50.0f; cfg0.output_min = -10.0f; cfg0.output_max = 10.0f;
    cfg0.anti_windup_tracking_time_s = 0.005f;

    cfg5 = cfg0; cfg5.ki = 0.0f; cfg5.resonators = r5; cfg5.resonator_count = 5U;
    cfg32 = cfg0; cfg32.resonators = r32; cfg32.resonator_count = 32U;

    pidr_model_storage_t ms5 = { c5, 5U }, ms32 = { c32, 32U };
    pidr_instance_storage_t is5 = { s5, 5U, NULL, 0U }, is32 = { s32, 32U, NULL, 0U };
    pidr_workspace_t ws_shared = { ws_shared_s, NULL, 32U };

    pidr_model_t m0, m5, m32;
    pidr_controller_t ctrl0, ctrl5, ctrl32;
    CHECK(pidr_prepare(&m0,  &cfg0,  NULL)  == PIDR_OK);
    CHECK(pidr_prepare(&m5,  &cfg5,  &ms5)  == PIDR_OK);
    CHECK(pidr_prepare(&m32, &cfg32, &ms32) == PIDR_OK);
    CHECK(pidr_init(&ctrl0,  &m0,  NULL,  NULL)       == PIDR_OK);
    CHECK(pidr_init(&ctrl5,  &m5,  &is5,  &ws_shared) == PIDR_OK);
    CHECK(pidr_init(&ctrl32, &m32, &is32, &ws_shared) == PIDR_OK);

    for (int k = 0; k < 50; ++k) {
        float u0 = 0.0f, u5 = 0.0f, u32 = 0.0f;
        CHECK(pidr_update(&ctrl0,  10.0f, 0.0f, &u0)  == PIDR_OK);
        CHECK(pidr_apply_tracking(&ctrl0, 5.0f) == PIDR_OK);
        CHECK(pidr_update(&ctrl5,  -8.0f, 0.0f, &u5)  == PIDR_OK);
        CHECK(pidr_apply_tracking(&ctrl5, -4.0f) == PIDR_OK);
        CHECK(pidr_update(&ctrl32, 12.0f, 0.0f, &u32) == PIDR_OK);
        CHECK(pidr_apply_tracking(&ctrl32, 6.0f) == PIDR_OK);
        CHECK(isfinite(u0) && isfinite(u5) && isfinite(u32));
        CHECK(ctrl0.sample_id == (uint32_t)(k + 1));
        CHECK(ctrl5.sample_id == (uint32_t)(k + 1));
        CHECK(ctrl32.sample_id == (uint32_t)(k + 1));
    }
}

int main(void)
{
    printf("=== Phase 7 Portability, Subnormal/FTZ, Jury & 200k-Sample Suite ===\n");
    test_subnormals_and_ftz();
    test_jury_extreme_ratios_and_boundary();
    test_prolonged_200k_intermittent_aw();
    test_heterogeneous_interleaved_instances();

    if (g_failures == 0) {
        printf("PASS: test_phase7_portability_numerical (%d checks)\n", g_checks);
        return 0;
    }
    fprintf(stderr, "FAIL: test_phase7_portability_numerical (%d failures)\n", g_failures);
    return 1;
}
