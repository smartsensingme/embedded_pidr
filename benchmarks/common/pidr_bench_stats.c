#include "pidr_bench_common.h"

#include <math.h>
#include <stddef.h>

static uint64_t default_diff(uint64_t start, uint64_t end) {
    return end - start;
}

static void sort_u64(uint64_t *arr, uint32_t n) {
    /* Shell sort: O(n^1.3), zero recursion, zero dynamic allocation. */
    for (uint32_t gap = n / 2U; gap > 0U; gap /= 2U) {
        for (uint32_t i = gap; i < n; ++i) {
            const uint64_t tmp = arr[i];
            uint32_t j = i;
            while (j >= gap && arr[j - gap] > tmp) {
                arr[j] = arr[j - gap];
                j -= gap;
            }
            arr[j] = tmp;
        }
    }
}

static double percentile_sorted(const uint64_t *sorted, uint32_t n, double p) {
    if (n == 0U) {
        return 0.0;
    }
    if (n == 1U) {
        return (double)sorted[0];
    }
    const double idx_f = p * (double)(n - 1U);
    const uint32_t lo = (uint32_t)idx_f;
    const uint32_t hi = (lo + 1U < n) ? (lo + 1U) : (n - 1U);
    const double frac = idx_f - (double)lo;
    return (double)sorted[lo] * (1.0 - frac) + (double)sorted[hi] * frac;
}

double pidr_bench_calibrate_overhead(const pidr_bench_platform_t *plat) {
    if (plat == NULL || plat->read_counter == NULL) {
        return 0.0;
    }
    uint64_t (*const diff_fn)(uint64_t, uint64_t) =
        (plat->counter_diff != NULL) ? plat->counter_diff : default_diff;

    uint64_t samples[PIDR_BENCH_OVERHEAD_TRIALS];
    for (uint32_t i = 0U; i < PIDR_BENCH_OVERHEAD_TRIALS; ++i) {
        const uint64_t t0 = plat->read_counter(plat->ctx);
        const uint64_t t1 = plat->read_counter(plat->ctx);
        samples[i] = diff_fn(t0, t1);
    }
    sort_u64(samples, PIDR_BENCH_OVERHEAD_TRIALS);
    return percentile_sorted(samples, PIDR_BENCH_OVERHEAD_TRIALS, 0.50);
}

void pidr_bench_compute_stats(const uint64_t *raw_samples,
                              uint32_t count,
                              double overhead,
                              pidr_bench_stats_t *out_stats) {
    if (out_stats == NULL) {
        return;
    }
    *out_stats = (pidr_bench_stats_t){0};
    if (raw_samples == NULL || count == 0U) {
        return;
    }

    static uint64_t sorted[PIDR_BENCH_LATENCY_SAMPLES];
    const uint32_t n = (count <= PIDR_BENCH_LATENCY_SAMPLES)
                           ? count
                           : (uint32_t)PIDR_BENCH_LATENCY_SAMPLES;

    double sum = 0.0;
    for (uint32_t i = 0U; i < n; ++i) {
        sorted[i] = raw_samples[i];
        double v = (double)raw_samples[i] - overhead;
        if (v < 0.0) {
            v = 0.0;
        }
        sum += v;
    }
    sort_u64(sorted, n);

    const double mean = sum / (double)n;
    double var_sum = 0.0;
    for (uint32_t i = 0U; i < n; ++i) {
        double v = (double)raw_samples[i] - overhead;
        if (v < 0.0) {
            v = 0.0;
        }
        const double d = v - mean;
        var_sum += d * d;
    }

    double min_v = (double)sorted[0] - overhead;
    double max_v = (double)sorted[n - 1U] - overhead;
    double med_v = percentile_sorted(sorted, n, 0.50) - overhead;
    double p95_v = percentile_sorted(sorted, n, 0.95) - overhead;
    double p99_v = percentile_sorted(sorted, n, 0.99) - overhead;
    if (min_v < 0.0) { min_v = 0.0; }
    if (max_v < 0.0) { max_v = 0.0; }
    if (med_v < 0.0) { med_v = 0.0; }
    if (p95_v < 0.0) { p95_v = 0.0; }
    if (p99_v < 0.0) { p99_v = 0.0; }

    out_stats->mean = mean;
    out_stats->median = med_v;
    out_stats->min_val = min_v;
    out_stats->max_obs = max_v;
    out_stats->stddev = (n > 1U) ? sqrt(var_sum / (double)(n - 1U)) : 0.0;
    out_stats->p95 = p95_v;
    out_stats->p99 = p99_v;
    out_stats->jitter_range = max_v - min_v;
    out_stats->jitter_p99 = (p99_v >= med_v) ? (p99_v - med_v) : 0.0;
    out_stats->sample_count = n;
    out_stats->overhead = overhead;
}
