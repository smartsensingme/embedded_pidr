# Guia de Início Rápido

> **Idiomas**: [English](QUICK_START.md) | **Português (Brasil)**

Este guia apresenta três exemplos completos e compiláveis, extraídos diretamente dos arquivos verificados em [`examples/generic/`](../../examples/generic/):

1. **PID Puro (`N == 0`)** — sem buffers ressonantes e sem workspace.
2. **PR Puro (`N == 1`)** — um ressonador em 60 Hz com compensação de fase e alocação estática.
3. **PIDR Multirressonante (`N == 4`)** — fundamental de 60 Hz e harmônicos em 180, 300 e 420 Hz com compensação de fase, anti-windup automático e tracking externo protegido por `sample_id`.

> **Aviso**: Os ganhos apresentados abaixo são meramente ilustrativos e **não** constituem uma sintonia universalmente adequada para qualquer planta física.

## Compilando os Exemplos (CMake Genérico)

```sh
cmake -S examples/generic -B build-examples -DCMAKE_BUILD_TYPE=Release
cmake --build build-examples
./build-examples/example_pid_pure
./build-examples/example_pr_pure
./build-examples/example_pidr_multiresonant
./build-examples/example_cpp_consumer
```

---

## 1. PID Puro (`N == 0`)

Arquivo compilável: [`examples/generic/pid_pure.c`](../../examples/generic/pid_pure.c)

No modo PID puro, a aplicação **não** precisa declarar `pidr_model_storage_t`, `pidr_instance_storage_t` nem `pidr_workspace_t` — basta passar `NULL`.

```c
#include <stdio.h>
#include <stdlib.h>
#include "embedded_pidr.h"

int main(void)
{
    pidr_config_t cfg = {
        .sample_rate_hz = 10000.0f,
        .kp = 1.5f,
        .ki = 40.0f,
        .kd = 0.0005f,
        .derivative_filter_tau_s = 0.002f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .maximum_dt_s = 0.0f,
        .aw_weight_i = 0.0f,
        .resonators = NULL,
        .resonator_count = 0U,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    pidr_err_t err = pidr_prepare(&model, &cfg, NULL);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_prepare falhou: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    pidr_controller_t ctrl;
    err = pidr_init(&ctrl, &model, NULL, NULL);
    if (err != PIDR_OK) {
        fprintf(stderr, "pidr_init falhou: %d\n", (int)err);
        return EXIT_FAILURE;
    }

    float measurement = 0.0f;
    for (int k = 0; k < 5; ++k) {
        float output = 0.0f;
        err = pidr_update(&ctrl, 1.0f, measurement, &output);
        if (err != PIDR_OK) {
            return EXIT_FAILURE;
        }
        measurement += 0.02f * (output - measurement);
        printf("k=%d u=%.6f y=%.6f\n", k, (double)output, (double)measurement);
    }
    return EXIT_SUCCESS;
}
```

---

## 2. PR Puro (`N == 1`, 60 Hz com Compensação de Fase)

Arquivo compilável: [`examples/generic/pr_pure.c`](../../examples/generic/pr_pure.c)

A macro `PIDR_DECLARE_RESONATOR_BUFFERS(pr60, 1U)` declara estaticamente os arrays tipados de coeficientes, estados, diagnósticos individuais opcionais e workspace transacional.

```c
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "embedded_pidr.h"

#define PR_RESONATOR_COUNT 1U

PIDR_DECLARE_RESONATOR_BUFFERS(pr60, PR_RESONATOR_COUNT);

int main(void)
{
    const pidr_resonator_config_t res_cfg[PR_RESONATOR_COUNT] = {
        {
            .frequency_hz = 60.0f,
            .kr = 25.0f,
            .damping_hz = 1.5f,
            .phase_lead_rad = 0.15f,
            .aw_weight = 0.0f,
        },
    };

    const pidr_config_t cfg = {
        .sample_rate_hz = 20000.0f,
        .kp = 1.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .derivative_filter_tau_s = 0.0f,
        .output_min = -15.0f,
        .output_max = 15.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .resonators = res_cfg,
        .resonator_count = PR_RESONATOR_COUNT,
        .derivative_source = PIDR_DERIVATIVE_ON_ERROR,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    if (pidr_prepare(&model, &cfg, &pr60_model_storage) != PIDR_OK) {
        return EXIT_FAILURE;
    }

    pidr_controller_t ctrl;
    if (pidr_init(&ctrl, &model, &pr60_instance_storage, &pr60_workspace) != PIDR_OK) {
        return EXIT_FAILURE;
    }

    for (int k = 0; k < 5; ++k) {
        const float ref = sinf(2.0f * 3.14159265f * 60.0f * ((float)k / 20000.0f));
        float output = 0.0f;
        if (pidr_update(&ctrl, ref, 0.0f, &output) != PIDR_OK) {
            return EXIT_FAILURE;
        }
        printf("k=%d ref=%.6f u=%.6f\n", k, (double)ref, (double)output);
    }
    return EXIT_SUCCESS;
}
```

---

## 3. PIDR Multirressonante (60, 180, 300 e 420 Hz + Tracking Externo)

Arquivo compilável: [`examples/generic/pidr_multiresonant.c`](../../examples/generic/pidr_multiresonant.c)

Demonstra `pidr_make_harmonics()` para a fundamental e 3º, 5º e 7º harmônicos, ações proporcional, integral e derivativa opcional, compensação de fase por ramo, anti-windup automático e tracking externo protegido por `sample_id`.

```c
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "embedded_pidr.h"

#define PIDR_HARMONIC_COUNT 4U

PIDR_DECLARE_RESONATOR_BUFFERS(grid60, PIDR_HARMONIC_COUNT);

int main(void)
{
    const unsigned orders[PIDR_HARMONIC_COUNT] = { 1U, 3U, 5U, 7U };
    const float kr[PIDR_HARMONIC_COUNT] = { 20.0f, 12.0f, 8.0f, 5.0f };
    const float damping_hz[PIDR_HARMONIC_COUNT] = { 1.5f, 2.0f, 2.5f, 3.0f };
    const float phase_lead_rad[PIDR_HARMONIC_COUNT] = { 0.05f, 0.15f, 0.25f, 0.35f };

    pidr_resonator_config_t res_cfg[PIDR_HARMONIC_COUNT];
    if (pidr_make_harmonics(res_cfg, PIDR_HARMONIC_COUNT, 60.0f,
                            orders, kr, damping_hz, phase_lead_rad, NULL) != PIDR_OK) {
        return EXIT_FAILURE;
    }

    const pidr_config_t cfg = {
        .sample_rate_hz = 20000.0f,
        .kp = 1.25f,
        .ki = 30.0f,
        .kd = 0.0002f,
        .derivative_filter_tau_s = 0.001f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .resonators = res_cfg,
        .resonator_count = PIDR_HARMONIC_COUNT,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    pidr_controller_t ctrl;
    if (pidr_prepare(&model, &cfg, &grid60_model_storage) != PIDR_OK) return EXIT_FAILURE;
    if (pidr_init(&ctrl, &model, &grid60_instance_storage, &grid60_workspace) != PIDR_OK) {
        return EXIT_FAILURE;
    }

    float applied_u = 0.0f;
    for (int k = 0; k < 5; ++k) {
        const float ref = 10.0f * sinf(2.0f * 3.14159265f * 60.0f * ((float)k / 20000.0f)) + 1.0f;
        float cmd_u = 0.0f;
        if (pidr_update(&ctrl, ref, 0.0f, &cmd_u) != PIDR_OK) return EXIT_FAILURE;

        const uint32_t sid = pidr_get_sample_id(&ctrl);
        float delta = cmd_u - applied_u;
        if (delta > 1.5f) delta = 1.5f;
        if (delta < -1.5f) delta = -1.5f;
        applied_u += delta;

        if (pidr_apply_tracking_for_sample(&ctrl, sid, applied_u) != PIDR_OK) {
            return EXIT_FAILURE;
        }
    }
    return EXIT_SUCCESS;
}
```

## Próximos Passos

- [Referência Completa da API (EN)](API_REFERENCE.md)
- [Gerenciamento e Dimensionamento de Memória (EN)](MEMORY_SIZING.md)
- [CMake (EN)](CMAKE_INTEGRATION.md) | [ESP-IDF (EN)](ESP_IDF_INTEGRATION.md) | [Zephyr RTOS (EN)](ZEPHYR_INTEGRATION.md)
