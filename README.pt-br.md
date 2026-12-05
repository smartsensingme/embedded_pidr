# embedded_pidr

> **Idiomas**: [English](README.md) | **Português (Brasil)**

**Versão**: `0.1.0` | **Licença**: [MIT](LICENSE) | **Padrão**: ISO C99 (compatível com C++)

`embedded_pidr` é uma biblioteca autônoma e portátil em ISO C99 que implementa um controlador digital unificado **Proporcional, Integral, Derivativo e Multirressonante (PIDR)** para sistemas embarcados e aplicações de propósito geral.

> **Aviso de Escopo de Validação (`v0.1.0`)**: A versão `embedded_pidr v0.1.0` é funcionalmente completa dentro do escopo planejado e amplamente verificada por execução no host (AppleClang e GNU GCC, incluindo ASan/UBSan e testes numéricos prolongados), compilação cruzada e auditorias automatizadas de binários ELF/MAP para ESP-IDF e Zephyr RTOS. **A execução física e as medições de ciclos em microcontroladores ainda não foram realizadas** (adiadas para a Fase 12). Esta versão não é certificada para aplicações críticas de segurança e não reivindica desempenho embarcado experimentalmente comprovado em hardware.

---

## Principais Funcionalidades

- **Núcleo ISO C99 Puro**: Zero dependências de sistemas operacionais, frameworks (ESP-IDF, Zephyr, FreeRTOS), HALs, CMSIS, timers, interrupções ou atributos específicos de compilador/seção. Compatível com C++ (`extern "C"`).
- **Zero Alocação Dinâmica**: Sem `malloc`, `calloc`, `realloc`, `free`, `alloca` ou VLAs. Toda a memória é dimensionada e possuída explicitamente pela aplicação.
- **Sem Limite Global Fixo de Ressonadores**: Quantidade arbitrária `N >= 0` usando capacidades em `size_t`. O modo PID puro (`N == 0`) não exige buffers ressonantes nem workspace e não executa laços ressonantes.
- **Estrutura Unificada**: Suporta todas as 16 combinações de `(P, I, D, R)` com uma única ação proporcional comum, uma única saturação global e seleção estática do caminho de execução na preparação.
- **Ressonadores SOGI-Tustin Incrementais de Alta Precisão**:
  - Preserva a realização numérica incremental SOGI-Tustin (`k1, k2, ke, g, cp, cq, track_p, track_q`) com prewarping individual (`g = tan(pi * f / fs)`).
  - Preparação dos coeficientes em `double` (`pidr_prepare`) e execução periódica em `float` utilizando `fmaf()`, sem transcendentais nem divisões no caminho crítico de intervalo fixo.
  - Compensação de fase opcional por ramo (`cp = cos(phi)`, `cq = -sin(phi)`) com caminho rápido dedicado sem fase.
  - Validação estrita de estabilidade de Jury após quantização diretamente sobre os coeficientes em `float`.
- **Anti-Windup Interno Centralizado**: Back-calculation exponencial pós-amostra (`alpha_aw = -expm1(-Ts / Tt)`) distribuído entre estados dinâmicos elegíveis (integrador e ressonadores ativos; nunca P ou D) por política automática hierárquica ou pesos explícitos, além do modo opcional `PIDR_AW_EULER_LEGACY` para PID puro (`N == 0`).
- **Tracking Externo Opcional de Atuador**: Correção baseada no residual (`actual_output - u_sat`), evitando duplicação do anti-windup interno, com API simples (`pidr_apply_tracking`) e protegida por identificador de amostra (`pidr_apply_tracking_for_sample`).
- **Modelos Compartilháveis e Atualizações Transacionais**: `pidr_model_t` imutável compartilhável por múltiplas instâncias `pidr_controller_t`, com `pidr_workspace_t` garantindo que falhas de validação ou overflow numérico preservem integralmente o estado anterior.
- **Relocação Seletiva Externa ao Núcleo**: Posicionamento opcional apenas do caminho crítico de tempo real em RAM de baixa latência via mecanismos externos — ESP-IDF `linker.lf` (IRAM/DRAM) e Zephyr `zephyr_code_relocate()` (STM32G474 CCM SRAM, STM32H743 ITCM/DTCM) — sem alterar nenhum arquivo C99 do núcleo.

---

## Configurações de Controladores Suportadas

Qualquer combinação de P, I, D (filtrada sobre erro ou medição) e `N >= 0` ramos ressonantes:
- **Família PID pura (`N == 0`)**: `P`, `PI`, `PD`, `PID` (intervalo fixo ou variável `dt_s`).
- **Família PR pura (`ki == 0`, `kd == 0`, `N > 0`)**: `R`, `PR` (com ou sem compensação de fase).
- **Família PIDR unificada (`N > 0`)**: `IR`, `DR`, `PIR`, `PDR`, `IDR`, `PIDR` (intervalo fixo, com ou sem fase).

---

## Exemplo Mínimo Funcional (PID Puro)

Compilado e verificado em [examples/generic/pid_pure.c](examples/generic/pid_pure.c):

```c
#include <stdio.h>
#include "embedded_pidr.h"

int main(void) {
    pidr_config_t cfg = {
        .sample_rate_hz = 10000.0f,
        .kp = 1.5f,
        .ki = 40.0f,
        .kd = 0.0005f,
        .derivative_filter_tau_s = 0.002f,
        .output_min = -10.0f,
        .output_max = 10.0f,
        .anti_windup_tracking_time_s = 0.005f,
        .resonators = NULL,
        .resonator_count = 0U,
        .derivative_source = PIDR_DERIVATIVE_ON_MEASUREMENT,
        .timing_mode = PIDR_TIMING_FIXED,
        .anti_windup_mode = PIDR_AW_EXPONENTIAL,
        .aw_weight_mode = PIDR_AW_WEIGHTS_AUTO,
    };

    pidr_model_t model;
    pidr_controller_t ctrl;
    if (pidr_prepare(&model, &cfg, NULL) != PIDR_OK) return 1;
    if (pidr_init(&ctrl, &model, NULL, NULL) != PIDR_OK) return 1;

    float output = 0.0f;
    if (pidr_update(&ctrl, 1.0f, 0.0f, &output) != PIDR_OK) return 1;
    printf("u = %.6f\n", (double)output);
    return 0;
}
```

Para exemplos completos e compiláveis de **PID**, **PR** e **PIDR 60/180/300/420 Hz**, consulte o [Guia de Início Rápido](docs/user/QUICK_START.pt-br.md).

---

## Visão Geral da Arquitetura

| Conceito | Resumo | Guia Detalhado |
|---|---|---|
| **Gerenciamento de Memória** | Separação estrita entre `pidr_model_t` imutável, `pidr_controller_t` mutável, `pidr_workspace_t` transacional e diagnósticos opcionais por ressonador. `0 B` de workspace de preparação. | [Memory Sizing (EN)](docs/user/MEMORY_SIZING.md) |
| **Anti-Windup Interno** | Back-calculation exponencial pós-amostra com política automática hierárquica (50%/50% em PIDR) ou pesos explícitos; projeção ortogonal em `(p, q)`. | [Anti-Windup (EN)](docs/user/ANTI_WINDUP.md) |
| **Tracking Externo** | Realimentação opcional do residual do atuador (`actual_output - u_sat`) com retry após falha e proteção por `sample_id`. | [External Tracking (EN)](docs/user/EXTERNAL_TRACKING.md) |
| **Relocação de Código** | Desabilitada por padrão. Habilitada externamente via `CONFIG_EMBEDDED_PIDR_IN_IRAM` (ESP-IDF) ou `CONFIG_EMBEDDED_PIDR_RELOCATE` (Zephyr). | [ESP-IDF (EN)](docs/user/ESP_IDF_INTEGRATION.md) / [Zephyr (EN)](docs/user/ZEPHYR_INTEGRATION.md) |

---

## Compatibilidade Verificada e Estado da Validação

| Categoria | Escopo Efetivamente Verificado |
|---|---|
| **1. Execução no Host** | macOS arm64 com **AppleClang 21.0.0** (Release, Debug, ASan+UBSan, testes numéricos prolongados até 2,5M amostras) e **GNU GCC 16.2.0** (Release), bibliotecas estática e compartilhada, consumidores externos C99 e C++17 sem `.references/`. |
| **2. Compilação Cruzada** | **ESP-IDF v6.0** (`esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6`) e **Zephyr 4.4.99 / SDK 1.0.1** (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`). |
| **3. Auditoria ELF/MAP** | Verificação automatizada de posicionamento em IRAM/DRAM, CCM SRAM, ITCM/DTCM, 18× instruções FMA em hardware (`madd.s`/`fmadd.s`/`vfma.f32`), dependências em Flash e pilha estática ARM (`<= 132 B` em `pidr_update`). |
| **4. Compatibilidade por Análise** | Linux GCC/Clang, ESP-IDF `5.x` (`>=5.0`) e Zephyr `3.7 LTS` (`>=3.7`) — workflows de CI fornecidos em `.github/workflows/` (ainda não executados remotamente). |
| **5. Execução Física em Hardware** | **Ainda não realizada.** Adiada para a Fase 12. |

Consulte [Estado de Validação e Limitações (EN)](docs/user/VALIDATION_AND_LIMITATIONS.md) para a matriz completa de evidências e restrições operacionais.

---

## Documentação

- **Início Rápido**: [Início Rápido (PT-BR)](docs/user/QUICK_START.pt-br.md) | [Quick Start (EN)](docs/user/QUICK_START.md)
- **API e Fundamentos** *(em inglês, idioma técnico principal)*:
  - [Referência Completa da API](docs/user/API_REFERENCE.md) (e geração opcional via `doxygen Doxyfile`)
  - [Fundamentação Matemática](docs/user/MATHEMATICAL_ARCHITECTURE.md)
  - [Anti-Windup Centralizado](docs/user/ANTI_WINDUP.md)
  - [Tracking Externo de Atuador](docs/user/EXTERNAL_TRACKING.md)
  - [Gerenciamento e Dimensionamento de Memória](docs/user/MEMORY_SIZING.md)
- **Integrações**:
  - [Integração CMake Convencional](docs/user/CMAKE_INTEGRATION.md)
  - [Integração ESP-IDF](docs/user/ESP_IDF_INTEGRATION.md)
  - [Integração Zephyr RTOS](docs/user/ZEPHYR_INTEGRATION.md)
- **Migração, Benchmarks e Validação**:
  - [Guia de Migração (`esp_pid`, `esp_pr`, `esp_anti_windup`)](docs/user/MIGRATION_GUIDE.md)
  - [Infraestrutura de Benchmarks](docs/user/BENCHMARKS.md)
  - [Estado de Validação e Limitações](docs/user/VALIDATION_AND_LIMITATIONS.md)
  - [Changelog](CHANGELOG.md)

---

## Relação com os Projetos Originais e Licenciamento

O `embedded_pidr` unifica e evolui três componentes ESP-IDF anteriores, removendo todas as dependências de framework e o limite fixo de ressonadores:
- `esp_pid` (`6f0e5092a8a86089511c4040ce7396d34c43cef6`)
- `esp_pr` (`9203077344b0701a07ee18d96d42019bb94763fe`)
- `esp_anti_windup` (`ba7b730507b0d64069be29a1cc1d0da25bb3f2b8`)

O `embedded_pidr` possui **zero dependência de compilação ou execução** sobre esses componentes. É licenciado sob a **Licença MIT** — consulte [LICENSE](LICENSE) e [NOTICE](NOTICE) para detalhes completos de copyright e atribuições.
