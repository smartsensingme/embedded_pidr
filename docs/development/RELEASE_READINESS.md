# Auditoria de Preparação para Lançamento — `embedded_pidr` (Fase 10B)

**Data**: 2026-12-04  
**Commit base auditado**: `7cbe5c985b373f67f7692ba93e4d18d3b380463e` (Fase 10A aprovada)  
**Escopo da primeira versão (`v0.1.0` / primeira versão pública)**: Concluída **sem depender de execução em hardware físico** (`ADR-020`). Validação física, medições de ciclos em MCU e otimizações dependentes de hardware foram transferidas para a futura **Fase 12** e não bloqueiam o lançamento.  
**Estado do núcleo portátil (`include/`, `src/`)**: **Congelado funcionalmente desde a Fase 7** (`git diff 356eb38 -- include/ src/` = `0` linhas; `0` defeitos bloqueadores encontrados).

---

## 1. Classificação Objetiva dos Requisitos do Projeto (`REQUIREMENTS.md`)

Legenda de classificação:
- **Host**: Implementado e validado no host (execução automatizada).
- **Cross**: Implementado e validado por compilação cruzada.
- **ELF/MAP**: Implementado e validado por auditoria automatizada de binários ELF/MAP.
- **Física Pendente**: Implementado, com validação física pendente (aceito na 1ª versão — Fase 12).
- **Fase 11**: Pendente para a Fase 11 (documentação pública, exemplos finais, licença, CI).
- **Fase 12**: Adiado para a futura Fase 12 (otimizações e medições físicas em hardware).

| ID | Prioridade | Classificação Atual | Evidência / Observação |
|---|---|---|---|
| `REQ-PORT-01` | OBR | **Host** + **Cross** | 0 warnings sob `-std=c99 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wcast-qual -Wundef` em **AppleClang 21.0.0** e **GNU GCC 16.2.0** (host), `xtensa-esp-elf-gcc 15.2.0`, `riscv32-esp-elf-gcc 15.2.0` e `arm-zephyr-eabi-gcc 14.3.0`. |
| `REQ-PORT-02` | OBR | **Host** + **Cross** | Grep estático limpo (`0` dependências de framework, SO, HAL, CMSIS, atributos de seção ou macros de plataforma em `include/` e `src/`). |
| `REQ-PORT-03` | OBR | **Host** + **Cross** | `test_cpp_compat`, consumidor externo C++17 sem `.references/`, exemplo ESP-IDF C++ (`pidr_multiresonant`). |
| `REQ-PORT-04` | OBR | **Host** + **Cross** | Build standalone (estático/compartilhado), consumidores externos C99/C++17 sem `.references/`, ESP-IDF e Zephyr compilam sem `esp_pid`/`esp_pr`/`esp_anti_windup`. |
| `REQ-PORT-05` | OBR | **Host** + **ELF/MAP** | Auditoria de símbolos (`nm -u`) confirma zero timers, threads, ISRs ou relógios internos. |
| `REQ-MATH-01` | OBR | **Host** | Todas as 16 combinações de `(P, I, D, R)`, superposição linear e saturação global única validadas (`test_phase5_*`, `test_phase6*`). |
| `REQ-MATH-02` | OBR | **Host** | Configurações degeneradas (`PIDR_PATH_NONE`, sem P, ganhos zero) validadas. |
| `REQ-MATH-03` | OBR | **Host** | Regressão contra `esp_pid` (`6f0e509`) validada (`test_phase3_pid_regression`, 32.444 checks). |
| `REQ-MATH-04` | OBR | **Host** + **ELF/MAP** | Pré-cálculo total em `pidr_prepare()`; zero transcendentais/divisões no caminho fixo (`pidr_update()`). |
| `REQ-MATH-05` | OBR | **Host** | `pidr_update_variable_dt()` validado para `N == 0` e rejeitado com `PIDR_ERR_UNSUPPORTED` quando `N > 0`. |
| `REQ-MATH-06` | OBR | **Host** | Retenção de estados e sinalização `last_dt_valid = false` para `dt_s <= 0` ou `dt_s >= maximum_dt_s` validadas. |
| `REQ-NUM-01` | OBR | **Host** + **ELF/MAP** + **Física Pendente** | Realização incremental SOGI-Tustin preservada byte a byte vs `esp_pr` (`9203077`, 0 ULP em coeficientes/estados/saídas; 658.324 checks). 18× HW FMA confirmadas em ELF (ESP32/S3/P4, STM32G474/H743). Execução física em MCU: Fase 12. |
| `REQ-NUM-02` | OBR | **Host** + **ELF/MAP** | Toda preparação (`tan`, `sin`, `cos`, `expm1`) em `double` isolada em `src/pidr_prepare.c` (Flash). |
| `REQ-NUM-03` | OBR | **Host** + **ELF/MAP** | Caminho crítico 100% `float`, zero `fcvt` para `double`, `fmaf()` preservado, fast-path `correction == 0.0f`. |
| `REQ-NUM-04` | OBR | **Host** | Caminhos especializados sem/com fase e `pidr_make_harmonics()` com `phase_lead_rad` opcional validados. |
| `REQ-NUM-05` | OBR | **Host** | Jury estrito pós-quantização validado inclusive na fronteira de colapso `float` (`100 kHz / 1 Hz / damping = 1e-13 Hz`). |
| `REQ-NUM-06` | OBR | **Host** + **Cross** | Zero `-ffast-math`/`-Ofast` em todos os alvos; `NaN`/`Inf`/overflow testados em todas as APIs. |
| `REQ-NUM-07` | OBR | **Host** | Distinção formal entre validação matemática vs `double` (`NRMSE = 1.07e-06` em 200k amostras) e regressão 0-ULP documentada em `NUMERICAL_VALIDATION.md`. |
| `REQ-MEM-01` | OBR | **Host** + **ELF/MAP** | Zero `malloc`/`calloc`/`realloc`/`free`/`alloca` e zero VLAs; validado sob ASan+UBSan e `nm -u`. |
| `REQ-MEM-02` | OBR | **Host** | Escalabilidade testada para `N = 0, 1, 3, 5, 16, 17, 32, 64, 128` sob Release, Debug e ASan+UBSan. |
| `REQ-MEM-03` | OBR | **Host** | Separação `pidr_model_t` / `pidr_controller_t` / `pidr_workspace_t` com compartilhamento validado. |
| `REQ-MEM-04` | OBR | **Host** | Capacidades, overflow `size_t` e aliasing verificados (`test_phase2_memory_lifecycle`, 70 checks). |
| `REQ-MEM-05` | OBR | **Host** | Modo PID puro (`N == 0`) aceita `storage = NULL` e `workspace = NULL` sem laços ressonantes. |
| `REQ-MEM-06` | OBR | **Host** | Atomicidade transacional verificada por `memcmp` bit a bit em `prepare`, `update` e `apply_tracking*`. |
| `REQ-AW-01` | OBR | **Host** | Anti-windup exponencial padrão (`-expm1`) e modo Euler legado opcional para PID puro validados. |
| `REQ-AW-02` | OBR | **Host** | Políticas `AUTO` (hierárquica $\beta = 0{,}5$) e `EXPLICIT` (invariante a escala), nunca corrigindo P ou D. |
| `REQ-AW-03` | OBR | **Host** | Projeção ortogonal (`track_p`, `track_q`) com fast-path `correction == 0.0f` e regressão vs `esp_pr`. |
| `REQ-AW-04` | OBR | **Host** | Equivalência controlada contra `esp_pid`, `esp_pr` e `esp_pid + esp_pr + esp_anti_windup` validada em malha aberta e fechada (`INTEGRATED_VALIDATION.md`). |
| `REQ-AW-05` | OBR | **Host** | `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` validados (residual, sem duplicação, retry após falha, rejeição de duplicatas/atrasos). |
| `REQ-PERF-01` | OBR | **Host** + **Física Pendente** | Complexidade $O(N)$ e pilha $O(1)$ verificadas no host e `-fstack-usage` ARM (`132 B` pior caso em `pidr_update`). Medição de ciclos em MCU: Fase 12. |
| `REQ-PERF-02` | OBR | **Host** + **Física Pendente** | Caminhos especializados validados no host e via `path_verified` em 46/46 casos. Comparação física em MCU: Fase 12. |
| `REQ-PERF-03` | DES | **Fase 12** | Exclusão condicional de funcionalidades (ex.: `PIDR_ENABLE_RESONATORS`) adiada intencionalmente para avaliação após medições físicas na Fase 12 (custo medido atual: ~`0,85–1,2 KB` em PID puro). |
| `REQ-PERF-04` | OBR | **Host** + **ELF/MAP** | Todas as 6 otimizações de caminho crítico preservadas e auditadas em disassembly. |
| `REQ-API-01` | OBR | **Host** | Prefixo `pidr_`, `pidr_err_t` próprio e estruturas públicas para alocação estática auditados. |
| `REQ-API-02` | OBR | **Host** | `pidr_get_diagnostics()` escalar e por ressonador (opcional) validado. |
| `REQ-INT-01` | OBR | **Host** | CMake estático/compartilhado, `add_subdirectory`, target `embedded_pidr::embedded_pidr`, CTest 24/24. |
| `REQ-INT-02` | OBR | **Cross** + **ELF/MAP** + **Física Pendente** | ESP-IDF v6.0 validado em compilação + ELF/MAP (`esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6`). ESP-IDF 5.x: análise técnica (CI na Fase 11). Execução física: Fase 12. |
| `REQ-INT-03` | OBR | **Cross** + **ELF/MAP** + **Física Pendente** | Zephyr 4.4.99 validado em compilação + ELF/MAP + 7/7 testes negativos (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`). Zephyr 3.7 LTS: análise técnica (CI na Fase 11). Execução física: Fase 12. |
| `REQ-DOC-01` | OBR | **Host** *(Fase 11 concluída)* | `README.md`, `README.pt-br.md`, `LICENSE`, `NOTICE`, `CHANGELOG.md`, `Doxyfile`, 13 guias em `docs/user/` (81 links verificados), exemplos CMake/ESP-IDF/Zephyr e 3 workflows em `.github/workflows/` (PyYAML validado; execução remota pendente de push). |

---

## 2. Defeitos Bloqueadores de Lançamento

- **Defeitos bloqueadores reais encontrados**: **Nenhum (`0`)**.
- **Observações menores não bloqueadoras (endereçadas na Fase 11 — documentação)**:
  1. Em `include/embedded_pidr.h`, expandir comentários Doxygen (sem alterar código, ABI ou assinaturas) para: (a) documentar no enum `PIDR_AW_EULER_LEGACY` que `N > 0` e `pidr_apply_tracking*()` retornam `PIDR_ERR_UNSUPPORTED` e que a saída é recomposta na mesma amostra; (b) explicitar em `pidr_apply_tracking*()` que `actual_output` não é clampado automaticamente; (c) documentar em `pidr_diagnostics_t` que `integral` e `resonant_total` refletem os termos pré-AW da amostra, enquanto os estados internos pós-AW/pós-tracking residem em `pidr_controller_t`; (d) remover o rótulo interno `"Phases 3–6"` da linha 385.
  2. Em `Kconfig` (ESP-IDF), mencionar no texto de `help` de `CONFIG_EMBEDDED_PIDR_IN_IRAM` que `pidr_lifecycle: pidr_get_sample_id` também é relocado via `esp_idf/linker.lf`.
  3. Criar o arquivo raiz `LICENSE` (MIT) com titular de copyright/ano confirmados pelo proprietário + atribuição explícita aos três repositórios originais (`esp_pid`, `esp_pr`, `esp_anti_windup`) e harmonizar cabeçalhos SPDX.
- **Limitações aceitas explicitamente para a primeira versão** *(não bloqueadoras)*:
  - Ausência de execução e benchmarks em hardware físico (transferidos para a Fase 12 conforme `ADR-020`).
  - Compatibilidade com ESP-IDF 5.x e Zephyr 3.7 LTS baseada em análise técnica até execução em CI na Fase 11.
  - Dependência de `memcpy()` em Flash nos STM32 (`N > 0`) via `__memcpy_veneer`, de `expm1f()` em Flash no modo variável exponencial e de `fmaf()` da `libm` em Flash nos alvos sem FPU (ESP32-C3/C6).

---

## 3. Matriz Consolidada de Compatibilidade

| Alvo / Ambiente | Classificação Exata | Evidência Registrada |
|---|---|---|
| **macOS arm64 — AppleClang 21.0.0** | **1. Testado mediante execução no host** | 24/24 CTest (Release, Debug, ASan+UBSan, `-O2`/`-O3`/`-Os`/`-O3 -flto`), Long tests, static+shared, C99+C++17 externos sem `.references/`, 56/56 CSV `analyze_benchmarks.py --strict`. |
| **macOS arm64 — GNU GCC 16.2.0 (Homebrew)** | **1. Testado mediante execução no host** | 0 warnings sob flags estritas C99, **24/24 CTest aprovados** em Release. |
| **Linux x86_64/arm64 (GCC / LLVM Clang)** | **4. Compatibilidade avaliada por análise técnica** | ISO C99 estrito sem extensões POSIX/Apple no núcleo; confirmação automatizada planejada no CI da Fase 11. |
| **ESP-IDF v6.0** (`esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6`) | **2. Compilação cruzada + 3. Auditoria ELF/MAP** *(5. Física pendente)* | 15 builds (Fase 8) + 7 builds benchmark (Fase 10A) 100% `VERIFICATION PASSED` em `verify_esp_idf_elf.py`. |
| **ESP-IDF 5.x (`>=5.0`)** | **4. Compatibilidade avaliada por análise técnica** | APIs usadas (`idf_component_register`, `LDFRAGMENTS` `noflash`, `Kconfig`, `idf_component.yml`) estáveis desde 5.0; confirmação planejada no CI da Fase 11. |
| **Zephyr 4.4.99 / SDK 1.0.1** (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`) | **2. Compilação cruzada + 3. Auditoria ELF/MAP** *(5. Física pendente)* | 9 builds exemplo + 7/7 testes negativos (Fase 9) + 7 builds benchmark (Fase 10A) auditados por `verify_zephyr_elf.py`. |
| **Zephyr 3.7 LTS (e 4.0–4.3)** | **4. Compatibilidade avaliada por análise técnica** | Recursos `zephyr_code_relocate(NOKEEP, FILTER)` e macros `dt_*` estáveis desde 3.7 LTS; confirmação planejada no CI da Fase 11. |
| **Hardware físico (ESP32/S3/P4/C3/C6, STM32G474/H743)** | **5. Validação física ainda não realizada** | Transferida para a Fase 12 (`ADR-020`). |

---

## 4. Consolidação do Consumo de Memória (Biblioteca vs Aplicações)

### 4.1. Estruturas da Biblioteca (`sizeof` medido)

| Estrutura | Host 64b (`AppleClang`) | ESP-IDF 32b (`xtensa`/`riscv32`) | Zephyr ARM 32b (`arm-zephyr-eabi`, `-fshort-enums`) |
|---|---:|---:|---:|
| `pidr_model_t` | `112 B` | `96 B` | `84 B` *(-12 B: 4 enums × 3 B)* |
| `pidr_controller_t` | `128 B` | `104 B` | `104 B` |
| `pidr_workspace_t` | `24 B` | `12 B` | `12 B` |
| `pidr_diagnostics_t` | `48 B` | `48 B` | `48 B` |
| `pidr_resonator_coeff_t` | `32 B` | `32 B` | `32 B` |
| `pidr_resonator_state_t` | `8 B` | `8 B` | `8 B` |
| `pidr_config_t` | `72 B` | `64 B` | `52 B` *(-12 B: 4 enums × 3 B)* |
| `pidr_resonator_config_t` | `20 B` | `20 B` | `20 B` |

- **Memória marginal por ressonador (`N`)**: `+32 B` no modelo (`coeffs[]`), `+8 B` na instância (`states[]`, ou `+12 B` com `diag_resonator_outputs[]`), `+8 B` no workspace (`candidate_states[]`, ou `+12 B` com `candidate_outputs[]`), **`0 B`** de workspace de preparação.
- **Memória por instância adicional compartilhando modelo**: `104 B` (32 bits) + `8*N B` (ou `12*N B` com diagnósticos individuais); workspace pode ser compartilhado sob acesso serializado.

### 4.2. Código e Pilha da Biblioteca (`libembedded_pidr.a` — excluindo código/dados de exemplos e benchmarks)

| Plataforma / Otimização | Flash (sem relocação) | Relocado (IRAM / CCM / ITCM) | Flash restante (com relocação) | Pilha Estática Pior Caso (`pidr_update` / `apply_tracking` / `prepare`) |
|---|---:|---:|---:|---|
| Host arm64 (`-O2` / `-Os`) | `10.640 B` / `10.092 B` | *(hot path: `4.764 B` / `4.688 B`)* | — | `160 B` / `96 B` / `320 B` *(estimativa `sp`)* |
| ESP32 (`-O2` bench / `-Og` ex.) | `9.727 B` / `10.440 B` | **`4.003 B`** / **`4.285 B`** (IRAM) | `5.732 B` / `6.167 B` | Pilha RT real medida na Fase 12 (`uxTaskGetStackHighWaterMark`) |
| ESP32-S3 (`-O2` bench / `-Og` ex.) | `9.739 B` / `10.464 B` | **`4.023 B`** / **`4.309 B`** (IRAM) | `5.728 B` / `6.171 B` | Pilha RT real medida na Fase 12 |
| ESP32-P4 (`-O2` / `-Os` / `-Og`) | `8.220 B` (`-Os`) / `10.042 B` (`-Og`) | **`3.452 B`** (`-O2`) / **`3.838 B`** (`-Og`) (IRAM + 4 B DRAM) | `6.706 B` / `6.198 B` | Pilha RT real medida na Fase 12 |
| ESP32-C3 / C6 (`-Og`, sem FPU) | `15.228 B` / `15.212 B` | `7.148 B` / `7.152 B` (IRAM + 8 B DRAM) | `7.706 B` / `7.690 B` | — |
| STM32G474 (`-Os` ex. / `-O2` bench) | `8.760 B` / `9.300 B` | **`3.888 B`** (`-Os`) / **`4.288 B`** (`-O2`) (CCM) | `4.894 B` (`-Os`) | **`132 B`** / **`56 B`** / **`384 B`** (`-fstack-usage`, $O(1)$) |
| STM32H743 (`-Os` ex. / `-O2` bench) | `7.718 B` / `7.956 B` | **`3.848 B`** (`-Os`) / **`4.832 B`** (`-O2`) (ITCM) | `3.714 B` (`-Os`) | Estática $O(1)$; DTCM app exemplo `556 B` (`N=3`), benchmark `9.956 B` (`N=128`) *(dados da aplicação, não obrigatórios da lib)* |

---

## 5. Dependências Externas do Caminho Crítico (Resumo Consolidado)

| Dependência | Onde Ocorre | ESP32 / S3 / P4 (IRAM) | ESP32-C3 / C6 (sem FPU) | STM32G474 (CCM) / STM32H743 (ITCM) |
|---|---|---|---|---|
| `fmaf()` | Ressonadores, AW | HW `madd.s` / `fmadd.s` (18× inline) | `libm` em **Flash** | HW `vfma.f32` (18× inline) |
| `memcpy()` | `pidr_resonator_commit` (`N > 0`), `apply_tracking` (`N > 0`) | ROM (ESP32/S3) / IRAM (P4) | IRAM | `picolibc` em **Flash** via `__memcpy_veneer` |
| `memset()` | Apenas init/reset (Flash) | ROM (fora do hot path) | ROM (fora do hot path) | Flash (fora do hot path) |
| `expm1f()` | Apenas `PIDR_TIMING_VARIABLE` + `PIDR_AW_EXPONENTIAL` saturado | `libm` em **Flash** | `libm` em **Flash** | `libm` em **Flash** via `__expm1f_veneer` |
| `__divsf3` | Apenas `PIDR_TIMING_VARIABLE` ou `PIDR_AW_EULER_LEGACY` | **Flash** (ESP32) / ROM (S3) / HW `fdiv.s` (P4) | ROM | HW `vdiv.f32` |
| Literal pools / `.rodata` | Constantes do hot path | `.iram0.text` / `.dram0.data` | `.iram0.text` / `.dram0.data` | `.ccm_text_reloc` / `.itcm_text_reloc` (`RODATA=y`) |

- **Distinção obrigatória**: Relocação para memória de baixa latência (Objetivo A) ≠ independência absoluta da Flash ≠ execução segura com cache desabilitado (Objetivo B). **Execução com cache desabilitado ainda não foi validada experimentalmente em hardware.**

---

## 6. Relação de Símbolos Públicos para a Documentação da Fase 11

- **Tipos enum (6)**: `pidr_err_t`, `pidr_derivative_source_t`, `pidr_timing_mode_t`, `pidr_anti_windup_mode_t`, `pidr_aw_weight_mode_t`, `pidr_exec_path_t`.
- **Estruturas (9)**: `pidr_resonator_config_t`, `pidr_config_t`, `pidr_resonator_coeff_t`, `pidr_resonator_state_t`, `pidr_model_storage_t`, `pidr_instance_storage_t`, `pidr_workspace_t`, `pidr_model_t`, `pidr_diagnostics_t`, `pidr_controller_t` *(10 structs ao todo)*.
- **Macro auxiliar (1)**: `PIDR_DECLARE_RESONATOR_BUFFERS(prefix, count)`.
- **Funções públicas (14)**:
  - Preparação/Ciclo de vida (Flash): `pidr_prepare`, `pidr_validate_model`, `pidr_invalidate_model`, `pidr_init`, `pidr_attach_workspace`, `pidr_reset`, `pidr_invalidate_controller`, `pidr_make_harmonics`.
  - Tempo real (hot path relocável): `pidr_update`, `pidr_update_variable_dt`, `pidr_apply_tracking`, `pidr_get_sample_id`, `pidr_apply_tracking_for_sample`.
  - Diagnósticos (Flash): `pidr_get_diagnostics`.

---

## 7. Plano de Documentação Pública e Integração Contínua (Fase 11)

### 7.1. Documentação Pública (voltada ao usuário final, sem exigir leitura de `docs/development/`)
- `README.md` (EN) e `README.pt-br.md` (PT-BR): visão geral, instalação rápida (CMake, ESP-IDF, Zephyr), início rápido PID/PR/PIDR, resumo de memória e aviso transparente de estado da validação física.
- `docs/user/` (ou seções estruturadas): Referência completa da API (14 funções, 10 structs, 6 enums, 1 macro), Fundamentação matemática (SOGI-Tustin incremental, fase, AW exponencial, pesos `AUTO`/`EXPLICIT`, tracking externo), Dimensionamento de memória e compartilhamento de modelos/workspaces, Guias de integração (CMake, ESP-IDF + IRAM/DRAM, Zephyr + CCM/ITCM/DTCM + FPU/ISR), Guia de migração (`esp_pid`, `esp_pr`, `esp_anti_windup` → `embedded_pidr`), Limitações numéricas/operacionais, e Guia de benchmarks (`benchmarks/`).
- `LICENSE` (MIT com atribuições explícitas aos 3 originais, mediante confirmação de titular/ano) e `CHANGELOG.md`.
- Catálogo final de exemplos reproduzíveis (CMake genérico, ESP-IDF e Zephyr cobrindo P/PI/PID, PR, PIDR, fase, AW, tracking, compartilhamento e relocação).

### 7.2. Integração Contínua (GitHub Actions — sem hardware físico obrigatório)
1. **`host-matrix.yml`** (Ubuntu Linux + macOS):
   - Compiladores: **GNU GCC** e **LLVM Clang** (Linux) + **AppleClang** (macOS).
   - Configurações: Release (`-O2`, `-O3`, `-Os`), Debug (`-O0`), ASan+UBSan, `PIDR_BUILD_LONG_TESTS=ON`, `BUILD_SHARED_LIBS=OFF/ON`, C++17 (`test_cpp_compat`), consumidores externos C99/C++17 **sem `.references/`**, e verificação estática de warnings/tokens proibidos.
2. **`esp-idf.yml`** (containers oficiais `espressif/idf`):
   - `v6.0` (e `v5.3`/`v5.4` para confirmar empiricamente compatibilidade `>=5.0`): build de exemplos + `scripts/verify_esp_idf_elf.py` em `esp32`, `esp32s3`, `esp32p4`.
3. **`zephyr.yml`** (container oficial Zephyr SDK):
   - Zephyr `3.7 LTS` (para confirmar empiricamente compatibilidade `>=3.7`) e versão recente (`4.x`): build de `examples/zephyr/pidr_relocation` em `nucleo_g474re` (CCM) e `nucleo_h743zi` (ITCM+DTCM) + `scripts/verify_zephyr_elf.py`.
- Nota: nenhum workflow será declarado aprovado antes de efetivamente executado.
