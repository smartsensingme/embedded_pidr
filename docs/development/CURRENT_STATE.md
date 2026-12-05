# Estado Atual do Projeto — `embedded_pidr`

> **Documento de continuidade entre sessões.** Ler obrigatoriamente no início e atualizar ao final de toda sessão de trabalho (ver `AGENTS.md`).

- **Última atualização**: 2026-12-04
- **Versão preparada**: **`embedded_pidr v0.1.0`** *(pronta para distribuição pública mediante autorização de publicação; nenhum push, tag ou release remoto foi criado)*
- **Última fase concluída**: **Fase 11 — Documentação pública, CI e preparação da versão 0.1.0** *(Concluída e Validada; encerra o ciclo atual de desenvolvimento técnico)*
- **Próxima atividade futura (adiada — fora do escopo da `v0.1.0`)**: **Fase 12 — Validação física, benchmarks embarcados e otimizações fundamentadas em medições** (`ADR-020`; requer placas físicas conectadas)
- **Commit base anterior (Fase 10B)**: `fe30c63f75286314a5175f8b8a5f6ac814c84505`
- **Commit final da Fase 11 (`v0.1.0`)**: ver `git log -n 1`.

---

## 1. Repositórios de Referência Fixados (somente leitura em `.references/`)

| Componente | Commit Fixado |
|---|---|
| `esp_pid` | `6f0e5092a8a86089511c4040ce7396d34c43cef6` |
| `esp_pr` | `9203077344b0701a07ee18d96d42019bb94763fe` |
| `esp_anti_windup` | `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8` |

---

## 2. Estado Consolidado da Versão `0.1.0`

- **Núcleo portátil ISO C99 (`include/embedded_pidr.h`, `src/*.c`)**: **Congelado funcionalmente desde a Fase 7** (`git diff 356eb38 -- src/` vazio; `include/embedded_pidr.h` recebeu exclusivamente melhorias documentais Doxygen e cabeçalho SPDX-License-Identifier na Fase 11, sem nenhuma alteração em declarações, ABI ou lógica). **0 warnings** sob flags estritas em AppleClang 21.0.0 e GNU GCC 16.2.0, **0 tokens proibidos**.
- **Documentação pública**:
  - Raiz: `README.md` (EN), `README.pt-br.md` (PT-BR), `LICENSE` (MIT, `Copyright (c) 2026 Smart Sensing`), `NOTICE`, `CHANGELOG.md`, `Doxyfile`.
  - Guias em `docs/user/`: `QUICK_START.md`, `QUICK_START.pt-br.md`, `API_REFERENCE.md`, `MATHEMATICAL_ARCHITECTURE.md` (com diagramas SVG em `docs/user/images/`), `ANTI_WINDUP.md`, `EXTERNAL_TRACKING.md`, `MEMORY_SIZING.md`, `CMAKE_INTEGRATION.md`, `ESP_IDF_INTEGRATION.md`, `ZEPHYR_INTEGRATION.md`, `MIGRATION_GUIDE.md`, `BENCHMARKS.md`, `VALIDATION_AND_LIMITATIONS.md` (81 links internos verificados).
- **Exemplos públicos**:
  - CMake genérico (`examples/generic/`): `pid_pure.c`, `pr_pure.c`, `pidr_multiresonant.c` (60/180/300/420 Hz + tracking), `cpp_consumer.cpp`.
  - ESP-IDF (`examples/esp_idf/`): `pid_basic`, `pidr_multiresonant` (com C++), `pidr_iram_relocation`.
  - Zephyr (`examples/zephyr/`): `pid_basic`, `pidr_multiresonant`, `pidr_relocation` (overlays `nucleo_g474re` CCM e `nucleo_h743zi` ITCM/DTCM).
- **Integração Contínua (`.github/workflows/`)**:
  - `host-matrix.yml`, `esp-idf.yml`, `zephyr.yml` criados e validados sintaticamente via `PyYAML` (**ainda não executados remotamente no GitHub Actions**).
- **Testes efetivamente executados na Fase 11**:
  - AppleClang 21.0.0: **24/24 CTest** (Release + Long tests, Debug + ASan+UBSan), `BUILD_SHARED_LIBS=ON` + 4 exemplos genéricos sem `.references/`.
  - GNU GCC 16.2.0: **0 warnings** sob flags estritas C99 + **24/24 CTest** (Release).
  - ESP-IDF v6.0 (`esp32s3`, `pidr_iram_relocation`, `IN_IRAM=y`): build + `scripts/verify_esp_idf_elf.py` **VERIFICATION PASSED** (`18× HW FMA`, `4.309 B` IRAM / `6.171 B` Flash).
  - Zephyr 4.4.99 (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`): matriz completa + 7/7 testes negativos validados nas Fases 9 e 10A (`zephyr/` alterou apenas linha de comentário copyright).
  - Scripts Python (`analyze_benchmarks.py`, `verify_esp_idf_elf.py`, `verify_zephyr_elf.py`): `py_compile` OK.

---

## 3. Limitações Conhecidas e Pendências Pré-Publicação

1. **Validação física em microcontroladores (Fase 12 — adiada)**: não executada; nenhum ciclo de MCU, latência, jitter ou WCET embarcado é reivindicado na `v0.1.0`.
2. **Execução remota do CI**: workflows em `.github/workflows/` validados localmente via `PyYAML`, mas pendentes de primeira execução no GitHub Actions (incluindo confirmação empírica de Linux GCC/Clang, ESP-IDF 5.3/5.4 e Zephyr 3.7 LTS).
3. **Confirmação final de titular de copyright**: `LICENSE` e `NOTICE` utilizam `Copyright (c) 2026 Smart Sensing` conforme proposta — confirmar formalmente antes do push/publicação pública.
4. **Ações de publicação ainda não realizadas (aguardando autorização)**: `git push`, criação de tag `v0.1.0`, criação de GitHub Release e publicação opcional no ESP Component Registry.
5. **Arquivo externo local**: `instructions.md` permanece não rastreado no diretório local pertencente ao responsável (não incluído no commit).

---

## 4. Instruções para Continuidade Futura (Fase 12 — Validação Física)

Quando placas físicas (ESP32, ESP32-S3, ESP32-P4, STM32G474 `nucleo_g474re`, STM32H743 `nucleo_h743zi`) estiverem conectadas:
1. Ler `AGENTS.md`, este arquivo (`CURRENT_STATE.md`), `docs/development/BENCHMARK_INFRASTRUCTURE.md` e a seção **Fase 12** de `docs/development/ROADMAP.md`.
2. Compilar e gravar `benchmarks/esp_idf/` e `benchmarks/zephyr/` nos presets já prontos, capturar os CSVs seriais (43 colunas) e auditar com `python3 scripts/analyze_benchmarks.py --strict <csvs>`.
3. Verificar `V1..V9 = PASS` (2.453 checks), `path_verified = 1`, `coeff_hash` entre plataformas e consumo real de pilha antes de avaliar qualquer otimização (como `memcpy()` em STM32 ou `REQ-PERF-03`).
