# Estado Atual do Projeto — `embedded_pidr`

> **Documento de continuidade entre sessões.** Ler obrigatoriamente no início e atualizar ao final de toda sessão de trabalho (ver `AGENTS.md`).

- **Última atualização**: 2026-12-04
- **Última fase concluída**: **Fase 10B — Auditoria técnica final e preparação para lançamento** *(Validada no host com AppleClang 21.0.0 e GNU GCC 16.2.0 — 24/24 CTest Release, Debug, ASan+UBSan e Long tests; núcleo congelado desde a Fase 7 com 0 defeitos bloqueadores; `RELEASE_READINESS.md` criado; `ADR-020` registrado)*
- **Próxima fase pendente**: **Fase 11 — Documentação, integração contínua e preparação da primeira versão pública** *(aguardando autorização após aprovação da Fase 10B; não depende de hardware físico)*
- **Atividade futura (fora do escopo da 1ª versão)**: **Fase 12 — Validação física, benchmarks embarcados e otimizações fundamentadas em medições** (`ADR-020`)
- **Commit base anterior (Fase 10A)**: `7cbe5c985b373f67f7692ba93e4d18d3b380463e`
- **Commit da Fase 10B**: ver `git log -n 1` após conclusão desta sessão.

---

## 1. Repositórios de Referência Fixados (somente leitura em `.references/`)

| Componente | Commit Fixado |
|---|---|
| `esp_pid` | `6f0e5092a8a86089511c4040ce7396d34c43cef6` |
| `esp_pr` | `9203077344b0701a07ee18d96d42019bb94763fe` |
| `esp_anti_windup` | `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8` |

---

## 2. Decisões Arquiteturais Vigentes (`docs/development/DECISIONS.md`)

- `ADR-002` a `ADR-020` aprovadas/implementadas (`ADR-001` substituída por `ADR-006`).
- **Decisão mais recente (`ADR-020`)**: concluir a primeira versão pública do `embedded_pidr` sem depender de execução em hardware físico, preservando congelamento funcional do núcleo e transferindo medições físicas e otimizações dependentes de hardware para a futura **Fase 12**.

---

## 3. Funcionalidades Implementadas, Auditadas e Validadas

- **Núcleo portátil C99 (`include/embedded_pidr.h`, `src/*.c`)**: congelado desde a Fase 7 (`git diff 356eb38 -- include/ src/` vazio), **0 warnings** sob flags estritas em **AppleClang 21.0.0** e **GNU GCC 16.2.0**, **0 tokens proibidos**, **0 defeitos bloqueadores**.
- **Build CMake genérico**: biblioteca estática e compartilhada (`BUILD_SHARED_LIBS`), target `embedded_pidr::embedded_pidr`, consumidores externos C99 e C++17 sem `.references/`, **24/24 CTest** aprovados em AppleClang 21.0.0 (Release, Debug, ASan+UBSan, Long tests) e GNU GCC 16.2.0 (Release).
- **Integração nativa ESP-IDF (Fase 8, `ESP_IDF_INTEGRATION.md`)**: `CMakeLists.txt` dual, `idf_component.yml` (`idf: ">=5.0"`), `Kconfig` (`CONFIG_EMBEDDED_PIDR_IN_IRAM=n`), `esp_idf/linker.lf`, exemplos em `examples/esp_idf/`, 15 + 7 builds validados em ESP-IDF v6.0 + `scripts/verify_esp_idf_elf.py`.
- **Integração nativa Zephyr RTOS (Fase 9, `ZEPHYR_INTEGRATION.md`)**: `zephyr/{module.yml,Kconfig,CMakeLists.txt}`, exemplos em `examples/zephyr/`, overlays STM32G474/H743, 9 + 7 builds e 7/7 testes negativos validados em Zephyr 4.4.99 + `scripts/verify_zephyr_elf.py`.
- **Infraestrutura de benchmarks embarcados (Fase 10A, `BENCHMARK_INFRASTRUCTURE.md`)**: 46 casos `N=0..128` + 10 casos originais + `V1..V9` (2.453 checks) + runners host/ESP-IDF/Zephyr + `scripts/analyze_benchmarks.py --strict`, preservada integralmente para a Fase 12.
- **Auditoria de preparação para lançamento (Fase 10B, `docs/development/RELEASE_READINESS.md`)**: classificação de todos os requisitos, consumo consolidado de memória, dependências do caminho crítico, matriz de compatibilidade, auditoria de repositório/licenciamento e planos detalhados das Fases 11 e 12.

---

## 4. Limitações e Pendências Conhecidas

- **Validação física em hardware real (ESP32/S3/P4 e STM32G474/H743)**: *não executada*; explicitamente aceita como limitação da primeira versão e transferida para a futura **Fase 12** (`ADR-020`).
- **Versões anteriores de SDKs**: ESP-IDF 5.x (`>=5.0`) e Zephyr `3.7 LTS` avaliados por análise técnica; confirmação empírica planejada no CI da **Fase 11**.
- **Dependências em Flash no caminho crítico**: `memcpy()` em Flash nos STM32 (`N > 0`, via `__memcpy_veneer`), `expm1f()` em Flash no modo variável exponencial, `__divsf3` em Flash no ESP32 (modo variável/Euler legado) e `fmaf()` da `libm` em Flash nos alvos sem FPU (ESP32-C3/C6). Execução com cache desabilitado não foi validada fisicamente.
- **Entregáveis da Fase 11**: `README.md` (EN), `README.pt-br.md` (PT-BR), `LICENSE` (MIT com confirmação de titular/ano + atribuições), `CHANGELOG.md`, documentação pública da API/usuário, catálogo final de exemplos, pequenos ajustes de Doxygen em `embedded_pidr.h` e `help` em `Kconfig`, e workflows de GitHub Actions.

---

## 5. Comandos Reproduzíveis

```sh
# Testes host — AppleClang (macOS Xcode SDK)
SDK=/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX.sdk
cmake -S . -B build-host -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT="$SDK" -DPIDR_BUILD_TESTS=ON
cmake --build build-host && ctest --test-dir build-host --output-on-failure

# Testes host — GNU GCC 16 (Homebrew)
cmake -S . -B build-gcc16 -DCMAKE_C_COMPILER=/opt/homebrew/bin/gcc-16 -DCMAKE_CXX_COMPILER=/opt/homebrew/bin/g++-16 -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT="$SDK" -DPIDR_BUILD_TESTS=ON
cmake --build build-gcc16 && ctest --test-dir build-gcc16 --output-on-failure
```

---

## 6. Plano e Critérios de Aceitação da Próxima Fase (Fase 11 — Documentação, CI e 1ª Versão Pública)

1. **Documentação pública completa**: `README.md` (EN), `README.pt-br.md` (PT-BR), referência da API (14 funções, 10 structs, 6 enums, 1 macro), fundamentação matemática, dimensionamento de memória, guias CMake/ESP-IDF/Zephyr, guia de migração dos 3 originais, limitações numéricas/operacionais, estado transparente da validação física e guia de benchmarks.
2. **Licenciamento e metadados**: criar `LICENSE` (MIT, após confirmação de titular/ano) com atribuições aos 3 projetos originais e `CHANGELOG.md`; aprimorar comentários Doxygen em `include/embedded_pidr.h` (sem alterar código/ABI) e `help` em `Kconfig`.
3. **Exemplos finais**: consolidar catálogo reproduzível de exemplos (CMake, ESP-IDF, Zephyr).
4. **Integração contínua (GitHub Actions)**: criar workflows para matriz host (GCC/Clang, C99/C++, Release/Debug, ASan+UBSan, Long tests, static/shared, consumidores externos sem `.references/`), ESP-IDF (`5.x`/`6.x` + `verify_esp_idf_elf.py`) e Zephyr (`3.7 LTS`/`4.x` + `verify_zephyr_elf.py`), sem exigir hardware físico.
