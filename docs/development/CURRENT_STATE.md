# Estado Atual do Projeto — `embedded_pidr`

> **Documento de continuidade entre sessões.** Ler obrigatoriamente no início e atualizar ao final de toda sessão de trabalho (ver `AGENTS.md`).

- **Última atualização**: 2026-12-04
- **Última fase concluída**: **Fase 10A — Infraestrutura de benchmarks embarcados** *(Validada no host, em 24/24 CTest Release+ASan/UBSan, em 7/7 builds+auditorias ELF/MAP ESP-IDF v6.0 e em 7/7 builds+auditorias ELF/MAP Zephyr 4.4.99; execução física em MCU pendente para a Fase 10B)*
- **Próxima fase pendente**: **Fase 10B — Medições físicas em microcontroladores, análise comparativa e otimizações** *(aguardando disponibilidade de hardware físico e aprovação da Fase 10A)*
- **Commit base anterior (Fase 9)**: `ce00501291baec5d689c5cc6ca687d874d55b784`
- **Commit da Fase 10A**: ver `git log -n 1` após conclusão desta sessão.

---

## 1. Repositórios de Referência Fixados (somente leitura em `.references/`)

| Componente | Commit Fixado |
|---|---|
| `esp_pid` | `6f0e5092a8a86089511c4040ce7396d34c43cef6` |
| `esp_pr` | `9203077344b0701a07ee18d96d42019bb94763fe` |
| `esp_anti_windup` | `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8` |

---

## 2. Decisões Arquiteturais Vigentes (`docs/development/DECISIONS.md`)

- `ADR-002` a `ADR-019` aprovadas/implementadas (`ADR-001` substituída por `ADR-006`).
- Destaques: núcleo ISO C99 100% puro sem dependências de framework (`ADR-006`/`ADR-007`/`ADR-018`/`ADR-019`), preparação atômica em 2 passos com 0 B workspace (`ADR-007`), realização incremental SOGI-Tustin 0-ULP com `fmaf()` (`ADR-006`), anti-windup exponencial pós-amostra com política hierárquica $\beta = 0{,}5$ (`ADR-012`..`ADR-014`), tracking externo opcional com `sample_id` (`ADR-015`..`ADR-017`), integração ESP-IDF externa via `LDFRAGMENTS` (`ADR-018`), e integração Zephyr externa via `zephyr_code_relocate()` com validações estritas de memória executável, anti-sobreposição STM32G4 e ECC ITCM STM32H7 (`ADR-019`).

---

## 3. Funcionalidades Implementadas e Validadas

- **Núcleo portátil C99 (`include/embedded_pidr.h`, `src/*.c`)**: congelado desde a Fase 7 (`0` bytes alterados nas Fases 8, 9 e 10A), `0` warnings sob flags estritas, `0` símbolos proibidos.
- **Build CMake genérico**: biblioteca estática e compartilhada (`BUILD_SHARED_LIBS`), target `embedded_pidr::embedded_pidr`, C99 e C++17 sem `.references/`, **24/24 CTest** aprovados em Release e ASan+UBSan (incluindo `test_phase10a_bench_validation` com `2.453/2.453` checks).
- **Integração nativa ESP-IDF (Fase 8, `ESP_IDF_INTEGRATION.md`)**: `CMakeLists.txt` dual, `idf_component.yml` (`idf: ">=5.0"`), `Kconfig` (`CONFIG_EMBEDDED_PIDR_IN_IRAM=n`), `esp_idf/linker.lf`, exemplos em `examples/esp_idf/`, auditoria `scripts/verify_esp_idf_elf.py` aprovada.
- **Integração nativa Zephyr RTOS (Fase 9, `ZEPHYR_INTEGRATION.md`)**: `zephyr/{module.yml,Kconfig,CMakeLists.txt}`, exemplos em `examples/zephyr/`, overlays STM32G474/H743, `scripts/verify_zephyr_elf.py`.
- **Infraestrutura de benchmarks embarcados (Fase 10A, `BENCHMARK_INFRASTRUCTURE.md`)**:
  - Núcleo compartilhado `benchmarks/common/` (46 casos padronizados `N=0..128`, 10 casos de comparação com originais fixados, verificação de caminhos em runtime, hash FNV-1a dos coeficientes `float`, validação numérica embarcada `V1..V9`, CSV de 43 colunas).
  - Runners `benchmarks/generic/bench_generic_runner.c`, `benchmarks/esp_idf/` (7/7 builds+ELF/MAP PASS em `esp32`, `esp32s3`, `esp32p4`, Flash/IRAM, `-O2`/`-O3`/`-Os`, originais) e `benchmarks/zephyr/` (7/7 builds+ELF/MAP validados em `nucleo_g474re` Flash/CCM/LTO e `nucleo_h743zi` Flash/ITCM/DTCM).
  - Script `scripts/analyze_benchmarks.py` validado (`--strict`, 56/56 linhas host).
  - Investigação ABI `sizeof(pidr_model_t)`: diferença `84 B` (Zephyr ARM) vs `96 B` (ESP-IDF Xtensa/RISC-V) comprovadamente causada por `-fshort-enums` (4 enums × 3 B), não por hardware ARM vs RISC-V.

---

## 4. Limitações e Pendências Conhecidas

- **Hardware físico (ESP32/S3/P4 e STM32G474/H743)**: nenhuma placa USB conectada; execução física, validação prática de cache-off e medições de ciclos pertencem à Fase 10 (ou quando hardware estiver disponível).
- **Versões anteriores de SDKs**: ESP-IDF 5.x (`>=5.0`) e Zephyr `3.7 LTS` avaliados por análise; compilação empírica pendente em CI.
- **Veneers/Flash no Zephyr**: em `N > 0`, `pidr_resonator_commit` chama `memcpy()` em Flash via `__memcpy_veneer` (e `expm1f()` em Flash no modo variável via `__expm1f_veneer`). `CONFIG_LTO` é mutuamente exclusivo com `CONFIG_CODE_DATA_RELOCATION` no Zephyr.

---

## 5. Comandos Reproduzíveis

```sh
# Testes host (macOS Xcode SDK)
SDK=/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX.sdk
cmake -S . -B build-host -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT="$SDK" -DPIDR_BUILD_TESTS=ON
cmake --build build-host && ctest --test-dir build-host --output-on-failure

# Build + auditoria ELF/MAP Zephyr (STM32G474 CCM SRAM)
source ~/.zephyr/exports.sh
west build -p always -b nucleo_g474re -d build-zephyr/g474-ccm examples/zephyr/pidr_relocation -- \
  -DZEPHYR_EXTRA_MODULES="$(pwd)" -DEXTRA_CONF_FILE="prj_relocate.conf"
python3 scripts/verify_zephyr_elf.py \
  --elf build-zephyr/g474-ccm/zephyr/zephyr.elf \
  --map build-zephyr/g474-ccm/zephyr/zephyr.map \
  --toolchain-prefix "$ZEPHYR_SDK_INSTALL_DIR/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-" \
  --expect-region CCM --expect-get-sample-id-relocated --expect-fma

# Build + auditoria ELF/MAP Zephyr (STM32H743 ITCM + DTCM)
west build -p always -b nucleo_h743zi -d build-zephyr/h743-itcm-dtcm examples/zephyr/pidr_relocation -- \
  -DZEPHYR_EXTRA_MODULES="$(pwd)" -DEXTRA_CONF_FILE="prj_relocate.conf;prj_dtcm.conf"
python3 scripts/verify_zephyr_elf.py \
  --elf build-zephyr/h743-itcm-dtcm/zephyr/zephyr.elf \
  --map build-zephyr/h743-itcm-dtcm/zephyr/zephyr.map \
  --toolchain-prefix "$ZEPHYR_SDK_INSTALL_DIR/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-" \
  --expect-region ITCM --expect-get-sample-id-relocated --expect-data-region DTCM --expect-fma
```

---

## 6. Plano e Critérios de Aceitação da Próxima Fase (Fase 10B — Medições Físicas e Otimizações)

1. **Execução física e captura CSV**: executar `benchmarks/esp_idf/` em ESP32, ESP32-S3, ESP32-P4 (Flash vs IRAM, `-O2`/`-O3`/`-Os`/`-Og`, com/sem originais) e `benchmarks/zephyr/` em STM32G474 (Flash vs CCM vs Flash+LTO) e STM32H743 (Flash+SRAM vs ITCM+SRAM vs ITCM+DTCM).
2. **Validação embarcada e equivalência de coeficientes**: verificar `V1..V9 = PASS` e comparar `# COEFF_DIGEST` / `coeff_hash` via `scripts/analyze_benchmarks.py --strict`.
3. **Experimentos de otimização fundamentados em medições físicas**: avaliar `pidr_resonator_commit()` (`memcpy` em Flash nos STM32), impacto de exclusão de código ressonante em PID puro e opções de compilação — aplicando alterações no núcleo apenas se comprovadamente benéficas e com regressão completa.
