# Estado Atual do Projeto — `embedded_pidr`

> **Documento de continuidade entre sessões.** Ler obrigatoriamente no início e atualizar ao final de toda sessão de trabalho (ver `AGENTS.md`).

- **Última atualização**: 2026-12-04
- **Última fase concluída**: **Fase 8 — Integração nativa com ESP-IDF** *(Validada em compilação, linkedição e auditoria ELF/MAP; execução em hardware físico pendente por ausência de placa conectada)*
- **Próxima fase pendente**: **Fase 9 — Integração nativa com Zephyr RTOS** *(aguardando aprovação da Fase 8 e autorização explícita)*
- **Commit base anterior (Fase 7)**: `356eb38e8a5c8e5d1886dbdfbe9ebf9c3f8b7a11`
- **Commit da Fase 8**: ver `git log -n 1` após conclusão desta sessão.

---

## 1. Repositórios de Referência Fixados (somente leitura em `.references/`)

| Componente | Commit Fixado |
|---|---|
| `esp_pid` | `6f0e5092a8a86089511c4040ce7396d34c43cef6` |
| `esp_pr` | `9203077344b0701a07ee18d96d42019bb94763fe` |
| `esp_anti_windup` | `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8` |

---

## 2. Decisões Arquiteturais Vigentes (`docs/development/DECISIONS.md`)

- `ADR-002` a `ADR-018` aprovadas/implementadas (`ADR-001` substituída por `ADR-006`).
- Destaques: núcleo ISO C99 100% puro sem dependências de framework (`ADR-006`/`ADR-007`/`ADR-018`), preparação atômica em 2 passos com 0 B workspace (`ADR-007`), realização incremental SOGI-Tustin 0-ULP com `fmaf()` (`ADR-006`), anti-windup exponencial pós-amostra com política hierárquica $\beta = 0{,}5$ (`ADR-012`..`ADR-014`), tracking externo opcional com `sample_id` (`ADR-015`..`ADR-017`), e integração ESP-IDF externa via `LDFRAGMENTS` (`noflash`) sem atributos no núcleo (`ADR-018`).

---

## 3. Funcionalidades Implementadas e Validadas

- **Núcleo portátil C99 (`include/embedded_pidr.h`, `src/*.c`)**: congelado desde a Fase 7 (`0` bytes alterados na Fase 8), `0` warnings sob flags estritas, `0` símbolos proibidos.
  - Ciclo de vida, preparação em `double -> float`, validação estrita de Jury pós-quantização, diagnósticos opcionais (`pidr_prepare.c`, `pidr_lifecycle.c`, `pidr_diagnostics.c`).
  - Núcleo PID fixo/variável, núcleo ressonante incremental SOGI-Tustin ($N \ge 0$ arbitrário, com/sem fase), coordenação unificada PIDR, anti-windup centralizado e tracking externo opcional (`pidr_pid_core.c`, `pidr_resonator_core.c`, `pidr_anti_windup.c`, `pidr_update.c`).
- **Build CMake genérico**: biblioteca estática e compartilhada (`BUILD_SHARED_LIBS`), target `embedded_pidr::embedded_pidr`, C99 e C++17 sem `.references/`, 23/23 testes CTest aprovados em Release, Debug e ASan+UBSan.
- **Integração nativa ESP-IDF (Fase 8)**:
  - `CMakeLists.txt` (dual), `idf_component.yml` (`idf: ">=5.0"`), `Kconfig` (`CONFIG_EMBEDDED_PIDR_IN_IRAM`, padrão `n`), `esp_idf/linker.lf` (relocação seletiva `noflash` das 4 unidades críticas + `pidr_get_sample_id`).
  - Exemplos em `examples/esp_idf/{pid_basic,pidr_multiresonant,pidr_iram_relocation}` (C e C++).
  - Auditoria automatizada `scripts/verify_esp_idf_elf.py` aprovada em **15/15 builds ESP-IDF v6.0** (`esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6`).
  - Tamanhos reais 32 bits medidos: `pidr_model_t = 96 B`, `pidr_controller_t = 104 B`, `pidr_workspace_t = 12 B`.

---

## 4. Limitações e Pendências Conhecidas

- **Hardware físico ESP32/S3/P4**: nenhuma placa USB conectada; execução em hardware e teste prático de cache-off pendentes (Fase 10 ou quando hardware estiver disponível).
- **ESP-IDF 5.x**: compatibilidade por análise (`idf >= 5.0`); não compilado empiricamente por ausência de instalação local 5.x.
- **Alvos sem FPU (ESP32-C3/C6)**: `fmaf()` chama `libm` em Flash (não cache-off safe sem relocar `libm:s_fmaf`).
- **Modo variável (`PIDR_TIMING_VARIABLE`)**: chama `expm1f()` em Flash em todos os alvos (e `__divsf3` em Flash no ESP32).
- **Zephyr / STM32**: ainda não iniciado (Fase 9). `west` 1.5.0 detectado no host; verificar SDK Zephyr e `arm-none-eabi-gcc` ao iniciar a Fase 9.

---

## 5. Comandos Reproduzíveis

```sh
# Testes host (macOS Xcode SDK)
SDK=/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX.sdk
cmake -S . -B build-host -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT="$SDK" -DPIDR_BUILD_TESTS=ON
cmake --build build-host && ctest --test-dir build-host --output-on-failure

# Build + auditoria ELF/MAP ESP-IDF v6.0 (exemplo esp32 IRAM)
source ~/.espressif/v6.0/esp-idf/export.sh
idf.py -C examples/esp_idf/pidr_iram_relocation -B examples/esp_idf/pidr_iram_relocation/build-esp32-iram \
       -DIDF_TARGET=esp32 -DSDKCONFIG=examples/esp_idf/pidr_iram_relocation/build-esp32-iram/sdkconfig build
python3 scripts/verify_esp_idf_elf.py \
       --elf examples/esp_idf/pidr_iram_relocation/build-esp32-iram/embedded_pidr_iram_relocation.elf \
       --map examples/esp_idf/pidr_iram_relocation/build-esp32-iram/embedded_pidr_iram_relocation.map \
       --toolchain-prefix xtensa-esp32-elf- --expect-iram
```

---

## 6. Critérios de Aceitação da Próxima Fase (Fase 9 — Integração Zephyr RTOS)

1. Preservar integralmente `include/` e `src/` em ISO C99 puro (zero `#ifdef __ZEPHYR__`, zero `__ramfunc`, zero headers Zephyr).
2. Criar `zephyr/module.yml`, `zephyr/CMakeLists.txt` e `zephyr/Kconfig` com relocação opcional desabilitada por padrão e seleção automática/manual (`ITCM` / `CCM` / `SRAM`) via `zephyr_code_relocate()`, falhando explicitamente (sem fallback silencioso para Flash) se a região solicitada não existir no alvo.
3. Criar exemplos e overlays Devicetree para **STM32G474 (CCM SRAM)** e **STM32H7 (ITCM + documentação DTCM para dados)**.
4. Compilar e inspecionar ELF/MAP nos alvos disponíveis (ou registrar explicitamente ausência de Zephyr SDK/toolchain) sem quebrar CMake genérico nem ESP-IDF.
