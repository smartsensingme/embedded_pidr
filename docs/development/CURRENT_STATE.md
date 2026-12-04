# Estado Atual do Projeto — `embedded_pidr`

> **Documento de continuidade entre sessões.** Ler obrigatoriamente no início e atualizar ao final de toda sessão de trabalho (ver `AGENTS.md`).

- **Última atualização**: 2026-12-04
- **Última fase concluída**: **Fase 9 — Integração nativa com Zephyr RTOS** *(Validada em compilação, linkedição e auditoria ELF/MAP; execução em hardware físico pendente por ausência de placa conectada)*
- **Próxima fase pendente**: **Fase 10 — Benchmarks em microcontroladores e otimização final** *(aguardando aprovação da Fase 9 e autorização explícita)*
- **Commit base anterior (Fase 8)**: `ab6ff6cd2c87aca39486c32ff803bffd542e9f74`
- **Commit da Fase 9**: ver `git log -n 1` após conclusão desta sessão.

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

- **Núcleo portátil C99 (`include/embedded_pidr.h`, `src/*.c`)**: congelado desde a Fase 7 (`0` bytes alterados nas Fases 8 e 9), `0` warnings sob flags estritas, `0` símbolos proibidos.
- **Build CMake genérico**: biblioteca estática e compartilhada (`BUILD_SHARED_LIBS`), target `embedded_pidr::embedded_pidr`, C99 e C++17 sem `.references/`, **23/23 CTest** aprovados em Release e ASan+UBSan.
- **Integração nativa ESP-IDF (Fase 8, `ESP_IDF_INTEGRATION.md`)**: `CMakeLists.txt` dual, `idf_component.yml` (`idf: ">=5.0"`), `Kconfig` (`CONFIG_EMBEDDED_PIDR_IN_IRAM=n`), `esp_idf/linker.lf`, exemplos em `examples/esp_idf/`, auditoria `scripts/verify_esp_idf_elf.py` aprovada em 15/15 builds ESP-IDF v6.0 (revalidada em `esp32` IRAM na Fase 9).
- **Integração nativa Zephyr RTOS (Fase 9, `ZEPHYR_INTEGRATION.md`)**:
  - `zephyr/{module.yml,Kconfig,CMakeLists.txt}` (`CONFIG_EMBEDDED_PIDR_RELOCATE=n` padrão; `AUTO` ITCM→CCM executável e `MANUAL` validado; `NOKEEP` + `FILTER ".*pidr_get_sample_id"`; versão mínima proposta `>= 3.7 LTS`, testada em `4.4.99`).
  - Exemplos em `examples/zephyr/{pid_basic,pidr_multiresonant,pidr_relocation}` com overlays `nucleo_g474re.overlay` (`sram0` 96 KiB + `ccm0@0x10000000` 32 KiB) e `nucleo_h743zi.overlay` (`chosen { zephyr,itcm = &itcm; }`).
  - Auditoria `scripts/verify_zephyr_elf.py` aprovada em **9/9 configurações** (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`), **7/7 testes negativos** rejeitados com `FATAL_ERROR`, **18× `vfma.f32`** em hardware, pilha estática (`pidr_update` máx. `132 B`), `sizeof(pidr_model_t) = 84 B` (ARM AAPCS short enums).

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

## 6. Plano e Critérios de Aceitação da Próxima Fase (Fase 10 — Benchmarks Embarcados)

1. **Alvos**: ESP32, ESP32-S3, ESP32-P4 (ESP-IDF, contador de ciclos CPU) e STM32G474, STM32H743 (Zephyr, `DWT->CYCCNT`), mantendo o harness genérico de host (`benchmarks/generic/`).
2. **Matriz de memória**: Flash vs IRAM (ESP32/S3/P4); Flash vs CCM SRAM (STM32G474); Flash vs ITCM+SRAM vs ITCM+DTCM (STM32H743).
3. **Cenários separados**: operação não saturada, saturação (AW interno), tracking externo, compensação de fase (off/on), escalando $N \in \{0, 1, 3, 5, 16\}$ e comparando vs `esp_pid`/`esp_pr`/`esp_anti_windup` onde aplicável.
4. **Métricas**: ciclos de CPU (mediana, média, máximo, jitter), ciclos/tempo por ressonador, pilha, Flash/RAM, efeito de `-O2`/`-O3`/`-Os` e LTO (quando suportado).
5. **Critério de aceitação**: harnesses `benchmarks/esp_idf/` e `benchmarks/zephyr/` compiláveis e auditáveis (com execução física registrada quando hardware estiver conectado, ou explicitamente pendente se ausente), zero regressões numéricas ou de portabilidade C99.
