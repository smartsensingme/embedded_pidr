# Integração Nativa com ESP-IDF — `embedded_pidr` (Fase 8)

**Data**: 2026-12-04  
**SDK efetivamente testado**: ESP-IDF `v6.0` (`/Users/jalexdefranca/.espressif/v6.0/esp-idf`)  
**Toolchains testadas**: `xtensa-esp-elf-gcc` `15.2.0` (`esp-15.2.0_20251204`), `riscv32-esp-elf-gcc` `15.2.0` (`esp-15.2.0_20251204`)  
**Núcleo portátil**: Idêntico byte a byte ao núcleo ISO C99 validado na Fase 7 (`git diff 356eb38 -- include/ src/` = vazio; zero `IRAM_ATTR`, `DRAM_ATTR`, `esp_err.h`, `esp_attr.h`, `sdkconfig.h` ou dependências de framework).

---

## 1. Estrutura da Integração e Inclusão em Aplicações

Arquivos de integração no repositório (externos ao núcleo C99):
- `CMakeLists.txt` — arquivo dual: quando `ESP_PLATFORM` está definido, registra o componente via `idf_component_register()` com `SRCS` (os 7 arquivos de `src/`), `INCLUDE_DIRS "include"` e `LDFRAGMENTS "esp_idf/linker.lf"`, preservando `-std=c99 -Wall -Wextra -Wpedantic` (sem `-ffast-math` ou `-Ofast`). Quando `ESP_PLATFORM` não está definido, executa o build CMake genérico (estático ou compartilhado via `BUILD_SHARED_LIBS`).
- `idf_component.yml` — manifesto do componente (`version: "0.1.0"`, `license: "MIT"`, `dependencies: idf: ">=5.0"`). Ainda não publicado no ESP Component Registry.
- `Kconfig` — define `CONFIG_EMBEDDED_PIDR_IN_IRAM` (booleano, padrão `n`).
- `esp_idf/linker.lf` — fragmento de linker relocando seletivamente o caminho crítico via esquema `noflash` quando `EMBEDDED_PIDR_IN_IRAM = y`.
- `examples/esp_idf/` — três projetos reproduzíveis (`pid_basic`, `pidr_multiresonant` com verificação C++, e `pidr_iram_relocation`).
- `scripts/verify_esp_idf_elf.py` — auditoria automatizada de ELF/MAP (`readelf`, `nm`, `objdump`, `.map`).

### Como incluir em uma aplicação ESP-IDF

1. Adicione `embedded_pidr` em `components/embedded_pidr` ou via `EXTRA_COMPONENT_DIRS` no `CMakeLists.txt` raiz do projeto:
   ```cmake
   set(EXTRA_COMPONENT_DIRS "/caminho/para/embedded_pidr")
   ```
2. No `main/CMakeLists.txt`, declare `REQUIRES embedded_pidr`.
3. Inclua `#include "embedded_pidr.h"` em código C ou C++.

---

## 2. Compatibilidade de Versões do ESP-IDF

| Versão ESP-IDF | Classificação | Fundamento Técnico |
|---|---|---|
| **ESP-IDF 6.0** | **Efetivamente testada** | Compilação, linkedição e auditoria ELF/MAP executadas em 15 configurações (ESP32, ESP32-S3, ESP32-P4, ESP32-C3, ESP32-C6). |
| **ESP-IDF 5.x (`>=5.0`)** | **Compatível por análise** *(não testada empiricamente nesta máquina)* | O componente usa apenas `idf_component_register()`, `Kconfig`, `idf_component.yml`, `LDFRAGMENTS` com esquema `noflash` e headers padrão C99 — recursos estáveis desde ESP-IDF 4.4/5.0. Suporte a alvos varia por minor: `esp32`/`esp32s3`/`esp32c3` (`>=5.0`), `esp32c6` (`>=5.1`), `esp32p4` (`>=5.3`). |
| **ESP-IDF < 5.0** | **Não verificada / fora de escopo** | Série em fim de vida; não declarada no manifesto (`idf: ">=5.0"`). |

---

## 3. Configuração Kconfig e Relocação Seletiva (`esp_idf/linker.lf`)

Opção: **`CONFIG_EMBEDDED_PIDR_IN_IRAM`** (padrão **`n`**).

- Quando `n`: todo o código permanece em Flash (`.flash.text`), consumindo **0 B de IRAM**.
- Quando `y`: `esp_idf/linker.lf` aplica o esquema `noflash` (`text -> iram0_text` incluindo literal pools; `rodata -> dram0_data`) exclusivamente sobre:
  - `pidr_update` (`pidr_update`, `pidr_update_variable_dt`)
  - `pidr_pid_core` (`pidr_pid_eval_fixed`, `pidr_pid_eval_variable_dt`, `pidr_pid_commit`)
  - `pidr_resonator_core` (`pidr_resonator_eval`, `pidr_resonator_commit`)
  - `pidr_anti_windup` (`pidr_aw_*`, `pidr_apply_tracking`, `pidr_apply_tracking_for_sample`)
  - `pidr_lifecycle: pidr_get_sample_id` (apenas o leitor de `sample_id` de 26–30 B usado junto a `pidr_apply_tracking_for_sample`)
- Permanecem em **Flash**: `pidr_prepare`, `pidr_make_harmonics`, `pidr_validate_model`, `pidr_invalidate_model`, `pidr_init`, `pidr_attach_workspace`, `pidr_reset`, `pidr_invalidate_controller`, `pidr_get_diagnostics`.
- **Sem fallback silencioso**: em `CMakeLists.txt`, se `CONFIG_EMBEDDED_PIDR_IN_IRAM=y` for solicitado em alvo que não suporta relocação IRAM (ex.: `IDF_TARGET=linux`) ou se `esp_idf/linker.lf` estiver ausente, a configuração falha imediatamente com `FATAL_ERROR`.

---

## 4. Análise de FMA (`fmaf`), Dependências Externas e Objetivo A vs Objetivo B

Inspeção direta via `objdump -d`, `nm` e `readelf -S` nos executáveis com `CONFIG_EMBEDDED_PIDR_IN_IRAM=y` (ESP-IDF v6.0, otimização padrão `-Og`):

| Alvo | Arquitetura / FPU | `fmaf()` no hot path | `memcpy` | `memset` | `__divsf3` | `expm1f` | Objetivo A (Desempenho IRAM) | Objetivo B (Cache-off seguro no modo fixo exponencial) |
|---|---|---|---|---|---|---|---|---|
| **ESP32** | Xtensa LX6 (FPU SP) | **18× `madd.s`** (HW fused) | ROM (`0x4000c2c8`) | ROM (`0x4000c44c`) | **Flash** (só var-dt / Euler legado) | **Flash** (só var-dt exp.) | **Atendido** | **Atendido** (código/constantes; requer dados em DRAM interna) |
| **ESP32-S3** | Xtensa LX7 (FPU SP) | **18× `madd.s`** (HW fused) | ROM (`0x400011f4`) | ROM (`0x400011e8`) | ROM (`0x40002274`) | **Flash** (só var-dt exp.) | **Atendido** | **Atendido** (código/constantes; requer dados em DRAM interna) |
| **ESP32-P4** | RISC-V RV32IMAFDC (FPU SP/DP) | **18× `fmadd.s`** (HW fused) | IRAM (`0x4ff26b74`) | ROM (`0x4fc00268`) | HW `fdiv.s` (sem helper) | **Flash** (só var-dt exp.) | **Atendido** | **Atendido** (código/constantes; requer dados em DRAM interna) |
| **ESP32-C3** | RISC-V RV32IMC (sem FPU) | **0 HW** — chama `libm fmaf()` em **Flash** | IRAM (`0x40385ed2`) | ROM (`0x40000354`) | ROM (`0x400007bc`) | **Flash** (só var-dt exp.) | **Atendido (parcial)** | **NÃO atendido** para ressonadores/AW (chama `fmaf` em Flash) |
| **ESP32-C6** | RISC-V RV32IMAC (sem FPU) | **0 HW** — chama `libm fmaf()` em **Flash** | IRAM (`0x4080754c`) | ROM (`0x400004a8`) | ROM (`0x400008dc`) | **Flash** (só var-dt exp.) | **Atendido (parcial)** | **NÃO atendido** para ressonadores/AW (chama `fmaf` em Flash) |

### Restrições Críticas Documentadas

1. **Modo de intervalo fixo (`PIDR_TIMING_FIXED`, `PIDR_AW_EXPONENTIAL`)**:
   - Em **ESP32, ESP32-S3 e ESP32-P4**, `pidr_update()`, `pidr_apply_tracking()`, `pidr_apply_tracking_for_sample()` e `pidr_get_sample_id()` **não invocam nenhuma função em Flash** (nem `expm1f`, nem `__divsf3`, nem `fmaf` da `libm`). Todos os literal pools (Xtensa) e `.rodata` (RISC-V) das 4 unidades críticas ficam em `.iram0.text` e `.dram0.data`.
2. **Modo de intervalo variável (`PIDR_TIMING_VARIABLE`) e Euler legado (`PIDR_AW_EULER_LEGACY`)**:
   - `PIDR_TIMING_VARIABLE` com `PIDR_AW_EXPONENTIAL` chama `expm1f()` em **Flash** em todos os alvos (e `__divsf3` em Flash no ESP32). **Não é cache-off safe** sem relocação adicional de `libm`/`libgcc` pela aplicação. Não foram introduzidas aproximações matemáticas para eliminar `expm1f()`.
   - `PIDR_AW_EULER_LEGACY` no **ESP32** chama `__divsf3` em **Flash** (no ESP32-S3 está em ROM; no ESP32-P4 usa `fdiv.s` em hardware).
3. **Alvos sem FPU (ESP32-C3 / ESP32-C6)**:
   - Totalmente compatíveis funcionalmente, porém adequados apenas a frequências de controle mais baixas devido ao ponto flutuante por software (`__addsf3`/`__mulsf3` em ROM e `fmaf()` em Flash). Como `fmaf()` reside em Flash, execução com cache desabilitado em ressonadores/AW exigiria relocar `libm:s_fmaf` em um fragmento da aplicação.
4. **Posicionamento dos dados (responsabilidade da aplicação)**:
   - `CONFIG_EMBEDDED_PIDR_IN_IRAM=y` reloca apenas o **código e constantes somente leitura da biblioteca**. Não posiciona automaticamente os buffers fornecidos pela aplicação.
   - Para execução com cache desabilitado, a aplicação **DEVE** alocar `pidr_model_t`, `pidr_controller_t`, `coeffs[]`, `states[]`, `pidr_workspace_t`, `candidate_states[]`, `diag_resonator_outputs[]` e `candidate_outputs[]` em **DRAM interna** (ex.: variáveis estáticas com `DRAM_ATTR` ou `heap_caps_malloc(..., MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)`), **NUNCA em PSRAM/SPIRAM** (inacessível com cache de Flash/PSRAM desabilitado).
5. **Restrições de FPU em contexto de interrupção (ISR)**:
   - O `embedded_pidr` executa aritmética `float` (FPU). Em **ESP32 e ESP32-S3** (Xtensa com salvamento preguiçoso de contexto de FPU no FreeRTOS), instruções de FPU dentro de ISRs comuns causam `CoprocessorException` salvo restrições específicas do ESP-IDF. Recomenda-se executar o laço de controle em **tarefa de alta prioridade** (notificada por ISR via `xTaskNotifyFromISR`) ou verificar a documentação específica de FPU em ISR da versão do ESP-IDF e alvo utilizados (ex.: ESP32-P4 possui regras próprias de contexto FP em interrupções).

---

## 5. Matriz de Compilação e Consumo de Memória Medido (ESP-IDF v6.0, `-Og`)

### 5.1. Tamanhos reais das estruturas em 32 bits (Xtensa ESP32/S3 e RISC-V P4/C3/C6)

Medidos diretamente via compilação cruzada com `xtensa-esp32-elf-gcc`, `xtensa-esp32s3-elf-gcc` e `riscv32-esp-elf-gcc` (idênticos nas 3 ABIs de 32 bits):

| Estrutura | 32 bits (medido) | 64 bits host (Fase 7) |
|---|---:|---:|
| `pidr_model_t` | **96 B** | 112 B |
| `pidr_controller_t` | **104 B** | 128 B |
| `pidr_workspace_t` | **12 B** | 24 B |
| `pidr_diagnostics_t` | **48 B** | 48 B |
| `pidr_resonator_coeff_t` | **32 B** | 32 B |
| `pidr_resonator_state_t` | **8 B** | 8 B |
| `pidr_config_t` | **64 B** | 72 B |
| `pidr_resonator_config_t` | **20 B** | 20 B |

### 5.2. Comparação Flash vs IRAM (`examples/esp_idf/pidr_iram_relocation`, `libembedded_pidr.a` + App)

| Alvo | Modo | Lib IRAM | Lib Flash `.text` | Lib Flash `.rodata` | Lib DRAM `.rodata` | App IRAM/DIRAM `.text` | App Flash `.text` | Delta IRAM (App) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **ESP32** | `IN_IRAM=n` | `0 B` | `10.440 B` | `0 B` | `0 B` | `42.795 B` | `68.162 B` | — |
| **ESP32** | `IN_IRAM=y` | **`4.285 B`** | `6.167 B` | `0 B` | `0 B` | `47.103 B` | `63.866 B` | **`+4.308 B`** |
| **ESP32-S3** | `IN_IRAM=n` | `0 B` | `10.464 B` | `0 B` | `0 B` | `32.535 B` | `84.294 B` | — |
| **ESP32-S3** | `IN_IRAM=y` | **`4.309 B`** | `6.171 B` | `0 B` | `0 B` | `36.867 B` | `80.010 B` | **`+4.332 B`** |
| **ESP32-P4** | `IN_IRAM=n` | `0 B` | `10.042 B` | `560 B` | `0 B` | `51.296 B` | `99.318 B` | — |
| **ESP32-P4** | `IN_IRAM=y` | **`3.838 B`** | `6.198 B` | `560 B` | `4 B` | `55.136 B` | `95.496 B` | **`+3.840 B`** (+4 B `.data`) |
| **ESP32-C3** | `IN_IRAM=n` | `0 B` | `15.228 B` | `560 B` | `0 B` | — | — | — |
| **ESP32-C3** | `IN_IRAM=y` | **`7.148 B`** | `7.706 B` | `560 B` | `8 B` | — | — | `+7.148 B` (lib) |
| **ESP32-C6** | `IN_IRAM=n` | `0 B` | `15.212 B` | `560 B` | `0 B` | — | — | — |
| **ESP32-C6** | `IN_IRAM=y` | **`7.152 B`** | `7.690 B` | `560 B` | `8 B` | — | — | `+7.152 B` (lib) |

### 5.3. Avaliação de Tamanho para PID Puro (`examples/esp_idf/pid_basic`, Seção 18)

| Alvo | Total `libembedded_pidr.a` (`pid_basic`) | `pidr_resonator_core.c.obj` incorporado | `pidr_aw_apply_resonators` incorporado |
|---|---:|---:|---:|
| **ESP32** | `9.127 B` Flash | `699 B` | `180 B` |
| **ESP32-S3** | `9.143 B` Flash | `699 B` | `180 B` |
| **ESP32-P4** | `8.858 B` Flash `.text` + `560 B` `.rodata` | `704 B` | `152 B` |

- **Conclusão**: o custo do código ressonante incorporado em aplicações PID puro por despacho em tempo de execução é de ~`0,85–1,2 KB` de Flash/IRAM (além da preparação ressonante em Flash). Conforme diretriz da Fase 8, **nenhuma macro condicional ou duplicação do núcleo foi introduzida agora**; uma opção futura (ex.: `PIDR_ENABLE_RESONATORS` na Fase 10) poderá ser avaliada caso haja demanda em MCUs com severa restrição de IRAM/Flash.

---

## 6. Comandos Reproduzíveis de Build e Verificação ELF/MAP

```sh
# 1. Ativar ambiente ESP-IDF v6.0
source ~/.espressif/v6.0/esp-idf/export.sh

# 2. Compilar exemplo com IRAM habilitado (ex.: esp32, esp32s3, esp32p4)
idf.py -C examples/esp_idf/pidr_iram_relocation \
       -B examples/esp_idf/pidr_iram_relocation/build-esp32-iram \
       -DIDF_TARGET=esp32 \
       -DSDKCONFIG=examples/esp_idf/pidr_iram_relocation/build-esp32-iram/sdkconfig \
       build

# 3. Verificar posicionamento de símbolos, FMA, chamadas externas e tamanhos no ELF/MAP
python3 scripts/verify_esp_idf_elf.py \
       --elf examples/esp_idf/pidr_iram_relocation/build-esp32-iram/embedded_pidr_iram_relocation.elf \
       --map examples/esp_idf/pidr_iram_relocation/build-esp32-iram/embedded_pidr_iram_relocation.map \
       --toolchain-prefix xtensa-esp32-elf- \
       --expect-iram
```

---

## 7. Limitações e Validações Pendentes

- **Execução em hardware físico**: *Não executada* (nenhuma placa ESP32/S3/P4 conectada via USB neste ambiente). Compilação, linkedição e auditoria estática de ELF/MAP foram integralmente verificadas; testes em hardware físico e validação prática durante desabilitação de cache permanecem pendentes para a Fase 10 ou quando hardware estiver conectado.
- **ESP-IDF 5.x**: compatibilidade estabelecida por análise técnica; compilação empírica pendente para CI/ambiente com ESP-IDF 5.x instalado.
- **Benchmarks definitivos de ciclos/latência/jitter em MCU**: escopo da Fase 10.
