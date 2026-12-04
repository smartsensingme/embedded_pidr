# Integração Nativa com Zephyr RTOS — `embedded_pidr` (Fase 9)

**Data**: 2026-12-04  
**Versão Zephyr efetivamente testada**: Zephyr RTOS `4.4.99` (`v4.4.0-3838-gab92232cfcd1`)  
**SDK / Toolchain efetivamente utilizados**: Zephyr SDK `1.0.1` (`arm-zephyr-eabi-gcc 14.3.0`, GNU ld `2.43.1`), West `v1.5.0`, CMake `4.5.0`, DTC `1.8.1`, Python `3.13.13`  
**Núcleo portátil**: Idêntico byte a byte ao núcleo ISO C99 validado na Fase 7 (`git diff ab6ff6c -- include/ src/` = vazio; zero `__ramfunc`, `#ifdef __ZEPHYR__`, headers Zephyr/CMSIS ou atributos de seção).

---

## 1. Estrutura do Módulo Nativo e Inclusão em Aplicações

Arquivos de integração externa (100% fora de `include/` e `src/`):
- `zephyr/module.yml` — registra o repositório como módulo nativo Zephyr (`name: embedded_pidr`, `cmake: zephyr`, `kconfig: zephyr/Kconfig`).
- `zephyr/Kconfig` — opções `CONFIG_EMBEDDED_PIDR`, `CONFIG_EMBEDDED_PIDR_RELOCATE` (padrão `n`), modo de seleção (`AUTO` / `MANUAL`), `CONFIG_EMBEDDED_PIDR_MEMORY_REGION`, `CONFIG_EMBEDDED_PIDR_RELOCATE_RODATA`, `CONFIG_EMBEDDED_PIDR_RELOCATE_GET_SAMPLE_ID` e `CONFIG_EMBEDDED_PIDR_RELOCATE_NOKEEP`.
- `zephyr/CMakeLists.txt` — compila exatamente os mesmos 7 arquivos C99 em `src/` sob `-std=c99 -Wall -Wextra -Wpedantic`, valida regiões de memória no Devicetree e aplica `zephyr_code_relocate()` seletivamente.
- `examples/zephyr/` — três projetos reproduzíveis (`pid_basic`, `pidr_multiresonant`, `pidr_relocation`) com overlays Devicetree para `nucleo_g474re` (CCM SRAM) e `nucleo_h743zi` (ITCM + DTCM).
- `scripts/verify_zephyr_elf.py` — auditoria automatizada de ELF, `.map`, regiões `MEMORY`, VMA/LMA, `data_copy_xip_relocation`, `vfma.f32`, chamadas externas, veneers e consumo de memória.

### Formas nativas de inclusão

1. **Via `ZEPHYR_EXTRA_MODULES` (sem alterar o workspace West)**:
   ```sh
   west build -b nucleo_g474re examples/zephyr/pid_basic -- \
     -DZEPHYR_EXTRA_MODULES=/caminho/para/embedded_pidr
   ```
2. **Via manifesto West (`west.yml` de aplicação ou workspace)**:
   ```yaml
   manifest:
     projects:
       - name: embedded_pidr
         url: <url-ou-caminho-do-repositorio>
         revision: main
         path: modules/lib/embedded_pidr
   ```
3. **Na aplicação**: habilitar `CONFIG_EMBEDDED_PIDR=y` em `prj.conf` e incluir `#include "embedded_pidr.h"` em C ou C++. Nenhuma dependência sobre `esp_pid`, `esp_pr` ou `esp_anti_windup` é exigida.

---

## 2. Compatibilidade de Versões do Zephyr RTOS

| Versão Zephyr | Classificação | Fundamento Técnico |
|---|---|---|
| **Zephyr 4.4.99 (`main`)** | **Confirmada por compilação e auditoria ELF/MAP** | Compilada e auditada em 8 configurações (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`) + 7 testes negativos. |
| **Zephyr 3.7 LTS e 4.0–4.3** | **Avaliada por análise** *(não compilada localmente)* | Utiliza apenas `zephyr/module.yml`, `zephyr_library_named()`, `zephyr_code_relocate()` com `NOKEEP` e `FILTER` (introduzido no Zephyr 3.5/3.6), `dt_comp_path()` / `dt_prop()` / `dt_has_chosen()` / `dt_chosen()` / `dt_reg_addr()` / `dt_reg_size()` e `compatible = "zephyr,memory-region"` — todos estabilizados até o **Zephyr 3.7 LTS**. |
| **Zephyr < 3.7** | **Não verificada** | Versões anteriores a 3.5 não possuem `FILTER` ou `NOKEEP` completos em `zephyr_code_relocate()` ou usam variantes legadas de macros `dt_*`. |

**Versão mínima proposta**: **Zephyr >= 3.7 LTS** (justificada tecnicamente pelos recursos `NOKEEP` e `FILTER` de `zephyr_code_relocate()` e pela API CMake `dt_comp_path()`/`zephyr,memory-region`, sem inflar artificialmente para 4.x).

---

## 3. Configurações Kconfig e Seleção de Memória

| Símbolo Kconfig | Padrão | Descrição |
|---|---:|---|
| `CONFIG_EMBEDDED_PIDR` | `n` | Habilita o módulo `embedded_pidr`. |
| `CONFIG_EMBEDDED_PIDR_RELOCATE` | **`n`** | Habilita relocação seletiva do caminho crítico (`depends on ARCH_HAS_CODE_DATA_RELOCATION`, `select CODE_DATA_RELOCATION`). |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_AUTO` | `y` *(se RELOCATE=y)* | Seleção automática por Devicetree: **1º ITCM** (`arm,itcm`), **2º CCM SRAM executável** (STM32G4/F3 em `0x10000000`). Erro fatal se nenhuma existir. |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_MANUAL` | `n` | Seleção manual via `CONFIG_EMBEDDED_PIDR_MEMORY_REGION`, validada contra Devicetree/linker e executabilidade. |
| `CONFIG_EMBEDDED_PIDR_MEMORY_REGION` | `""` | Nome exato da região (`"ITCM"`, `"CCM"`, `"RAM"`). |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_RODATA` | `y` | Usa sufixo `_TEXT_RODATA` (constantes/literal pools/jump tables) em vez de `_TEXT`. |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_GET_SAMPLE_ID` | `y` | Reloca isoladamente `pidr_get_sample_id()` de `src/pidr_lifecycle.c` via `FILTER ".*pidr_get_sample_id"`, mantendo o restante de `pidr_lifecycle.c` em Flash. |
| `CONFIG_EMBEDDED_PIDR_RELOCATE_NOKEEP` | `y` | Passa `NOKEEP` a `zephyr_code_relocate()` para permitir `--gc-sections` sobre funções não referenciadas. |

### Garantias contra fallback silencioso e configurações inválidas

- **Nunca** faz fallback silencioso para `FLASH` nem substitui silenciosamente ITCM/CCM por `SRAM` convencional em modo `AUTO`.
- Rejeita com `FATAL_ERROR` regiões não executáveis (`DTCM`, `FLASH`, `ROM`, `BACKUP_SRAM`, CCM somente-dados em STM32F4/F2, ou nós com `zephyr,memory-region-flags` sem `'x'`).
- **STM32G474 (anti double-counting)**: aborta com `FATAL_ERROR` se `ccm0@0x10000000` for usada enquanto `sram0` ainda tiver `> 96 KiB` em `0x20000000`.
- **STM32H7 (ECC ITCM)**: aborta com `FATAL_ERROR` se `ITCM` for selecionada sem `chosen { zephyr,itcm = &itcm; }` no Devicetree.

---

## 4. Alvos Prioritários: STM32G474 e STM32H743

### 4.1. STM32G474 (`nucleo_g474re`, Cortex-M4F) — CCM SRAM

Conforme **ST AN4296** e **RM0440**, o STM32G474 possui 128 KiB de RAM física:
- `SRAM1`: 80 KiB (`0x20000000 .. 0x20013FFF`)
- `SRAM2`: 16 KiB (`0x20014000 .. 0x20017FFF`)
- `CCM SRAM`: **32 KiB** (0 wait states, conectada a I-Bus e D-Bus — **executável**), mapeada em **dois aliases físicos**:
  - `0x10000000 .. 0x10007FFF` (alias executável de baixa latência)
  - `0x20018000 .. 0x2001FFFF` (alias contíguo ao final de `sram0`)

Como o `stm32g474Xe.dtsi` padrão atribui 128 KiB a `sram0` (`0x20000000..0x2001FFFF`), o overlay `examples/zephyr/pidr_relocation/boards/nucleo_g474re.overlay` **encolhe `&sram0` para `DT_SIZE_K(96)`** e declara `ccm0: memory@10000000` (`DT_SIZE_K(32)`, `zephyr,memory-region = "CCM"`, `zephyr,memory-region-flags = "rwx"`), eliminando qualquer sobreposição física. No boot, `data_copy_xip_relocation()` copia `.ccm_text_reloc` (`3.888 B`, LMA `0x080001b0` em Flash → VMA `0x10000000` em CCM).

> **Restrição DMA**: No STM32G4, o alias `0x10000000` da CCM SRAM **não** é acessível por periféricos DMA; buffers acessados por DMA devem permanecer em `SRAM1`/`SRAM2`.

### 4.2. STM32H743 (`nucleo_h743zi`, Cortex-M7) — ITCM + DTCM

O `stm32h7.dtsi` já define `itcm: memory@0` (`64 KiB`, `arm,itcm`, `"ITCM"`) e `dtcm: memory@20000000` (`128 KiB`, `arm,dtcm`, `"DTCM"`), e `nucleo_h743zi.dts` já seleciona `zephyr,dtcm = &dtcm`. Entretanto, `nucleo_h743zi.dts` **não** define `zephyr,itcm = &itcm` em `chosen` — e `soc/st/stm32/stm32h7x/soc_m7.c` **só inicializa o ECC de 64 bits da ITCM no reset** quando `DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_itcm))` é verdadeiro! Por isso, `examples/zephyr/pidr_relocation/boards/nucleo_h743zi.overlay` define `chosen { zephyr,itcm = &itcm; };`.

No boot, `soc_m7.c` zera a ITCM com escritas de 64 bits (ECC) e `data_copy_xip_relocation()` copia `.itcm_text_reloc` (`3.848 B`, LMA `0x0800027c` em Flash → VMA `0x00000000` em ITCM).

### 4.3. Posicionamento dos Dados pela Aplicação (DTCM / SRAM)

A biblioteca **não** impõe posicionamento de dados. A aplicação posiciona livremente `pidr_model_t`, `pidr_controller_t`, `coeffs[]`, `states[]`, `pidr_workspace_t` e buffers de diagnóstico usando seções nativas do Zephyr (`<zephyr/linker/section_tags.h>`):
```c
__dtcm_bss_section static pidr_model_t g_pidr_model;
__dtcm_bss_section static pidr_resonator_coeff_t g_pidr_coeffs[3];
__dtcm_bss_section static pidr_controller_t g_pidr_ctrl;
__dtcm_bss_section static pidr_resonator_state_t g_pidr_states[3];
```
> **Restrições STM32H7**: DTCM (`0x20000000`) possui 0 wait states e não passa pelo D-Cache da CPU (sem risco de incoerência de cache), porém **não é acessível por DMA1/DMA2** (apenas CPU e MDMA). No MPU padrão do STM32H7 (`soc/st/stm32/stm32h7x/mpu_regions.c`), ITCM/DTCM não recebem marcação XN, permitindo execução direta em ITCM.

---

## 5. FPU, Instruções FMA, Dependências Externas e LTO

### 5.1. FPU e FMA verificados no código de máquina

- **STM32G474 (Cortex-M4F)**: `-mcpu=cortex-m4 -mthumb -mabi=aapcs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os`
- **STM32H743 (Cortex-M7)**: `-mcpu=cortex-m7 -mthumb -mabi=aapcs -mfpu=fpv5-d16 -mfloat-abi=hard -Os`
- Sem `-ffast-math` nem `-Ofast`; `-Wdouble-promotion` ativo com 0 warnings.
- **18 instruções `vfma.f32` em hardware** em ambos os alvos (`14` em `pidr_resonator_eval`, `1` em `pidr_aw_apply_integral`, `3` em `pidr_aw_apply_resonators`). Zero chamadas `libm fmaf()` no caminho crítico.

### 5.2. Auditoria de dependências externas e veneers (Desempenho vs Independência da Flash)

| Caminho de Execução | Dependências Externas | Região do Destino | Veneer em CCM/ITCM | Observação |
|---|---|---|---|---|
| **PID puro fixo (`N=0`)** | Nenhuma (`0` chamadas externas) | — | Nenhum | 100% contido em CCM/ITCM (sem tocar Flash). |
| **PR / PIDR fixo (`N > 0`)** | `memcpy()` em `pidr_resonator_commit` | **FLASH** (`picolibc`) | `__memcpy_veneer` (8 B) | Relocação entrega **aceleração de desempenho**; não é 100% independente de Flash sem relocar `memcpy`. |
| **Intervalo variável (`PIDR_TIMING_VARIABLE`)** | `expm1f()` em `pidr_aw_step_alpha` | **FLASH** (`libm`) | `__expm1f_veneer` (8 B) | Apenas quando `timing_mode == VARIABLE` e `aw_mode == EXPONENTIAL` sob saturação/tracking. |
| **Compensação de fase / AW interno / Tracking** | Nenhuma função `libm`/`libgcc` adicional | — | — | Todas as 18 FMA executam inline via `vfma.f32`. |

### 5.3. Interação com LTO e `--gc-sections`

No Zephyr (`Kconfig.zephyr:557-561`), `config LTO` declara **`depends on !CODE_DATA_RELOCATION`**. Portanto, LTO e `zephyr_code_relocate()` são mutuamente exclusivos por design do próprio Zephyr (`gen_relocate_app.py` depende de seções ELF reais nos `.obj`, não bytecode GIMPLE). Quando `CONFIG_EMBEDDED_PIDR_RELOCATE=n`, `CONFIG_LTO=y` pode ser usado livremente. Quando `CONFIG_EMBEDDED_PIDR_RELOCATE=y`, o módulo habilita `NOKEEP` por padrão (`CONFIG_EMBEDDED_PIDR_RELOCATE_NOKEEP=y`), permitindo que `--gc-sections` descarte funções não usadas (ex.: `pidr_update_variable_dt` e `pidr_apply_tracking*` em aplicações PID puro).

---

## 6. Matriz de Compilação, Testes Negativos e Consumo de Memória

### 6.1. Matriz de compilação efetivamente executada e auditada (`verify_zephyr_elf.py`)

| # | Alvo / Placa | Exemplo | Relocação | Dados | Lib Flash `.text` | Lib CCM/ITCM `.text` | App DTCM | `vfma.f32` | Auditoria |
|---|---|---|---|---|---:|---:|---:|---:|---|
| 1 | `nucleo_g474re` | `pidr_relocation` | Desabilitada (Flash) | SRAM | `8.760 B` | `0 B` | `0 B` | 18 | **PASS** |
| 2 | `nucleo_g474re` | `pidr_relocation` | **CCM** (`AUTO`) | SRAM | `4.894 B` | **`3.888 B`** *(incl. 2 veneers)* | `0 B` | 18 | **PASS** |
| 3 | `nucleo_g474re` | `pidr_relocation` | **CCM** (`MANUAL`, `RODATA=n`) | SRAM | `4.894 B` | **`3.888 B`** | `0 B` | 18 | **PASS** |
| 4 | `nucleo_h743zi` | `pidr_relocation` | Desabilitada (Flash) | SRAM | `7.718 B` | `0 B` | `0 B` | 18 | **PASS** |
| 5 | `nucleo_h743zi` | `pidr_relocation` | **ITCM** (`AUTO`) | SRAM | `3.714 B` | **`3.848 B`** *(incl. 2 veneers)* | `0 B` | 18 | **PASS** |
| 6 | `nucleo_h743zi` | `pidr_relocation` | **ITCM** (`AUTO`) | **DTCM** | `3.714 B` | **`3.848 B`** | **`556 B`** | 18 | **PASS** |
| 7 | `nucleo_g474re` | `pid_basic` | Desabilitada (Flash) | SRAM | `7.352 B` | `0 B` | `0 B` | 18 | **PASS** |
| 8 | `nucleo_g474re` | `pidr_multiresonant` | Desabilitada (Flash) | SRAM | `8.040 B` | `0 B` | `0 B` | 18 | **PASS** |
| 9 | `nucleo_f446ze` | `pid_basic` *(genérico sem TCM)* | Desabilitada (Flash) | SRAM | `7.352 B` | `0 B` | `0 B` | 18 | **PASS** |

*Nota*: Com `CONFIG_EMBEDDED_PIDR_RELOCATE=y`, a imagem total em Flash cresce apenas ~`100–104 B` (rotina `data_copy_xip_relocation` + veneers/alinhamento), pois o LMA das seções relocadas continua armazenado em Flash para cópia no boot.

### 6.2. Testes negativos da relocação (7/7 rejeitados com `FATAL_ERROR`)

1. Região inexistente (`MANUAL="NONEXISTENT_MEM"`, `nucleo_g474re`) → **REJEITADO** (`FATAL_ERROR`).
2. Região não executável `DTCM` (`MANUAL="DTCM"`, `nucleo_h743zi`) → **REJEITADO** (`FATAL_ERROR`).
3. Região `FLASH` (`MANUAL="FLASH"`, `nucleo_g474re`) → **REJEITADO** (`FATAL_ERROR`).
4. Alvo sem TCM/CCM em modo `AUTO` (`nucleo_f446ze`) → **REJEITADO** (`FATAL_ERROR`, sem fallback).
5. CCM somente-dados em STM32F4 (`nucleo_f429zi`, `MANUAL="CCM"`) → **REJEITADO** (`FATAL_ERROR`).
6. STM32G474 com `ccm0@0x10000000` sem encolher `sram0` de 128 KiB para 96 KiB → **REJEITADO** (`FATAL_ERROR` anti double-counting).
7. STM32H743 com `ITCM` sem `chosen { zephyr,itcm = &itcm; }` → **REJEITADO** (`FATAL_ERROR` proteção ECC).

### 6.3. Tamanhos reais das estruturas (ARM Cortex-M AAPCS vs ESP-IDF 32b vs Host 64b)

| Estrutura | ARM Cortex-M (Zephyr, GCC 14.3) | ESP-IDF 32b (Fase 8) | Host 64b (Fase 7) |
|---|---:|---:|---:|
| `pidr_model_t` | **84 B** *(-12 B: short enums AAPCS)* | 96 B | 112 B |
| `pidr_controller_t` | **104 B** | 104 B | 128 B |
| `pidr_workspace_t` | **12 B** | 12 B | 24 B |
| `pidr_diagnostics_t` | **48 B** | 48 B | 48 B |
| `pidr_resonator_coeff_t` | **32 B** | 32 B | 32 B |
| `pidr_resonator_state_t` | **8 B** | 8 B | 8 B |
| `pidr_config_t` | **52 B** *(-12 B: short enums AAPCS)* | 64 B | 72 B |
| `pidr_resonator_config_t` | **20 B** | 20 B | 20 B |

### 6.4. Consumo de pilha medido (`arm-zephyr-eabi-gcc -fstack-usage -Os`, Cortex-M4F)

Pilha 100% estática ($O(1)$, independente de $N$):
- `pidr_update`: `112 B` + `pidr_resonator_eval` (`20 B`) = **`132 B` pior caso** na cadeia RT.
- `pidr_apply_tracking*`: `48 B` (`apply_tracking_common`) + `8 B` (`pidr_aw_apply_resonators`) = **`56 B` pior caso**.
- `pidr_get_sample_id`: **`0 B`** (leaf).
- `pidr_prepare` (init/Flash): `264 B` + `120 B` (`compute_resonator_coeff`) = **`384 B` pior caso**.

---

## 7. Execução em Contexto de Interrupção (ISR) e FPU no Zephyr

- **Configuração obrigatória**: habilitar `CONFIG_FPU=y` e **`CONFIG_FPU_SHARING=y`** sempre que mais de uma thread (ou uma ISR + thread) utilizar ponto flutuante em Cortex-M4F / Cortex-M7.
- **Preservação de contexto da FPU em ISRs**: no Cortex-M com `CONFIG_FPU_SHARING=y`, o hardware (lazy stacking via `FPCCR.ASPEN`/`LSPEN`) e o kernel Zephyr preservam automaticamente `S0..S15`/`FPSCR` na entrada de interrupções normais (não `IRQ_ZERO_LATENCY`), com custo adicional de **+72 bytes** de pilha no frame de exceção (`S0..S15`, `FPSCR`, alinhamento) + registradores `S16..S31` se usados pela função (até `+64 B`).
- **ISRs de latência zero (`IRQ_ZERO_LATENCY`)**: **NÃO** utilize FPU/`embedded_pidr` dentro de `IRQ_ZERO_LATENCY` sem política explícita e auditada de salvamento manual da FPU, pois interrupções zero-latency contornam o gerenciamento padrão de contexto do kernel.
- **Reentrância e serialização**: a biblioteca é 100% reentrante para instâncias (`pidr_controller_t`) e workspaces (`pidr_workspace_t`) **disjuntos** compartilhando o mesmo `const pidr_model_t`. Uma mesma instância ou um mesmo `pidr_workspace_t` compartilhado **NÃO** pode ser acessado concorrentemente por ISR e thread sem serialização externa (ex.: `irq_lock()` / desabilitação da IRQ do timer de controle pela aplicação).

---

## 8. Comandos Reproduzíveis

```sh
# 1. Ativar ambiente Zephyr
source ~/.zephyr/exports.sh

# 2. STM32G474 — CCM SRAM (AUTO) + auditoria ELF/MAP
west build -p always -b nucleo_g474re -d build-zephyr/g474-ccm \
  examples/zephyr/pidr_relocation -- \
  -DZEPHYR_EXTRA_MODULES="$(pwd)" -DEXTRA_CONF_FILE="prj_relocate.conf"
python3 scripts/verify_zephyr_elf.py \
  --elf build-zephyr/g474-ccm/zephyr/zephyr.elf \
  --map build-zephyr/g474-ccm/zephyr/zephyr.map \
  --toolchain-prefix "$ZEPHYR_SDK_INSTALL_DIR/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-" \
  --expect-region CCM --expect-get-sample-id-relocated --expect-fma

# 3. STM32H743 — ITCM (código) + DTCM (dados) + auditoria ELF/MAP
west build -p always -b nucleo_h743zi -d build-zephyr/h743-itcm-dtcm \
  examples/zephyr/pidr_relocation -- \
  -DZEPHYR_EXTRA_MODULES="$(pwd)" -DEXTRA_CONF_FILE="prj_relocate.conf;prj_dtcm.conf"
python3 scripts/verify_zephyr_elf.py \
  --elf build-zephyr/h743-itcm-dtcm/zephyr/zephyr.elf \
  --map build-zephyr/h743-itcm-dtcm/zephyr/zephyr.map \
  --toolchain-prefix "$ZEPHYR_SDK_INSTALL_DIR/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-" \
  --expect-region ITCM --expect-get-sample-id-relocated --expect-data-region DTCM --expect-fma
```

---

## 9. Limitações e Pendências

- **Execução em hardware físico (STM32G474 / STM32H743)**: *Não executada / pendente* por ausência de placas físicas conectadas neste host. Compilação, linkedição, overlays e auditoria ELF/MAP foram integralmente validados; testes funcionais em hardware real e medições de ciclos (`DWT->CYCCNT`) pertencem à **Fase 10** (ou assim que placas estiverem conectadas).
- **Zephyr 3.7 LTS**: compatibilidade estabelecida por análise técnica; compilação empírica pendente em CI com Zephyr 3.7 LTS.
- **Execução 100% livre de Flash para $N > 0$**: `pidr_resonator_commit()` chama `memcpy()` em Flash via `__memcpy_veneer`. Se uma aplicação exigir operação durante gravação de Flash sem dual-bank, deverá também relocar `memcpy`.
