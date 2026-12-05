# Validação de Portabilidade, Segurança de Memória e Caracterização do Núcleo (`embedded_pidr` — Fase 7)

**Data**: 2026-12-04  
**Commit base congelado**: `b9da4cacba4c95d308a568807626848f67b0612e`  
**Ambiente efetivamente testado**: macOS `arm64-apple-darwin27.2.0`, **AppleClang 21.0.0** (`clang-2100.0.123.102`), **GNU GCC 16.2.0** (Homebrew `/opt/homebrew/bin/gcc-16`, validado na Fase 10B: 0 warnings sob flags estritas C99 e 24/24 CTest aprovados em Release), CMake 4.5.0, CTest 4.5.0, `llvm-nm`, `objdump`, `size`.  
**Compiladores/ferramentas indisponíveis no host** *(não executados; pendentes para CI/Linux na Fase 11)*: LLVM Clang avulso (não-Apple), `clang-tidy`, `cppcheck` (toolchains cruzados ESP-IDF v6.0 e Zephyr SDK 1.0.1 foram validados nas Fases 8, 9 e 10A).

---

## 1. Auditoria C99 e Warnings Estritos

Todos os 7 arquivos de produção (`src/*.c`) e o cabeçalho público (`include/embedded_pidr.h`) foram compilados com:
```sh
clang -std=c99 -O2 -Iinclude -Isrc -Wall -Wextra -Wpedantic \
      -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion \
      -Wstrict-prototypes -Wcast-qual -Wundef -fsyntax-only src/*.c
```
- **Resultado**: **0 warnings** em todos os 7 arquivos.
- **Auditoria estática de dependências proibidas**: **0 ocorrências** (`esp_err.h`, `esp_attr.h`, `sdkconfig.h`, `<zephyr`, `IRAM_ATTR`, `__ramfunc`, `ESP_PLATFORM`, `__ZEPHYR__`, `malloc`, `calloc`, `realloc`, `free`, `alloca`).
- **Conformidade**: zero VLAs, zero limites globais fixos de ressonadores, zero atributos de compilador, compatibilidade C++17 validada via `test_cpp_compat` e consumidor CMake externo independente.
- **Opções não suportadas**: `-ffast-math` e `-Ofast` são explicitamente proibidos por invalidarem `isfinite()`/`NaN`/`Inf` e garantias de ordem de ponto flutuante.

---

## 2. Matriz de Otimização, LTO e Sanitizers (23/23 Testes CTest)

| Configuração | Flags | CTest | Tempo | Observações |
|---|---|---:|---:|---|
| Debug (`-O0`) | `-O0 -g` | **23/23** | 0.73 s | Todos os `CHECK()` ativos |
| Release (`-O2`) | `-O2` | **23/23** | 4.22 s | Total `__TEXT = 10.640 B` |
| Release (`-O3`) | `-O3` | **23/23** | 0.26 s | Total `__TEXT = 12.568 B` |
| Size (`-Os`) | `-Os` | **23/23** | 4.20 s | Total `__TEXT = 10.092 B` (-19,7% vs `-O3`) |
| LTO (`-O3 -flto`) | `-O3 -flto` | **23/23** | 4.19 s | Precisão e atomicidade preservadas |
| ASan + UBSan | `-fsanitize=address,undefined` | **23/23** | 4.43 s | Zero vazamentos, OOB ou UB nos caminhos exercitados |
| Numérica Prolongada | `-DPIDR_BUILD_LONG_TESTS=ON` | **1/1** | 0.21 s | `test_numerical_precision` completo |

---

## 3. Auditoria de FMA, Símbolos Externos, Pilha e Tamanho de Código

Inspeção via `nm -u`, `objdump -d` e `size` em `build-host` (`-O3`, arm64):

| Unidade de Compilação | Região Alvo | `__TEXT` (`-O3` / `-O2` / `-Os`) | `fmadd` | `fdiv` | `fcvt` (`double`) | Quadro de Pilha (`sp`) | Símbolos Externos (`nm -u`) |
|---|---|---:|---:|---:|---:|---:|---|
| `pidr_pid_core.c.o` | **IRAM/ITCM/CCM** | `996 / 984 / 984 B` | 5 | 2 *(var dt)* | 0 | `0 B` *(leaf)* | *(nenhum)* |
| `pidr_resonator_core.c.o` | **IRAM/ITCM/CCM** | `836 / 836 / 832 B` | 14 | 0 | 0 | `0 B` *(leaf)* | `_memcpy` *(commit)* |
| `pidr_anti_windup.c.o` | **IRAM/ITCM/CCM** | `996 / 996 / 996 B` | 3 | 2 *(var dt)* | 0 | `96 B` | `_memcpy`, `_expm1f` *(apenas var dt)* |
| `pidr_update.c.o` | **IRAM/ITCM/CCM** | `1980 / 1948 / 1876 B` | 1 | 1 *(legado)* | 0 | `96–160 B` | Apenas funções internas `pidr_*` do hot path |
| **Subtotal Hot Path** | **RAM rápida** | **`4808 / 4764 / 4688 B`** | **23** | **5** | **0** | **máx. `160 B` ($O(1)$)** | **Fixo: apenas `memcpy` (zero `libm`)** |
| `pidr_prepare.c.o` | Flash | `6088 / 4212 / 4140 B` | 3 | 16 | 38 | `320 B` | `___sincos_stret`, `_expm1`, `_tan` |
| `pidr_lifecycle.c.o` | Flash | `1460 / 1452 / 1052 B` | 0 | 0 | 0 | `176 B` | `_bzero`, stack guard |
| `pidr_diagnostics.c.o` | Flash | `212 / 212 / 212 B` | 0 | 0 | 0 | `0 B` | `_memcpy` |
| **Total Biblioteca** | — | **`12568 / 10640 / 10092 B`** | **26** | **21** | **38** | **máx. `320 B` ($O(1)$)** | — |

- **Observações críticas para Fases 8–9**:
  1. Em `PIDR_TIMING_FIXED`, a cadeia completa de `pidr_update()` e `pidr_apply_tracking*()` **não chama nenhuma função da `libm`** nem nenhuma função de Flash (`pidr_prepare.c`/`pidr_lifecycle.c`); a única dependência externa é `memcpy` (em ROM/IRAM no ESP-IDF).
  2. Em `PIDR_TIMING_VARIABLE` com `PIDR_AW_EXPONENTIAL`, `_expm1f` da `libm` é chamado sob saturação/tracking — na integração ESP-IDF, documentar que `expm1f` pode residir em Flash caso não relocado.
  3. **Pilha 100% $O(1)$**: `pidr_update()` consome no máximo `160 B` (independente de $N$), `pidr_apply_tracking*()` consome `96 B` e `pidr_prepare()` consome `320 B`.
  4. **Eliminação de código morto**: como `pidr_update.c` referencia `pidr_resonator_eval` e `pidr_resonator_commit` no despacho em tempo de execução, um executável mínimo PID puro ainda incorpora ~836 B do núcleo ressonante; caso haja restrição severa de Flash em MCUs pequenos, poderá ser proposta uma opção de compilação futura nas integrações sem fragmentar o núcleo agora.

---

## 4. Subnormais, FTZ, Fronteira de Jury e Stress Prolongado (200.000 Amostras)

Validado em `tests/numerical/test_phase7_portability_numerical.c` (400.575 verificações):
- **Subnormais e FTZ**: aprovado em modo IEEE-754 padrão (`FLT_TRUE_MIN`, `1e-40f`, `-1e-42f`, `+0.0f`/`-0.0f`, `FLT_EPSILON`) **e** sob modo experimental `ARM64_FTZ` (`FPCR.FZ = 1`, restrito ao teste de host e restaurado imediatamente).
- **Fronteira de estabilidade de Jury pós-quantização**: validados `10 kHz/60 Hz`, `20 kHz/60 Hz`, `50 kHz/60 Hz`, `100 kHz/60 Hz`, `100 kHz/10 Hz` e `100 kHz/1 Hz`; rejeição estrita com `PIDR_ERR_UNSTABLE` verificada na fronteira de quantização `float` (`100 kHz / 1 Hz / damping = 1e-13 Hz`, onde $c \ll \text{FLT\_EPSILON}\cdot g^2$ colapsa $g k_2 - k_1 \le 0$).
- **Ensaio prolongado de 200.000 amostras (1.200 ciclos a 60 Hz, saturação dupla intermitente, 3 ressonadores com fase, $K_r \in \{100, 10, 1\}$ vs `double`)**:
  - $\max|x_{ref}| = 59{,}43$, $\max|\text{erro}| = 3{,}38\times 10^{-4}$, **`NRMSE = 1.07e-06`**, janela inicial `[0..20k)` = `3.32e-04`, janela final `[180k..200k)` = `3.37e-04` (**zero deriva sistemática**), $\max|\Delta u_{app}| = 1{,}48\times 10^{-4}$.
- **Instâncias heterogêneas intercaladas**: $N=0$, $N=5$ (PR com fase) e $N=32$ (PIDR) intercaladas compartilhando um único workspace serializado sem contaminação cruzada.

---

## 5. Consumo de Memória RAM (Medido 64 bits / Estimado 32 bits)

- Estruturas no host 64 bits (inalteradas), **32 bits ESP-IDF medidos na Fase 8** (Xtensa/RISC-V — `ESP_IDF_INTEGRATION.md`) e **32 bits ARM Cortex-M medidos na Fase 9** (Zephyr AAPCS short enums — `ZEPHYR_INTEGRATION.md`): `pidr_model_t = 112 B` (**96 B** ESP-IDF / **84 B** ARM Cortex-M), `pidr_controller_t = 128 B` (**104 B**), `pidr_workspace_t = 24 B` (**12 B**), `pidr_diagnostics_t = 48 B`, `pidr_resonator_coeff_t = 32 B`, `pidr_resonator_state_t = 8 B`.
- **Cenários representativos (host 64 bits, sem diagnósticos individuais)**:
  - 1 instância PID puro ($N=0$): `112 + 128 + 0 = 240 B`.
  - 3 instâncias trifásicas PIDR ($N=5$) compartilhando 1 modelo + 1 workspace serializado: `272 (modelo) + 3*168 (instâncias) + 64 (workspace) = 840 B` (`280 B/fase`).
  - 3 instâncias trifásicas PIDR ($N=5$) com workspaces independentes + diagnósticos individuais: `272 + 3*188 + 3*84 = 1.088 B`.

---

## 6. Validação do CMake Convencional Independente

Testado em projeto CMake externo isolado com `PIDR_BUILD_TESTS=OFF` e **sem** dependência de `.references/`:
- Consumo por aplicação C99 (`app_c_pid`): compilou e executou (`out=1.5150`).
- Consumo por aplicação C++17 (`app_cpp_pidr`): compilou e executou (`out=3.0979`).
- Os três repositórios originais permanecem estritamente dependências de desenvolvimento/testes/benchmarks.

---

## 7. Planejamento Detalhado da Fase 8 (ESP-IDF) e Preliminar da Fase 9 (Zephyr RTOS)

### Fase 8 — Integração Nativa ESP-IDF (6.x+)
- **Arquivos a criar/adaptar** (sem alterar `include/` nem `src/`):
  - `CMakeLists.txt`: detecção condicional `if(ESP_PLATFORM)` chamando `idf_component_register(SRCS ... INCLUDE_DIRS "include" LDFRAGMENTS ...)` preservando o caminho CMake genérico inalterado.
  - `idf_component.yml`: metadados do componente (`embedded_pidr`, `idf: ">=6.0"`).
  - `Kconfig`: opção `CONFIG_EMBEDDED_PIDR_IN_IRAM` (padrão `n`) e subopções documentadas.
  - `esp_idf/linker.lf`: fragmento de linker relocando **exclusivamente** as 4 unidades de tempo real (`pidr_pid_core.c.obj`, `pidr_resonator_core.c.obj`, `pidr_anti_windup.c.obj`, `pidr_update.c.obj`) para `noflash` (IRAM), mantendo `pidr_prepare.c.obj`, `pidr_lifecycle.c.obj` e `pidr_diagnostics.c.obj` em Flash.
  - `examples/esp_idf/`: exemplos mínimos (básico em Flash e ISR em IRAM).
- **Critérios de aceitação da Fase 8**: compilação limpa para ESP32 / ESP32-S3 / ESP32-P4 (quando ESP-IDF disponível no ambiente; caso contrário, registrar pendência explicitamente), inspeção de ELF/MAP confirmando símbolos do hot path em `.iram1` e preparação em `.flash.text`, zero atributos `IRAM_ATTR` em `include/`/`src/`, e documentação explícita da dependência de `expm1f` apenas no modo variável.

### Fase 9 — Integração Nativa Zephyr RTOS (Preliminar)
- **Arquivos**: `zephyr/module.yml`, `zephyr/CMakeLists.txt`, `zephyr/Kconfig`, exemplos/overlays Devicetree para **STM32G474 (CCM SRAM)** e **STM32H7 (ITCM + orientação DTCM para dados da aplicação)**.
- **Estratégia**: `zephyr_code_relocate()` sobre os 4 arquivos críticos com seleção automática ou manual de região executável (`ITCM` / `CCM` / `SRAM`) e **erro explícito de configuração** (nunca fallback silencioso para Flash) caso o usuário solicite relocação e a região não exista no alvo.


---

## 8. Benchmarks Comparativos por Nível de Otimização e LTO (Host Apple Silicon arm64)

Executado via `bench_pidr_host` (AppleClang 21.0.0, mediana de 5 ensaios, incerteza de medição ~0,5–1,5 ns; **não extrapolar para MCUs**):

| Cenário | `-O2` | `-Os` | `-O3` | `-O3 -flto` |
|---|---:|---:|---:|---:|
| `PID_err_filt` (`pidr_fix` vs `esp_pid`) | `10.05` / `12.21 ns` | `9.77` / `12.16 ns` | `9.68` / `12.08 ns` | `10.23` / `11.97 ns` |
| `PIDR N=16 phase=1` (`pidr` vs `composed`) | `37.04` / `47.04 ns` | `37.84` / `50.44 ns` | `36.67` / `46.20 ns` | `36.84` / `44.53 ns` |
| `PIDR_N5_noph` (`AW_unsat` / `AW_sat` / `Comp_sat`) | `19.08 / 23.20 / 34.27 ns` | `19.96 / 24.07 / 33.70 ns` | `18.81 / 23.08 / 34.07 ns` | `18.32 / 22.09 / 31.36 ns` |
| `PIDR_N16_ph` (`AW_unsat` / `AW_sat` / `Comp_sat`) | `36.90 / 64.27 / 66.16 ns` | `37.74 / 63.99 / 67.81 ns` | `37.27 / 63.83 / 66.03 ns` | `36.88 / 62.88 / 67.28 ns` |
| `PIDR_N64_ph` (`AW_unsat` / `AW_sat`) | `115.08 / 180.02 ns` | `117.68 / 175.24 ns` | `113.50 / 179.54 ns` | `117.14 / 171.40 ns` |
| `+Trk_simp` (`PIDR_N5_noph` / `N16_ph` / `N64_ph`) | `14.54 / 23.33 / 68.95 ns` | `14.69 / 23.74 / 66.36 ns` | `14.79 / 22.14 / 59.95 ns` | `12.61 / 24.67 / 67.84 ns` |

- `-Os` reduz o tamanho de código em **19,7%** (`10.092 B` vs `12.568 B` em `-O3`) mantendo desempenho praticamente equivalente no host.
- Diferenças negativas ocasionais na subtração `+Trk_res0` (ex.: `-1.20 ns` em `N=64`) refletem jitter do host abaixo da incerteza de medição, nunca custo computacional negativo.
