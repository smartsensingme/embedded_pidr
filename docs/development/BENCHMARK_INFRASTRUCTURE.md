# Infraestrutura de Benchmarks Embarcados e Validação Numérica — `embedded_pidr` (Fase 10A)

**Data**: 2026-12-04  
**Commit base (Fase 9)**: `ce00501291baec5d689c5cc6ca687d874d55b784`  
**Status do núcleo portátil (`include/`, `src/`)**: **Inalterado** (`git diff ce00501 -- include/ src/` vazio; 100% ISO C99, zero atributos de plataforma, zero dependências de framework).  
**Status da execução física em MCU**: **Transferida para a futura Fase 12 (`ADR-020`)** (nenhuma placa física conectada neste ambiente; **nenhum dado de desempenho de MCU foi fabricado ou estimado**; a primeira versão pública é concluída independentemente de hardware físico).

---

## 1. Versões Exatas das Ferramentas e SDKs

| Ambiente | SDK / SO | Compilador / Toolchain | Ferramentas Auxiliares |
|---|---|---|---|
| **Host genérico** | macOS (`arm64-apple-darwin27.2.0`) | `AppleClang 21.0.0` (`clang-2100.0.123.102`) | CMake `4.5.0`, CTest `4.5.0`, Python `3.15.2` |
| **ESP-IDF** | ESP-IDF `v6.0` | `xtensa-esp-elf-gcc 15.2.0` (`esp-15.2.0_20251204`), `riscv32-esp-elf-gcc 15.2.0` | `idf.py`, `ninja`, `scripts/verify_esp_idf_elf.py` |
| **Zephyr RTOS** | Zephyr `4.4.99` (`v4.4.0-3838-gab92232cfcd`) | Zephyr SDK `1.0.1` (`arm-zephyr-eabi-gcc 14.3.0`, GNU ld `2.43.1`) | West `1.5.0`, DTC `1.8.1`, `scripts/verify_zephyr_elf.py` |

Repositórios de referência fixados (`.references/`, somente leitura, uso exclusivo em desenvolvimento/comparação):
- `esp_pid`: `6f0e5092a8a86089511c4040ce7396d34c43cef6`
- `esp_pr`: `9203077344b0701a07ee18d96d42019bb94763fe`
- `esp_anti_windup`: `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8`

---

## 2. Organização da Infraestrutura (`benchmarks/`)

```text
benchmarks/
├── common/
│   ├── pidr_bench_common.h        # Contratos portáteis C99 (plataforma, storage, stats, CSV, validação)
│   ├── pidr_bench_stats.c         # Calibração de overhead, Shell sort estático, média/mediana/min/max/stddev/P95/P99/jitter
│   ├── pidr_bench_cases.c         # 46 casos padronizados (P/PI/PID/PID_VAR_DT/PR/PIR/PIDR, N=0..128), verificação de caminhos, hash de coeficientes, CSV
│   ├── pidr_bench_validation.c    # Suíte embarcada de validação numérica (V1..V9, 2.453 verificações vs golden double)
│   └── pidr_bench_orig_compare.c  # Comparação opcional contra esp_pid, esp_pr e esp_pid+esp_pr+esp_anti_windup (dev-only)
├── generic/
│   ├── bench_pidr_host.c          # Benchmark rápido original da Fase 5–7 (preservado)
│   └── bench_generic_runner.c     # Runner unificado no host (CLOCK_MONOTONIC ns, CSV + validação + CTest)
├── esp_idf/
│   ├── CMakeLists.txt             # Projeto ESP-IDF com toggle opcional -DPIDR_BENCH_ENABLE_ORIGINALS=ON
│   ├── sdkconfig*.defaults        # Presets: base, flash, iram, opt_o2, opt_o3, opt_os, opt_og, critical
│   └── main/{CMakeLists.txt, Kconfig.projbuild, main.c}
└── zephyr/
    ├── CMakeLists.txt             # Projeto Zephyr (STM32G474 / STM32H743)
    ├── Kconfig                    # Opções DTCM, critical, validação, perf, -O3
    ├── prj*.conf                  # Presets: base, relocate, dtcm, opt_o2, opt_o3, opt_os, opt_og, lto_flash, critical
    ├── boards/{nucleo_g474re.overlay, nucleo_h743zi.overlay}
    └── src/main.c                 # DWT->CYCCNT com barreiras, LAR Cortex-M7, __dtcm_bss_section, medição de pilha
scripts/
└── analyze_benchmarks.py          # Parser/validador de CSVs, auditor de coeff_hash e gerador de tabelas Markdown
```

Toda a lógica de casos, sinais pré-computados, estatísticas, critérios numéricos e formato CSV é **100% compartilhada** em `benchmarks/common/` sem alocação dinâmica (`malloc`/`free`).

---

## 3. Metodologia de Comparação e Equivalência de Coeficientes

- **Parâmetros canônicos idênticos entre todos os MCUs**: $f_s = 20\text{ kHz}$, $K_p = 1{,}25$, $K_i = 40{,}0$, $K_d = 0{,}0004$, $\tau_d = 0{,}002\text{ s}$, $T_t = 0{,}005\text{ s}$, política `AUTO`, harmônicos $f_j = 60(j+1)\text{ Hz}$ ($j = 0 \dots N-1$, todos estritamente abaixo de Nyquist $10\text{ kHz}$ até $N = 128$, onde $f_{127} = 7680\text{ Hz}$), $K_r = 12{,}0$, $f_c = 2{,}0\text{ Hz}$, $\phi = 0{,}25\text{ rad}$ (quando fase ativa).
- **Vetores de entrada pré-computados**: tabelas determinísticas `g_ref_unsat[256]`, `g_meas_unsat[256]`, `g_ref_sat[256]`, `g_meas_sat[256]` e `g_var_dt[256]` inicializadas **uma única vez antes da medição** — zero chamadas a `sin()`/`cos()` dentro do trecho cronometrado.
- **Separação entre `pidr_prepare()` e execução periódica**:
  - `pidr_bench_hash_model()` calcula um hash FNV-1a de 32 bits diretamente sobre a representação binária IEEE 754 (`memcpy` para `uint32_t`) de todos os coeficientes `float` preparados (`dt_s`, `kp`, `ki_dt`, `kd_signed`, `derivative_alpha`, `aw_alpha`, `aw_weight_i`, `k1..track_q`).
  - `pidr_bench_print_coeff_report()` imprime os padrões hexadecimais exatos de `pidr_n5_ph` (`# COEFF_DIGEST` e `# COEFF_RES[0..4]`).
  - `scripts/analyze_benchmarks.py` compara `coeff_hash` entre plataformas automaticamente na futura Fase 12, isolando diferenças oriundas da `libm` (`tan`/`sin`/`cos`/`expm1` em `double`) de diferenças na execução periódica em `float`.

---

## 4. Casos de Benchmark e Verificação Efetiva dos Caminhos

A matriz canônica em `pidr_bench_cases.c` define **46 casos `embedded_pidr`** (+ **10 casos de comparação com os componentes originais** quando `PIDR_BENCH_HAS_ORIGINALS=1`):
- **Topologias**: `P`, `PI`, `PID`, `PID_VAR_DT`, `PR`, `PIR`, `PIDR`.
- **Ressonadores**: `N = 0, 1, 3, 5, 16, 32, 64, 128`.
- **Eixos separados**: fase (`0`/`1`), diagnósticos individuais (`0`/`1`), anti-windup (`off` / `unsat` / `int_sat`), tracking externo (`off` / `external_zero` / `external_nonzero`), saturação interna e externa simultâneas (`internal_and_external`), e PID de intervalo variável (`PID_VAR_DT` unsat e sat).
- **Verificação em tempo de execução** (fora da janela medida): para cada amostra individual são contabilizados `saturated_samples`, `aw_nonzero_samples` e `tracking_nonzero_samples`. A coluna `path_verified` só vale `1` se o comportamento real corresponder ao contrato do caso (ex.: `internal` exige `saturated_samples > 0` e `aw_nonzero_samples > 0`; `none` exige `0/0/0`; `internal_and_external` exige todos os três `> 0`).

---

## 5. Contadores de Ciclos, Metodologia Estatística e Condições de Execução

| Plataforma | Contador | Domínio de Clock | Barreiras e Proteções |
|---|---|---|---|
| **ESP32 / ESP32-S3** | `esp_cpu_get_cycle_count()` (`CCOUNT`, 32b) | CPU clock | `isync` + barreira de compilador, subtração modular `(uint32_t)(t1 - t0)`, tarefa fixada no Core 0 (`xTaskCreatePinnedToCore(..., 0)`), `esp_rom_get_cpu_ticks_per_us()` |
| **ESP32-P4** *(e C3/C6)* | `esp_cpu_get_cycle_count()` (`mcycle`/PCCR, 32b) | CPU clock | `fence` + barreira de compilador, subtração modular 32b, tarefa no Core 0 |
| **STM32G474 (Cortex-M4F)** | `DWT->CYCCNT` (32b) | HCLK / CPU clock | `CoreDebug->DEMCR |= TRCENA`, `__DSB(); __ISB();`, subtração modular 32b, `sys_clock_hw_cycles_per_sec()` |
| **STM32H743 (Cortex-M7)** | `DWT->CYCCNT` (32b) | SYSCLK / CPU clock | `CoreDebug->DEMCR |= TRCENA`, desbloqueio `DWT->LAR = 0xC5ACCE55`, `__DSB(); __ISB();`, subtração modular 32b |
| **Host genérico** | `CLOCK_MONOTONIC` (ns) | Relógio monotônico SO | Rotulado `timer_unit=ns`, `cpu_freq_hz=0` (nunca misturado com ciclos de MCU) |

- **Calibração de overhead**: mediana de 64 leituras consecutivas vazias (`pidr_bench_calibrate_overhead()`), subtraída das medições brutas (com clamp em `0.0`).
- **Separação latência individual vs throughput em bloco**:
  - **Latência individual**: 64 amostras de warmup + 256 amostras cronometradas individualmente → `mean`, `median`, `min`, `max_obs` *(explicitamente NÃO constitui prova formal de WCET)*, `stddev`, `p95`, `p99`, `jitter_range` (`max - min`), `jitter_p99` (`p99 - median`).
  - **Throughput em bloco**: `pidr_reset()` + 64 warmup + 1.024 chamadas contíguas divididas por 1.024 (`throughput_per_call`).
- **Modos de execução**: `RTOS_NORMAL` (interrupções habilitadas, cache aquecido) e `CONTROLLED_CRITICAL` (seção crítica curta envolvendo **apenas uma única chamada** `pidr_update`, nunca desabilitando interrupções em laços longos). Um eventual ensaio com cache da Flash desabilitado será conduzido separadamente na futura Fase 12 após auditoria completa de toda a cadeia de chamadas/dados.

---

## 6. Investigação de ABI (`sizeof(pidr_model_t)`) e Pilha

Sondagem empírica direta com os compiladores cruzados das Fases 8 e 9 confirmou a causa exata da diferença de 12 bytes em `sizeof(pidr_model_t)` e `sizeof(pidr_config_t)`:

| Toolchain / Flags | `sizeof(enum)` | `pidr_model_t` | `pidr_config_t` | `pidr_controller_t` | `pidr_workspace_t` |
|---|---:|---:|---:|---:|---:|
| Host arm64 (`AppleClang 21`, padrão) | `4 B` | `112 B` | `72 B` | `128 B` | `24 B` |
| ESP32 / S3 / P4 (`xtensa`/`riscv32-esp-elf-gcc`, padrão) | `4 B` | **`96 B`** | **`64 B`** | `104 B` | `12 B` |
| ESP32-P4 (`riscv32-esp-elf-gcc -fshort-enums`) | `1 B` | **`84 B`** | **`52 B`** | `104 B` | `12 B` |
| ARM Cortex-M4/M7 (`arm-zephyr-eabi-gcc`, padrão AAPCS) | `1 B` | **`84 B`** | **`52 B`** | `104 B` | `12 B` |
| ARM Cortex-M4 (`arm-zephyr-eabi-gcc -fno-short-enums`) | `4 B` | **`96 B`** | **`64 B`** | `104 B` | `12 B` |

**Conclusão**: a diferença de `12 B` (`4 enums × (4 - 1) B`) decorre exclusivamente da flag `-fshort-enums` (habilitada por padrão na ABI bare-metal ARM EABI do `arm-zephyr-eabi-gcc` e desabilitada por padrão nos toolchains ESP-IDF Xtensa/RISC-V), e **não** é uma propriedade universal das arquiteturas ARM vs RISC-V.

Para consumo de pilha em execução física, os runners já instrumentam `uxTaskGetStackHighWaterMark()` (ESP-IDF) e `k_thread_stack_space_get()` (Zephyr com `CONFIG_INIT_STACKS=y` e `CONFIG_THREAD_STACK_INFO=y`), complementando o `-fstack-usage` estático medido na Fase 9 (`pidr_update` máx. `132 B`).

---

## 7. Validação Numérica Embarcada (`V1..V9`)

Separada dos benchmarks de desempenho em `benchmarks/common/pidr_bench_validation.c`, verifica 9 vetores contra referências `double` pré-computadas a partir de `tests/references/ref_models.c`:
1. `V1_PID_PURE` (PID fixo 10 kHz, 200 amostras)
2. `V2_PR_NOPHASE` (PR 3 harmônicos 20 kHz, sem fase)
3. `V3_PR_PHASE` (PR 3 harmônicos 20 kHz, com fase + contribuições individuais via `pidr_get_diagnostics`)
4. `V4_PIDR_UNSAT` (PIDR 3 harmônicos 20 kHz, não saturado)
5. `V5_AW_INTERNAL` (PIDR 10 kHz, saturação interna `[-4, 4]`, AW `AUTO`)
6. `V6_EXT_TRACKING` (PIDR 10 kHz, saturação interna `[-6, 6]` + tracking externo `[-3, 3]`)
7. `V7_SATURATION` (invariantes de `saturated`, `saturation_error`, `external_tracking_residual`)
8. `V8_FAULT_ATOMICITY` (injeção de `NaN`/`Inf` em `update` e `apply_tracking` + `memcmp` bit a bit de estado/buffers)
9. `V9_EXTREME_PRECISION` (`100 kHz / 60 Hz / Q=100` e `100 kHz / 1 Hz / Q=5000`, 500 amostras) + sonda informativa de FMA (`fmaf`).

**Resultado no host (AppleClang 21.0.0, Release e ASan+UBSan)**: **2.453 / 2.453 verificações aprovadas (`PASS`)**, `worst_abs = 7.698e-06`, `worst_norm = 9.357e-07`, `coeff_digest = 0x52bd540d`.

---

## 8. Matriz de Compilação e Auditoria ELF/MAP (Fase 10A)

### 8.1. Zephyr RTOS (`4.4.99`, SDK `1.0.1`)

| Build | Placa / MCU | Código | Dados | Opt / LTO | Auditoria ELF/MAP | Observações |
|---|---|---|---|---|---|---|
| `g474-flash-o2` | `nucleo_g474re` (STM32G474) | `FLASH` | `SRAM` | `-O2` / off | **PASS** (`18× vfma.f32`) | Lib Flash `9.300 B` |
| `g474-ccm-o2` | `nucleo_g474re` (STM32G474) | **`CCM`** | `SRAM` | `-O2` / off | **PASS** (`18× vfma.f32`) | `.ccm_text_reloc = 4.288 B` (`VMA 0x10000000`, `LMA 0x080001b0`), `data_copy_xip_relocation [OK]` |
| `g474-ccm-o3` | `nucleo_g474re` (STM32G474) | **`CCM`** | `SRAM` | `-O3` / off | **PASS** (`18× vfma.f32`) | `.ccm_text_reloc = 4.288 B`, `18× vfma.f32` |
| `g474-flash-lto` | `nucleo_g474re` (STM32G474) | `FLASH` | `SRAM` | `-O2` / **LTO** | Compilado e linkado | `CONFIG_LTO=y` (incompatível com `CODE_DATA_RELOCATION`); GCC inlinou `pidr_update` diretamente no chamador |
| `h743-flash-o2` | `nucleo_h743zi` (STM32H743) | `FLASH` | `SRAM` | `-O2` / off | **PASS** (`18× vfma.f32`) | Lib Flash `7.956 B` |
| `h743-itcm-sram` | `nucleo_h743zi` (STM32H743) | **`ITCM`** | `SRAM` | `-O2` / off | **PASS** (`18× vfma.f32`) | Lib ITCM `4.832 B` (`VMA 0x00000000`), `data_copy_xip_relocation [OK]` |
| `h743-itcm-dtcm` | `nucleo_h743zi` (STM32H743) | **`ITCM`** | **`DTCM`** | `-Os` / off | **ITCM + DTCM confirmados** | `.itcm_text_reloc = 3.816 B`, todos os 7 buffers de benchmark (`9.956 B` para `N=128`) em `DTCM` (`0x20000000..0x200026e3`) |

### 8.2. ESP-IDF (`v6.0`, GCC `15.2.0`)

Todos os **7/7 builds** passaram integralmente em `scripts/verify_esp_idf_elf.py` (`VERIFICATION PASSED`):

| Build | MCU | Código | Dados | Opt | Originais | Lib IRAM | Lib Flash `.text` | HW FMA | Auditoria |
|---|---|---|---|---|---|---:|---:|---:|---|
| `esp32-flash-o2` | `esp32` | `FLASH` | `DRAM_INTERNAL` | `-O2` | não | `0 B` | `9.727 B` | 18× `madd.s` | **PASS** |
| `esp32-iram-o2` | `esp32` | **`IRAM`** | `DRAM_INTERNAL` | `-O2` | não | **`4.003 B`** | `5.732 B` | 18× `madd.s` | **PASS** |
| `esp32-iram-o3-orig` | `esp32` | **`IRAM`** | `DRAM_INTERNAL` | `-O3` | **sim** (`esp_pid`/`esp_pr`/`esp_anti_windup`) | **`3.979 B`** | `5.878 B` | 19× `madd.s` | **PASS** |
| `esp32s3-flash-o2` | `esp32s3` | `FLASH` | `DRAM_INTERNAL` | `-O2` | não | `0 B` | `9.739 B` | 18× `madd.s` | **PASS** |
| `esp32s3-iram-o2` | `esp32s3` | **`IRAM`** | `DRAM_INTERNAL` | `-O2` | não | **`4.023 B`** | `5.728 B` | 18× `madd.s` | **PASS** |
| `esp32p4-flash-os` | `esp32p4` | `FLASH` | `DRAM_INTERNAL` | `-Os` | não | `0 B` | `8.220 B` | 18× `fmadd.s` | **PASS** |
| `esp32p4-iram-o2` | `esp32p4` | **`IRAM`** | `DRAM_INTERNAL` | `-O2` | não | **`3.452 B`** *(+4 B DRAM)* | `6.706 B` | 18× `fmadd.s` | **PASS** |

---

## 9. Protocolo de Investigações de Otimização Transferido para a Futura Fase 12

Nenhuma alteração foi feita em `include/` ou `src/` nas Fases 10A e 10B. Os experimentos abaixo ficam especificados para medição física na futura Fase 12 (`ADR-020`):

1. **Commit dos estados ressonantes (`pidr_resonator_commit()` e `memcpy()` em Flash nos STM32)**:
   - Comparar em STM32G474 (CCM) e STM32H743 (ITCM): implementação atual (`memcpy`), cópia explícita em laço C99, inlining via LTO/TU, verificando disassembly (se GCC re-sintetiza `memcpy` sem `-fno-tree-loop-distribute-patterns`) e impacto real em ciclos para $N \in \{1, 3, 5, 16, 64, 128\}$, preservando 100% da atomicidade transacional.
2. **Exclusão opcional de código ressonante para aplicações PID puro**:
   - Quantificar o ganho real em Flash/IRAM/CCM/ITCM (na Fase 8 já medido ~`0,85–1,2 KB` de `.text` hot path + preparação ressonante em Flash) antes de propor qualquer opção externa de build.
3. **Opções de compilação (`-O2`, `-O3`, `-Os`, `-Og`, LTO, `--gc-sections`, organização de TUs)**:
   - Estabelecer sempre comparações equivalentes (ex.: Flash `-O2` sem LTO vs ITCM `-O2` sem LTO; depois Flash `-O2` com LTO separadamente), nunca habilitando `-ffast-math` ou `-Ofast`.

---

## 10. Formato CSV e Geração de Tabelas (`scripts/analyze_benchmarks.py`)

Cabeçalho canônico de 43 colunas emitido por todos os runners:
```text
mcu,board,framework,sdk_version,compiler,cpu_freq_hz,sample_rate_hz,code_region,data_region,opt_level,lto,exec_mode,impl,case_id,controller_type,resonator_count,phase_comp,diagnostics,anti_windup,external_tracking,saturation_cond,timer_unit,mean,median,min,max_obs,stddev,p95,p99,jitter_range,jitter_p99,throughput_per_call,time_median_us,time_throughput_us,sample_count,throughput_calls,overhead,saturated_samples,aw_nonzero_samples,tracking_nonzero_samples,path_verified,coeff_hash,validation_result
```

Comando de análise reproduzível (futura Fase 12):
```sh
python3 scripts/analyze_benchmarks.py --strict capture_esp32.csv capture_g474.csv capture_h743.csv -o report_phase12.md
```
