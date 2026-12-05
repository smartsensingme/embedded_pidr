# Roadmap de Desenvolvimento — `embedded_pidr`

Legenda de status:
- `[ ] Pendente` — Ainda não iniciado.
- `[/] Em desenvolvimento` — Em andamento na sessão atual.
- `[!] Bloqueado` — Aguardando resolução de dependência ou aprovação.
- `[x] Concluído` — Implementação/documentação finalizada (aguardando validação/evidência).
- `[V] Validado` — Implementado e verificado com evidência registrada em `PROGRESS.md`.

> Uma tarefa somente é marcada como **Validada** após verificação efetiva com evidência registrada.

---

## Fase 0 — Preparação e análise dos componentes originais
**Status Geral**: Validado (revisão complementar concluída; aguardando autorização para iniciar a Fase 1)
**Dependências**: Nenhuma

- [V] Examinar ambiente de desenvolvimento e toolchains disponíveis
- [V] Inicializar repositório Git local (`embedded_pidr`)
- [V] Verificar HEAD local vs remoto dos três repositórios de referência e obter clones isolados atualizados em `.references/` sem modificar os repositórios originais
- [V] Registrar hashes completos atualizados: `esp_pid` (`6f0e509`), `esp_pr` (`9203077`), `esp_anti_windup` (`ba7b730`)
- [V] Analisar integralmente os algoritmos, contratos, realização incremental SOGI-Tustin (`esp_pr` `9203077`), otimizações numéricas e divergências
- [V] Criar e revisar os seis arquivos de memória persistente (`AGENTS.md`, `REQUIREMENTS.md`, `ARCHITECTURE.md`, `ROADMAP.md`, `DECISIONS.md`, `PROGRESS.md`)
- [V] Registrar decisões arquiteturais aprovadas (`ADR-002` a `ADR-006`, com `ADR-001` substituído por `ADR-006`)

**Critério de aceitação**: Todos os três componentes originais foram examinados nas versões atualizadas da branch `main`, hashes registrados, realização incremental SOGI-Tustin confirmada no `esp_pr` (`9203077`), ADRs aprovados e os 6 documentos persistentes atualizados. Nenhum código de produção implementado ainda.

---

## Fase 1 — Ambiente de testes e referências numéricas
**Status Geral**: Validado (aguardando autorização para iniciar a Fase 2)
**Dependências**: Fase 0 revisada e aprovada

- [V] Criar mecanismo reproduzível para obter os três repositórios nos hashes aprovados (`tests/references/references.manifest` + `scripts/fetch_references.sh`)
- [V] Criar `CMakeLists.txt` inicial para build C99 convencional (host), CTest, opções `PIDR_BUILD_LONG_TESTS` e `PIDR_ENABLE_SANITIZERS` (sem `-ffast-math`)
- [V] Preparar harness de testes de referência com stubs isolados (`tests/references/stubs/`) compilando e executando `esp_pid` (`6f0e509`), `esp_pr` (`9203077`) e `esp_anti_windup` (`ba7b730`) sem modificar os repositórios originais
- [V] Implementar modelos de referência em `double`: Ref B (incremental SOGI-Tustin), Ref C (função de transferência Tustin independente) e modelo unificado PIDR+AW (`tests/references/ref_models.{h,c}`)
- [V] Implementar e executar suítes de regressão PID (`test_ref_pid`), PR (`test_ref_pr`), Anti-Windup (`test_ref_anti_windup`) e precisão numérica (`test_numerical_precision`, modo rápido e modo prolongado até 2,5M amostras)
- [V] Executar CTest completo em modo Release, modo ASan+UBSan e modo prolongado; documentar tolerâncias fundamentadas e limitações numéricas em `docs/development/NUMERICAL_VALIDATION.md`

**Critério de aceitação**: Build CMake/CTest funcional no host (com ASan/UBSan); testes originais e vetores de regressão executados e aprovados contra `esp_pid` (`6f0e509`), `esp_pr` (`9203077`) e `esp_anti_windup` (`ba7b730`); referências em `double` (Ref B, Ref C, PIDR+AW) validadas e tolerâncias documentadas. Nenhum código de produção implementado ainda.

---

## Fase 2 — Arquitetura, API e gerenciamento de memória
**Status Geral**: Validado (aguardando autorização para iniciar a Fase 3)
**Dependências**: Fase 1

- [V] Projetar estruturas definitivas `pidr_model_t`, `pidr_controller_t`, `pidr_workspace_t`, descritores de buffers e diagnósticos opcionais
- [V] Definir `include/embedded_pidr.h` (prefixo `pidr_`, `pidr_err_t`, compatibilidade C++, zero limites globais, zero dependências de framework, API dual de tracking com `sample_id`)
- [V] Definir contratos internos (`src/pidr_internal.h`), preparação em dois passos (0 B workspace de preparação), validação portátil C99 de aliasing/overflow e estratégia de especialização (`pidr_exec_path_t`)
- [V] Implementar ciclo de vida e diagnósticos (`src/pidr_lifecycle.c`, `src/pidr_diagnostics.c`) e target CMake `embedded_pidr::embedded_pidr`
- [V] Revisar tolerâncias (validação matemática vs regressão numérica) e metodologia de testes extremos de regime permanente em `NUMERICAL_VALIDATION.md`
- [V] Validar com testes unitários (`test_phase2_memory_lifecycle`, 70 verificações), compatibilidade C++ (`test_cpp_compat`) e suíte completa da Fase 1 em Debug, Release e ASan+UBSan

**Critério de aceitação**: API pública compilável em C99 e C++; contratos de memória, capacidade zero/exata/insuficiente, >16 ressonadores, overflow, aliasing, atomicidade e consumo de memória verificados por testes automatizados (ativos em Debug e Release) sob ASan/UBSan. Nenhum núcleo matemático completo implementado ainda.

---

## Fase 3 — Núcleo PID portátil
**Status Geral**: Validado (aguardando autorização para iniciar a Fase 4)
**Dependências**: Fase 2

- [V] Separar `src/pidr_prepare.c` (Flash) com pré-cálculo em `double -> float` dos coeficientes PID de intervalo fixo (`dt_s`, `ki_dt`, `kd_signed`, `derivative_alpha`) mantendo atomicidade em dois passos (`ADR-007`)
- [V] Implementar `src/pidr_pid_core.c` (`pidr_pid_eval_fixed`, `pidr_pid_eval_variable_dt`, `pidr_pid_commit`) desacoplado da saturação global e pronto para futura integração PIDR/anti-windup
- [V] Implementar `src/pidr_update.c` (`pidr_update`, `pidr_update_variable_dt`) com caminhos especializados P/PI/PID sem tocar em recursos ressonantes, proteção `maximum_dt_s`, retenção de estado e garantias transacionais
- [V] Implementar e executar testes unitários (`test_phase3_pid_core`, 208 checks) e regressão contra `esp_pid` (`test_phase3_pid_regression`, 32.444 checks) em Debug, Release e ASan+UBSan
- [V] Realizar verificação de disassembly (`zero fdiv`, `zero double`, `zero libm` em `pidr_pid_eval_fixed`) e avaliação preliminar de desempenho no host

**Critério de aceitação**: Núcleo PID compila em C99 estrito, passa em todos os testes unitários e de regressão contra `esp_pid` (`6f0e509`) sob Debug, Release e ASan/UBSan, com zero dependências proibidas no núcleo.

---

## Fase 4 — Núcleo ressonante portátil
**Status Geral**: Validado (aguardando autorização para iniciar a Fase 5)
**Dependências**: Fase 3

- [V] Implementar preparação incremental SOGI-Tustin em `double -> float` (`k1, k2, ke, g, cp, cq, track_p, track_q`) e validação estrita de estabilidade de Jury pós-quantização em `src/pidr_prepare.c` (dois passos atômicos, 0 B workspace de preparação)
- [V] Implementar `src/pidr_resonator_core.c` preservando exatamente a ordem de operações, `fmaf()`, estados escalonados e despacho de fase/diagnósticos fora do laço, com workspace transacional sem limite global fixo
- [V] Adicionar caminho provisório PR-only em `src/pidr_update.c` preservando intacto o caminho PID puro ($N=0$) e mantendo PIDR reservado à Fase 5
- [V] Validar escalabilidade de 0 a 128 ressonadores (`test_phase4_resonator_core`, 3.635 checks) e regressão estrita 0-ULP contra `esp_pr` (`9203077`) + resposta em frequência e regime estacionário real (`test_phase4_pr_regression`, 658.324 checks) em Debug, Release e ASan+UBSan
- [V] Verificar disassembly (`14 fmadd`, `0 fdiv`, `0 fcvt`, `0 bl`) e benchmarks preliminares no host confirmando escalabilidade $O(N)$ e ausência de regressão no PID puro

**Critério de aceitação**: Núcleo ressonante passa em regressão estrita (0 ULP em coeficientes, estados e contribuições) e precisão numérica/estacionária; modelos com 0 a 128 ressonadores funcionam sem acessos fora de fronteira (ASan/UBSan).

---

## Fase 5 — Unificação PIDR
**Status Geral**: Validado (aguardando autorização para iniciar a Fase 6)
**Dependências**: Fase 4

- [V] Unificar ações P, I, D e ressonantes em `src/pidr_update.c` com única ação proporcional, histórico compartilhado (`error`, `previous_error`), soma global `((u_p + u_i) + u_d) + sum(u_{R,j})` e saturação global única
- [V] Preservar caminhos especializados PID puro ($N=0$), PR puro (`!has_integral && !has_derivative`) e PIDR unificado, com ponto de integração pronto para a Fase 6 antes do commit transacional conjunto
- [V] Validar todas as 16 combinações de `(P, I, D, R)`, superposição linear (`PI+R`, `PD+R`, `ID+R`, `PID+R`), falhas conjuntas (PID, R 0/meio/fim, overflow de soma global) e escalabilidade PIDR $N=1..128$ (`test_phase5_pidr_unification`, 28.729 checks)
- [V] Validar regressão contra composição original `esp_pid + esp_pr + esp_anti_windup` (`Tt = 0`) com `res_states = 0 ULP` (`test_phase5_pidr_regression`, 12.084 checks)
- [V] Criar benchmark reproduzível no host (`benchmarks/generic/bench_pidr_host.c`, 5 rodadas com mediana e dispersão) e validar todos os 15 testes em Release, Debug, ASan+UBSan e suíte prolongada

**Critério de aceitação**: Todas as 16 combinações válidas funcionam; modo PID puro não exige nem toca em recursos ressonantes; atomicidade conjunta, superposição e regressão 0-ULP dos ressonadores validadas sob ASan/UBSan.

---

## Fase 6 — Anti-windup centralizado e tracking externo (Subdividida em 6A–6D)

### Fase 6A — Fundamentação matemática, análise das alternativas e decisões arquiteturais
**Status Geral**: Validado (aguardando aprovação dos ADRs 012–016 e autorização para iniciar a Fase 6B)
**Dependências**: Fase 5

- [V] Auditar ajuste de teste da Fase 5 (confirmado erro de setup isolado em teste sem ocultar regressões)
- [V] Formalizar equações definitivas com índices temporais, demonstração de $\Delta I + \sum \Delta u_{R,j} = \delta$ e análise de quantização em `docs/development/ANTI_WINDUP_DESIGN.md`
- [V] Executar simulações comparativas em malha fechada (1ª e 2ª ordem, $N \in \{1, 3, 7\}$, tracking externo) via `tests/numerical/sim_phase6a_aw_policies.c`
- [V] Registrar propostas de decisões arquiteturais (`ADR-012` a `ADR-016`) e planos detalhados das Fases 6B, 6C e 6D

**Critério de aceitação**: Fundamentação matemática completa, simulações reproduzíveis registradas, zero alterações no núcleo de produção, ADRs pendentes apresentados para aprovação.

### Fase 6B — Implementação do anti-windup interno centralizado
**Status Geral**: Validado (aguardando aprovação do `ADR-017` e autorização para iniciar a Fase 6C)
**Dependências**: Fase 6A

- [V] Implementar cálculo de `aw_alpha` em `double` e normalização global (`AUTO` hierárquica / `EXPLICIT` com escala invariante) em `src/pidr_prepare.c`
- [V] Criar `src/pidr_anti_windup.c` com correção do integrador, projeção ortogonal ressonante (`track_p`, `track_q`) e fast-path `if (correction == 0.0f)`
- [V] Integrar nos 3 caminhos especializados de `src/pidr_update.c` (incluindo modo legado Euler em PID puro conforme `ADR-014`)
- [V] Validar regressão estrita contra `esp_pr` (`9203077`) com AW ativo, `esp_pid` (`6f0e509`, legado vs exponencial), composição `esp_pid + esp_pr + esp_anti_windup` (`ba7b730`), pesos zero, $T_t=0$ e atomicidade sob Debug, Release e ASan/UBSan

**Critério de aceitação**: Anti-windup interno operacional nos 3 caminhos com zero regressão no fast-path não saturado, regressão estrita contra `esp_pr` com AW aprovada e zero falhas em ASan/UBSan.

### Fase 6C — Implementação do tracking externo
**Status Geral**: Validado (aguardando autorização para iniciar a Fase 6D)
**Dependências**: Fase 6B

- [V] Implementar `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` em `src/pidr_anti_windup.c` sobre residual $\Delta u_{ext} = u_{actual} - u_{sat}$, reutilizando `pidr_aw_step_alpha()`, `pidr_aw_apply_integral()` e `pidr_aw_apply_resonators()`
- [V] Garantir atomicidade transacional independente, cálculo sob demanda de $\alpha_{aw}$ em intervalo variável não saturado, retry após falha, rejeição de duplicatas/atrasos, restrição `ADR-017` em `PIDR_AW_EULER_LEGACY` e fast-path quando `correction == 0.0f`
- [V] Validar todos os casos de borda, equivalência 2-etapas vs 1-etapa, regressão vs `esp_pr`, simulações preliminares em malha fechada (1ª e 2ª ordem) e benchmarks sob Debug, Release e ASan/UBSan

**Critério de aceitação**: APIs de tracking externo validadas sem duplicação de correção, com todos os casos de borda e garantias transacionais cobertos por testes automatizados.

### Fase 6D — Validação integrada, regressão, malha fechada e benchmarks
**Status Geral**: Validado (Fase 6 integralmente concluída; aguardando autorização para iniciar a Fase 7)
**Dependências**: Fase 6C

- [V] Auditar alterações nos testes da Fase 6C e atomicidade de `last_step_aw_alpha` sob demanda (`test_phase6d_integrated_faults_scalability`)
- [V] Validar regressão completa contra composição `esp_pid + esp_pr + esp_anti_windup` (`ba7b730`) com AW e tracking externo ativos (com/sem fase, pesos iguais/desiguais) e análise prolongada de precisão em 10.000 passos (`test_phase6d_openloop_precision`)
- [V] Validar escalabilidade $N \in \{0, 1, 3, 5, 16, 17, 32, 64, 128\}$ com AW e tracking externo ativos, modelo compartilhado e workspace compartilhado serializado
- [V] Consolidar suíte reproduzível de simulações em malha fechada (`test_phase6d_closed_loop` com exportação `--csv`), recuperação harmônica DFT (60/180/300/420 Hz) e estudo de cancelamento entre estados internos
- [V] Executar 22/22 testes em Release, Debug e ASan/UBSan, suíte numérica prolongada e consolidar evidências em `docs/development/INTEGRATED_VALIDATION.md`

**Critério de aceitação**: Fase 6 integralmente validada em malha aberta, malha fechada, regressão contra os 3 componentes originais, escalabilidade e sanitizers.

---

## Fase 7 — Validação numérica, segurança de memória e desempenho genérico
**Status Geral**: Validado (núcleo portátil C99 congelado e caracterizado; aguardando autorização para iniciar a Fase 8 — ESP-IDF)
**Dependências**: Fase 6

- [V] Auditar portabilidade ISO C99 com warnings estritos (`-Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wcast-qual -Wundef`: 0 warnings) e auditoria estática limpa
- [V] Validar matriz de otimização (`-O0`, `-O2`, `-O3`, `-Os`, `-O3 -flto`) e sanitizers (ASan + UBSan) com 23/23 testes CTest aprovados
- [V] Auditar instruções FMA, símbolos externos (`nm -u`), quadros de pilha ($O(1)$, máx. `160 B` em `pidr_update`) e tamanho de código (`.text` hot path: `4,69–4,81 KB`)
- [V] Validar subnormais, modo experimental FTZ (ARM64), fronteira de Jury (`10..100 kHz / 60..1 Hz`) e ensaio prolongado de 200.000 amostras com AW/tracking intermitentes (`NRMSE = 1.07e-06`, zero deriva)
- [V] Validar consumo CMake independente (C99 e C++17 sem `.references/`), benchmarks comparativos e planejamento detalhado das Fases 8 (ESP-IDF) e 9 (Zephyr) em `docs/development/PORTABILITY_VALIDATION.md`

**Critério de aceitação**: Núcleo portátil 100% validado no ambiente genérico sem falhas de memória ou regressões numéricas não explicadas.

---

## Fase 8 — Integração ESP-IDF
**Status Geral**: Validado em compilação, linkedição e auditoria ELF/MAP (execução em hardware físico pendente por ausência de placa conectada; aguardando aprovação para iniciar a Fase 9 — Zephyr)
**Dependências**: Fase 7

- [V] Configurar `CMakeLists.txt` dual (CMake puro estático/compartilhado + `idf_component_register`), `idf_component.yml` (`idf: ">=5.0"`), `Kconfig` (`CONFIG_EMBEDDED_PIDR_IN_IRAM` padrão `n`) sem alterar `include/` nem `src/`
- [V] Criar `esp_idf/linker.lf` para relocação seletiva (`noflash`) das 4 unidades de tempo real + `pidr_lifecycle: pidr_get_sample_id`, mantendo preparação/ciclo de vida/diagnósticos em Flash e sem fallback silencioso
- [V] Criar exemplos ESP-IDF (`examples/esp_idf/pid_basic`, `pidr_multiresonant` com C++, e `pidr_iram_relocation` com `DRAM_ATTR`) e script automatizado `scripts/verify_esp_idf_elf.py`
- [V] Compilar 15 configurações em ESP-IDF v6.0 (`esp32`, `esp32s3`, `esp32p4`, `esp32c3`, `esp32c6`, `IN_IRAM=n/y`), auditar ELF/MAP, `fmaf()`, `memcpy()`, `expm1f()`, `__divsf3`, tamanhos reais em 32 bits e revalidar CMake genérico (23/23 CTest + ASan/UBSan + shared lib + C99/C++17)

**Critério de aceitação**: Integração ESP-IDF implementada e compilada; posicionamento em IRAM verificado em ELF/MAP (execução em hardware físico explicitamente registrada como pendente por ausência de placa conectada).

---

## Fase 9 — Integração Zephyr RTOS
**Status Geral**: Validado em compilação, linkedição e auditoria ELF/MAP (execução em hardware físico pendente por ausência de placa conectada; aguardando aprovação para iniciar a Fase 10 — Benchmarks)
**Dependências**: Fase 7 (pode rodar após Fase 8)

- [V] Criar `zephyr/module.yml`, `zephyr/CMakeLists.txt`, `zephyr/Kconfig` sem alterar `include/` nem `src/` (`CONFIG_EMBEDDED_PIDR_RELOCATE=n` por padrão)
- [V] Implementar relocação via `zephyr_code_relocate()` (`NOKEEP` + `FILTER ".*pidr_get_sample_id"`) com seleção automática (`ITCM` -> CCM executável) e manual, sem fallback silencioso para Flash e com bloqueios de segurança (DTCM, STM32F4 CCM, aliasing `sram0`/CCM no STM32G474, ECC ITCM no STM32H7)
- [V] Criar exemplos (`examples/zephyr/{pid_basic,pidr_multiresonant,pidr_relocation}`), overlays Devicetree (`nucleo_g474re.overlay`, `nucleo_h743zi.overlay`) e script automatizado `scripts/verify_zephyr_elf.py`
- [V] Compilar e auditar matriz completa em Zephyr `4.4.99` / SDK `1.0.1` (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`, 7/7 testes negativos, FPU/FMA 18× `vfma.f32`, ABI ARM, pilha `-fstack-usage`) e revalidar CMake genérico + ESP-IDF v6.0

**Critério de aceitação**: Módulo Zephyr implementado e validado nos alvos disponíveis; limitações de placa/Devicetree/toolchain documentadas.

---

## Fase 10 — Infraestrutura de benchmarks e auditoria técnica final (Subdividida em 10A e 10B)
**Dependências**: Fases 8 e 9

### Fase 10A — Infraestrutura de benchmarks embarcados
**Status Geral**: Validado e aprovado (host, compilação cruzada e auditoria ELF/MAP; commit `7cbe5c9`)

- [V] Criar núcleo compartilhado C99 sem `malloc` em `benchmarks/common/` (46 casos padronizados `N=0..128`, 10 casos de comparação com originais fixados, motor estatístico média/mediana/min/max/stddev/P95/P99/jitter + throughput, verificação de caminhos, hash de coeficientes, suíte embarcada `V1..V9` com 2.453 verificações e CSV de 43 colunas)
- [V] Criar runners `benchmarks/generic/bench_generic_runner.c`, `benchmarks/esp_idf/` (`esp_cpu_get_cycle_count()`, Core 0, `DRAM_ATTR`, presets Flash/IRAM/`-O2`/`-O3`/`-Os`/`-Og`/originais) e `benchmarks/zephyr/` (`DWT->CYCCNT` com LAR Cortex-M7, overlays STM32G474 CCM e STM32H743 ITCM/DTCM, presets `-O2`/`-O3`/`-Os`/`-Og`/LTO-Flash)
- [V] Criar e validar `scripts/analyze_benchmarks.py` (`--strict`, auditoria de `coeff_hash` e geração de tabelas Markdown), investigar causa ABI de `sizeof(pidr_model_t)` (`-fshort-enums`) e auditar 7/7 builds ESP-IDF + 7/7 builds Zephyr + 24/24 CTest (Release e ASan+UBSan) com zero alterações em `include/`/`src/`

### Fase 10B — Auditoria técnica final e preparação para lançamento
**Status Geral**: Validado (congelamento funcional preservado; primeira versão independente de hardware físico conforme `ADR-020`; aguardando autorização para iniciar a Fase 11)

- [V] Auditar integralmente o núcleo C99 (`include/`, `src/`) e a API pública (`embedded_pidr.h`), confirmando 0 defeitos bloqueadores e núcleo congelado desde a Fase 7
- [V] Executar validação independente de hardware: 24/24 CTest em AppleClang 21.0.0 (Release, Debug, ASan+UBSan, Long tests) e **GNU GCC 16.2.0** (0 warnings C99 estrito + 24/24 CTest Release), biblioteca estática/compartilhada e consumidores externos C99/C++17 sem `.references/`
- [V] Auditar integrações CMake/ESP-IDF/Zephyr, dependências do caminho crítico, consumo consolidado de memória, infraestrutura de benchmarks, organização do repositório e licenciamento
- [V] Criar `docs/development/RELEASE_READINESS.md`, registrar `ADR-020` e atualizar toda a documentação persistente, incluindo plano da Fase 11 (documentação pública + CI) e escopo da futura Fase 12

**Critério de aceitação**: Núcleo congelado e auditado sem bloqueadores, validação independente de hardware aprovada em Clang e GCC, preparação de lançamento registrada em `RELEASE_READINESS.md` e validação física explicitamente transferida para a Fase 12.

---

## Fase 11 — Documentação, integração contínua e preparação da primeira versão pública
**Status Geral**: Validado (`v0.1.0` preparada; encerra o ciclo atual de desenvolvimento; publicação remota aguarda autorização explícita)
**Dependências**: Fase 10B (não depende de hardware físico)

- [V] Finalizar `README.md` (EN), `README.pt-br.md` (PT-BR), documentação completa da API/usuário em `docs/user/`, diagramas SVG, guia de migração dos 3 componentes originais, `LICENSE` (MIT), `NOTICE`, `Doxyfile` e `CHANGELOG.md`
- [V] Aprimorar comentários Doxygen em `include/embedded_pidr.h` e `help` em `Kconfig` sem alterar código ou ABI (0 linhas alteradas em `src/`)
- [V] Consolidar catálogo de exemplos reproduzíveis (`examples/generic/`, `examples/esp_idf/`, `examples/zephyr/`) compilados e verificados sem caminhos absolutos locais
- [V] Implementar workflows de GitHub Actions (`host-matrix.yml`, `esp-idf.yml`, `zephyr.yml`, validados sintaticamente via `PyYAML`; execução remota pendente de push)
- [V] Executar validação final (`24/24` CTest em AppleClang e GNU GCC 16, ASan+UBSan, Long tests, static/shared, exemplos sem `.references/`, ESP-IDF v6.0 `esp32s3` IRAM + `verify_esp_idf_elf.py`, 81 links internos) e atualizar documentação persistente

**Critério de aceitação**: Todos os entregáveis públicos da versão `0.1.0` concluídos e verificados sem depender de hardware físico; limitações e estado da validação física transparentemente documentados.

---

## Fase 12 — Validação física, benchmarks embarcados e otimizações fundamentadas em medições *(Atividade Futura — Fora do Escopo da 1ª Versão)*
**Status Geral**: Adiada para execução futura (não bloqueia a primeira versão pública — `ADR-020`)
**Dependências**: Disponibilidade de placas físicas conectadas

### Escopo e Recursos Já Preparados
- **Hardware necessário**: ESP32, ESP32-S3, ESP32-P4 (opcionalmente ESP32-C3/C6 para referência sem FPU), STM32G474 (`nucleo_g474re`, CCM SRAM) e STM32H743 (`nucleo_h743zi`, ITCM + DTCM).
- **Programas de benchmark prontos**: `benchmarks/common/` (46 casos `N=0..128` + 10 casos originais + validação embarcada `V1..V9`), `benchmarks/esp_idf/` (`esp_cpu_get_cycle_count()`, Core 0, `DRAM_ATTR`) e `benchmarks/zephyr/` (`DWT->CYCCNT` com LAR Cortex-M7, overlays CCM/ITCM/DTCM).
- **Comandos de compilação e gravação**:
  - ESP-IDF: `idf.py -C benchmarks/esp_idf -B <build> -DIDF_TARGET=<target> -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.iram.defaults;sdkconfig.opt_o2.defaults" build flash monitor` (e variantes Flash/`-O3`/`-Os`/`-Og`/`-DPIDR_BENCH_ENABLE_ORIGINALS=ON`).
  - Zephyr: `west build -p always -b nucleo_g474re -d <build> benchmarks/zephyr -- -DZEPHYR_EXTRA_MODULES="$(pwd)" -DEXTRA_CONF_FILE="prj_relocate.conf;prj_opt_o2.conf"` + `west flash` (e `nucleo_h743zi` com `prj_relocate.conf;prj_dtcm.conf`).
- **Captura e análise**: capturar saída serial CSV (43 colunas) e executar `python3 scripts/analyze_benchmarks.py --strict capture_*.csv -o report_phase12.md`.
- **Critérios de validação numérica**: `V1..V9 = PASS` (2.453 checks) em todos os MCUs, auditoria de `# COEFF_DIGEST` / `coeff_hash` entre plataformas, sonda de FMA em hardware e `path_verified == 1` em 100% dos casos.
- **Critérios de comparação de desempenho**: comparações equivalentes (mesmo `-O`, mesmo `N`, mesmo caminho), separando latência individual (`median`, `p95`, `p99`, `max_obs`, `jitter`) de throughput em bloco, consumo real de pilha (`uxTaskGetStackHighWaterMark` / `k_thread_stack_space_get`) e efeitos de cache/wait states.
- **Investigações de otimização pendentes (somente após medições físicas)**:
  - [ ] Avaliar impacto real de `memcpy()` em Flash via `__memcpy_veneer` em `pidr_resonator_commit()` nos STM32 vs cópia explícita em laço C99 / inlining
  - [ ] Avaliar exclusão opcional de funcionalidades não utilizadas (`REQ-PERF-03`, ex.: `PIDR_ENABLE_RESONATORS`) para aplicações PID puro
  - [ ] Comparar fisicamente ESP32, ESP32-S3, ESP32-P4, STM32G474 (Flash vs CCM vs Flash+LTO) e STM32H743 (Flash+SRAM vs ITCM+SRAM vs ITCM+DTCM)
  - [ ] Medir latência máxima observada, jitter, WCET experimental, consumo real de pilha e validar execução prática com cache desabilitado (quando seguro/auditado)
