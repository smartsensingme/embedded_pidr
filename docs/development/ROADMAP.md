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

## Fase 6 — Anti-windup centralizado e tracking externo
**Status Geral**: Pendente
**Dependências**: Fase 5

- [ ] Implementar `src/pidr_anti_windup.c` com $\alpha_{aw} = -\operatorname{expm1}(-T_s/T_t)$ pré-calculado em `double`
- [ ] Implementar normalização de pesos ($w_I + \sum w_{R,j} = 1$) e distribuição ponderada para integrador e ressonadores (`track_p`, `track_q`)
- [ ] Implementar `pidr_apply_tracking()` com residual $\Delta u_{ext} = u_{actual} - u_{sat}$ sem duplicação de correção e proteção contra chamadas repetidas/fora de ordem
- [ ] Implementar simulações de malha fechada (plantas 1ª/2ª ordem, perturbações harmônicas, saturação de atuador)
- [ ] Validar regressão contra `esp_pid`, `esp_pr` e composição `esp_pid + esp_pr + esp_anti_windup`

**Critério de aceitação**: Testes isolados, de regressão e de malha fechada aprovados; ausência de correção duplicada e garantias transacionais verificadas.

---

## Fase 7 — Validação numérica, segurança de memória e desempenho genérico
**Status Geral**: Pendente
**Dependências**: Fase 6

- [ ] Executar suíte completa de precisão numérica (10 kHz a 100 kHz; 60 Hz, 10 Hz, 1 Hz; diferentes $Q$; comparação ilustrativa vs biquad)
- [ ] Executar testes prolongados, subnormais, múltiplas instâncias, 0..128 ressonadores
- [ ] Executar toda a suíte sob AddressSanitizer e UndefinedBehaviorSanitizer
- [ ] Avaliar consumo de memória, pilha e benchmarks genéricos em host (`-O2`, `-O3`, `-Os`, FMA)
- [ ] Documentar faixa numérica suportada e limitações observadas

**Critério de aceitação**: Núcleo portátil 100% validado no ambiente genérico sem falhas de memória ou regressões numéricas não explicadas.

---

## Fase 8 — Integração ESP-IDF
**Status Geral**: Pendente
**Dependências**: Fase 7

- [ ] Configurar `CMakeLists.txt` dual (CMake puro + `idf_component_register`), `idf_component.yml`, `Kconfig` (`CONFIG_EMBEDDED_PIDR_IN_IRAM` padrão `n`)
- [ ] Criar `esp_idf/linker.lf` para relocação seletiva do caminho crítico na IRAM (preparação permanece em Flash)
- [ ] Criar exemplos ESP-IDF (incluindo IRAM)
- [ ] Compilar para alvos ESP32 / ESP32-S3 / ESP32-P4 e inspecionar ELF/MAP (quando ESP-IDF disponível; caso contrário registrar pendência)

**Critério de aceitação**: Integração ESP-IDF implementada e compilada; posicionamento em IRAM verificado em ELF/MAP (ou pendência de toolchain/hardware explicitamente registrada).

---

## Fase 9 — Integração Zephyr RTOS
**Status Geral**: Pendente
**Dependências**: Fase 7 (pode rodar após Fase 8)

- [ ] Criar `zephyr/module.yml`, `zephyr/CMakeLists.txt`, `zephyr/Kconfig`
- [ ] Implementar relocação via `zephyr_code_relocate()` com seleção automática (ITCM / CCM / SRAM) e manual, sem fallback silencioso para Flash
- [ ] Criar exemplos e overlays Devicetree para STM32G474 (CCM SRAM) e STM32H7 (ITCM + documentação DTCM)
- [ ] Compilar e verificar ELF/MAP (quando SDK Zephyr disponível; caso contrário registrar pendência)

**Critério de aceitação**: Módulo Zephyr implementado e validado nos alvos disponíveis; limitações de placa/Devicetree/toolchain documentadas.

---

## Fase 10 — Benchmarks em microcontroladores e otimização final
**Status Geral**: Pendente
**Dependências**: Fases 8 e 9

- [ ] Implementar benchmarks reproduzíveis (`benchmarks/generic`, `benchmarks/esp_idf`, `benchmarks/zephyr`) usando `DWT->CYCCNT` (STM32) e contador de ciclos ESP32
- [ ] Comparar PID, PR e PIDR contra os três componentes originais e entre regiões de memória (Flash, SRAM, CCM, ITCM, IRAM)
- [ ] Corrigir eventuais regressões de desempenho sem violar precisão numérica (reexecutando testes de regressão)

**Critério de aceitação**: Benchmarks disponíveis e resultados medidos (ou pendência de hardware físico explicitamente registrada).

---

## Fase 11 — Documentação, exemplos, CI e preparação da versão inicial
**Status Geral**: Pendente
**Dependências**: Fase 10

- [ ] Finalizar `README.md` (EN) e `README.pt-br.md` (PT-BR), guia de migração, `LICENSE` e `CHANGELOG.md`
- [ ] Finalizar os 19 exemplos completos
- [ ] Implementar workflows de GitHub Actions (GCC, Clang, C++, ASan/UBSan, ESP-IDF, Zephyr, STM32G474, STM32H7)
- [ ] Revisar requisitos, ADRs e produzir relatório final de conclusão

**Critério de aceitação**: Todos os requisitos obrigatórios atendidos com evidências; pendências e limitações documentadas.
