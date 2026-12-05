# Requisitos do Projeto `embedded_pidr`

Este documento registra os requisitos técnicos e funcionais derivados da especificação do projeto (`instructions.md`) e da análise dos três repositórios de referência.

Classificação:
- **Obrigatório (OBR)**: Requisito mandatório para conclusão técnica do projeto. Não remover ou alterar sem justificativa explícita e aprovação do responsável.
- **Desejável (DES)**: Requisito fortemente recomendado, a ser atendido sempre que tecnicamente viável.
- **Opcional (OPC)**: Funcionalidade adicional útil que não bloqueia a conclusão.

> **Nota de Escopo da Primeira Versão (`ADR-020`, Fase 10B)**: A primeira versão pública do `embedded_pidr` é concluída **sem depender de execução em hardware físico**. Os critérios de verificação em MCU são atendidos nesta versão por execução completa no host (AppleClang + GNU GCC), compilação cruzada e auditoria automatizada ELF/MAP, ficando a validação física em placas reais e o requisito desejável `REQ-PERF-03` transferidos para a futura **Fase 12** (ver matriz detalhada em `docs/development/RELEASE_READINESS.md`).

---

## 1. Requisitos de Portabilidade e Independência de Frameworks

| ID | Prioridade | Descrição | Critério de Verificação |
|---|---|---|---|
| REQ-PORT-01 | OBR | Todo o núcleo matemático (`include/`, `src/`) deve ser escrito em C99 puro, compilável com GCC e Clang sob `-std=c99 -Wall -Wextra -Wpedantic`. | Compilação limpa em CI/host com GCC e Clang. |
| REQ-PORT-02 | OBR | Zero dependências de frameworks, SO, HAL, CMSIS, periféricos ou timers no núcleo (`esp_err.h`, `esp_attr.h`, `IRAM_ATTR`, `__ramfunc`, `#ifdef ESP_PLATFORM`, `#ifdef __ZEPHYR__`, etc.). | Inspeção estática / grep automatizado no núcleo + build standalone sem SDKs. |
| REQ-PORT-03 | OBR | Cabeçalhos públicos compatíveis com C++ (`extern "C"`). | Teste de compilação com compilador C++. |
| REQ-PORT-04 | OBR | Zero dependência de compilação sobre `esp_pid`, `esp_pr` ou `esp_anti_windup`. | Build standalone e em frameworks sem esses componentes. |
| REQ-PORT-05 | OBR | A biblioteca não deve criar timers, threads, tarefas, interrupções nem ler relógios do sistema. | Revisão de código e símbolos linkados. |

---

## 2. Requisitos Matemáticos e de Estrutura Unificada

| ID | Prioridade | Descrição | Critério de Verificação |
|---|---|---|---|
| REQ-MATH-01 | OBR | Núcleo matemático unificado combinando ações P, I, D (filtrada) e $N \ge 0$ ações ressonantes em uma única estrutura: $v[k] = u_P[k] + u_I[k] + u_D[k] + \sum_{j=1}^{N} u_{R,j}[k]$, com uma única ação proporcional, uma única saturação global $u[k] = \operatorname{sat}(v[k])$ e $\Delta u[k] = u[k] - v[k]$. | Testes unitários e de regressão para todas as combinações (P, I, D, PI, PD, PID, R, PR, PIR, PDR, PIDR). |
| REQ-MATH-02 | OBR | Suportar combinações sem ação proporcional (I, D, R, IR, etc.) e definir explicitamente o comportamento de configuração sem nenhuma ação habilitada. | Testes unitários cobrindo configurações degeneradas. |
| REQ-MATH-03 | OBR | Preservar significado físico dos ganhos, unidades, discretização, filtro derivativo de 1ª ordem e seleção da derivada (sobre erro ou sobre medição) do `esp_pid`. | Testes de regressão comparando `embedded_pidr` (modo PID) vs `esp_pid`. |
| REQ-MATH-04 | OBR | Modo principal de intervalo fixo ($T_s$ informado em `prepare`) com pré-cálculo de todos os coeficientes dependentes da configuração e de $T_s$ (sem recálculo na atualização periódica). | Inspeção de código + testes funcionais e benchmarks. |
| REQ-MATH-05 | OBR | Preservar modo de intervalo variável (`dt_s` por amostra) para configurações **sem ressonadores ativos**, rejeitando com erro apropriado quando usado com ressonadores ativos. | Testes unitários de `pidr_update_variable_dt()` e casos de erro. |
| REQ-MATH-06 | OBR | Comportamento definido para `dt_s` inválido (`dt_s <= 0` ou `dt_s >= maximum_dt_s`) no modo variável: manter estados dinâmicos (I e filtro D), atualizar P e saída, sinalizar `last_dt_valid = false` (conforme `esp_pid`). | Testes unitários de retenção de estado com `dt` inválido. |

---

## 3. Requisitos Críticos de Precisão Numérica dos Ressonadores

| ID | Prioridade | Descrição | Critério de Verificação |
|---|---|---|---|
| REQ-NUM-01 | OBR | Preservar diretamente a realização incremental SOGI-Tustin do `esp_pr` (`9203077`): coeficientes `(k1, k2, ke, g, cp, cq, track_p, track_q)`, prewarping individual $g = \tan(\pi f_i / f_s)$, atualização incremental com `fmaf()` e $q[k] = \operatorname{fmaf}(g, p[k] + p[k-1], q[k-1])$ (não substituir por biquad / Forma Direta I ou II nem alterar ordem de operações sem justificativa). | Revisão matemática + regressão contra `esp_pr` (`9203077`) + testes numéricos contra referência em `double` (10 kHz a 100 kHz, 1 Hz a 60 Hz+). |
| REQ-NUM-02 | OBR | Calcular todos os coeficientes ressonantes e funções transcendentais (`tan`, `sin`, `cos`, `expm1`) exclusivamente em `double` durante a preparação do modelo (`pidr_prepare`), convertendo para `float` apenas os coeficientes definitivos. | Inspeção de código + ausência de transcendentais no caminho crítico. |
| REQ-NUM-03 | OBR | Executar a atualização periódica em `float`, preservando coeficientes incrementais, estados escalonados, uso de `fmaf()` e fast-path quando a correção de anti-windup é zero, evitando divisões e conversões desnecessárias para `double`. | Inspeção de código e disassembly (quando aplicável) + benchmarks. |
| REQ-NUM-04 | OBR | Preservar caminhos especializados determinados na preparação para ressonadores **sem** compensação de fase ($u_i = p_i$, tracking apenas em $p_i$) e **com** compensação de fase ($\phi_i$, $c_p = \cos\phi_i$, $c_q = -\sin\phi_i$, $u_i = \operatorname{fmaf}(c_p, p_i, c_q q_i)$, tracking ortogonal `track_p`, `track_q`), além de `phase_lead_rad` opcional em `pidr_make_harmonics()`. | Testes unitários, de resposta em frequência (amplitude e fase) e regressão contra `esp_pr` (`9203077`). |
| REQ-NUM-05 | OBR | Verificar estabilidade estrita de Jury **após** quantização dos coeficientes para `float`, diretamente sobre `(k1, k2, g)` em `double`: $g k_2 - k_1 > 0$, $-2 g k_2 > 0$, $4 + 2 k_1 > 0$. | Testes unitários com polos marginais/extremos e verificação numérica. |
| REQ-NUM-06 | OBR | Não utilizar `-ffast-math` ou `-Ofast` nos alvos da biblioteca; manter verificações válidas de `isfinite()` / `NaN` / `Inf`. | Revisão de CMakeLists + testes de falha numérica (`NaN`, `Inf`, overflow). |
| REQ-NUM-07 | OBR | Distinguir explicitamente critérios de **validação matemática** (vs modelos `double` independentes) e **regressão numérica** (vs `esp_pr` `9203077` / `esp_pid` `6f0e509`, exigindo equivalência bit a bit ou limites estritos em ULP/erro medido real), conforme `NUMERICAL_VALIDATION.md`. | Suítes de regressão e validação numérica nas Fases 3–7. |

---

## 4. Requisitos de Memória, Limites e Garantias Transacionais

| ID | Prioridade | Descrição | Critério de Verificação |
|---|---|---|---|
| REQ-MEM-01 | OBR | Zero alocação dinâmica interna (`malloc`, `calloc`, `realloc`, `free`, `alloca`) e zero VLAs no caminho crítico. | Inspeção de código + verificação de símbolos + testes com ASan/UBSan. |
| REQ-MEM-02 | OBR | Eliminação completa de limite global fixo de ressonadores (ex.: `MAX_RESONATORS = 16`). Usar `size_t` para capacidades, contagens e índices. | Testes com 0, 1, 3, 5, 16, 17, 32, 64 e 128 ressonadores simultaneamente. |
| REQ-MEM-03 | OBR | Separação clara entre **Modelo** (imutável, compartilhável por múltiplas instâncias), **Instância** (estados independentes) e **Workspace** (buffers temporários para commit transacional). | Testes com múltiplas instâncias compartilhando modelo e workspace serializado. |
| REQ-MEM-04 | OBR | Buffers dimensionados e fornecidos pela aplicação, com validação de ponteiros, capacidades, sobreposição inválida e overflow de cálculo de tamanhos. | Testes unitários de fronteira de memória + ASan/UBSan. |
| REQ-MEM-05 | OBR | Configurações com zero ressonadores (modo PID puro) não devem exigir buffers de coeficientes, estados, workspace ou diagnósticos ressonantes, nem executar laços ressonantes. | Testes unitários passando ponteiros ressonantes `NULL` + comparação de consumo de RAM e tempo com `esp_pid`. |
| REQ-MEM-06 | OBR | Garantias transacionais em `prepare`, `update` e `apply_tracking`: qualquer erro de argumento ou falha numérica (`NaN`/`Inf`/overflow) preserva intactos todos os estados anteriores e a saída, sem reset automático implícito. | Testes de atomicidade por comparação `memcmp` antes/depois de falhas. |

---

## 5. Requisitos de Anti-Windup Centralizado e Tracking Externo

| ID | Prioridade | Descrição | Critério de Verificação |
|---|---|---|---|
| REQ-AW-01 | OBR | Anti-windup interno centralizado pós-amostra via back-calculation exponencial com $\alpha_{aw} = -\operatorname{expm1}(-T_s / T_t)$ pré-calculado em `double` (modo fixo) e $\alpha_{aw} = -\operatorname{expm1f}(-dt_s / T_t)$ como padrão no modo variável, com opção opcional de Euler linear (`dt_s / T_t`) para configurações exclusivamente PID quando compatibilidade legada ou menor custo computacional for requerido. | Testes unitários e de regressão distinguindo ações P/I/D, regime não saturado, modo legado (se habilitado) e diferenças esperadas de anti-windup. |
| REQ-AW-02 | OBR | Distribuição ponderada configurável entre integrador ($w_I$) e ressonadores ($w_{R,j}$), com pesos não negativos normalizados na preparação ($w_I + \sum w_{R,j} = 1$). Nunca aplicar correção à ação P nem à ação D. | Testes com diferentes pesos, pesos nulos, apenas I, apenas R, I+R e anti-windup desabilitado. |
| REQ-AW-03 | OBR | Correção dos estados ressonantes respeitando representação escalonada e compensação de fase (`track_p = w_j * cos(phi_j)`, `track_q = -w_j * sin(phi_j)`), com fast-path quando a correção é zero e skip de $q_j$ quando não há compensação de fase. | Testes unitários com e sem compensação de fase e regressão contra `esp_pr` (`9203077`). |
| REQ-AW-04 | OBR | Equivalência controlada nos casos particulares: modo PID puro compatível com `esp_pid` (distinguindo P/I/D, regime não saturado, modo legado opcional e diferença esperada de AW), modo PR puro compatível com `esp_pr` (`9203077`), modo PIDR compatível com composição `esp_pid + esp_pr + esp_anti_windup` (`ba7b730`). | Testes de regressão e testes em malha fechada. |
| REQ-AW-05 | OBR | API de tracking externo opcional `pidr_apply_tracking(&controller, actual_output)` operando sobre o residual adicional $\Delta u_{ext} = u_{actual} - u_{sat}$ sem duplicar correção interna; ausência de chamada não bloqueia próximo `update`; chamada repetida na mesma amostra rejeitada sem reaplicação; chamada inválida não muta estados; coeficiente correspondente ao período efetivo da amostra; comportamento definido para chamadas atrasadas/fora de ordem (avaliando identificador de amostra se necessário). | Testes unitários de tracking externo, chamadas omitidas, repetidas, fora de ordem e recuperação de falha. |

---

## 6. Requisitos de Desempenho e Especialização

| ID | Prioridade | Descrição | Critério de Verificação |
|---|---|---|---|
| REQ-PERF-01 | OBR | Complexidade computacional linear $O(N)$ na atualização periódica para $N$ ressonadores, sem recursão ou operações bloqueantes. | Revisão de código + benchmarks escalando $N$. |
| REQ-PERF-02 | OBR | Caminhos de execução especializados determinados na preparação do modelo (evitando ramos/laços desnecessários para ações desabilitadas e para ressonadores com/sem fase). | Benchmarks comparando P, PI, PID, PR, PIR, PIDR vs componentes originais. |
| REQ-PERF-03 | DES | Opções de configuração em tempo de compilação (CMake e Kconfig) para excluir funcionalidades não utilizadas (ex.: `ENABLE_INTEGRAL`, `ENABLE_DERIVATIVE`, `ENABLE_RESONATORS`), preservando preferencialmente a ABI ou documentando impactos. | Compilação condicional em testes/CI. |
| REQ-PERF-04 | OBR | Preservar integralmente as otimizações de caminho crítico identificadas na Fase 1: (1) fast-path quando `correction == 0.0f`; (2) despacho da compensação de fase fora do laço; (3) ausência de multiplicações redundantes pelos ganhos incorporados aos estados; (4) pré-cálculo dos coeficientes de anti-windup e ganhos de tracking; (5) ausência de operações transcendentes no caminho periódico de intervalo fixo; (6) ausência de processamento ressonante no modo exclusivamente PID. | Revisão de código, testes de regressão e benchmarks comparativos nas Fases 3–10. |

---

## 7. Requisitos de API, Diagnósticos e Integração

| ID | Prioridade | Descrição | Critério de Verificação |
|---|---|---|---|
| REQ-API-01 | OBR | API com prefixo `pidr_`, códigos de erro próprios (`pidr_err_t`), estruturas públicas permitindo alocação estática conveniente (sem ponteiros opacos que obriguem `malloc`). | Revisão de cabeçalho `include/embedded_pidr.h` e exemplos. |
| REQ-API-02 | OBR | Diagnósticos completos (erro, P, I, D, R total, R individuais em buffer fornecido pela aplicação, saída não saturada, saturada, erro de saturação, correção AW, tracking, estado lógico) sem custo excessivo quando não solicitados. | Testes unitários de `pidr_get_diagnostics()`. |
| REQ-INT-01 | OBR | Build CMake convencional (biblioteca estática, compartilhada, `add_subdirectory`, `FetchContent`, target `embedded_pidr::embedded_pidr`, CTest). | Build e CTest no host (Linux/macOS/Windows). |
| REQ-INT-02 | OBR | Integração nativa ESP-IDF (`idf_component_register`, `idf_component.yml`, `Kconfig`, `esp_idf/linker.lf`, `CONFIG_EMBEDDED_PIDR_IN_IRAM` desabilitado por padrão) com verificação de ELF/MAP. | Build ESP-IDF + inspeção ELF/MAP (quando toolchain disponível). |
| REQ-INT-03 | OBR | Integração nativa Zephyr RTOS (`zephyr/module.yml`, `zephyr/CMakeLists.txt`, `zephyr/Kconfig`, `zephyr_code_relocate()`, seleção automática/manual de região com erro claro se indisponível, relocação desabilitada por padrão) com suporte prioritário a STM32G474 (CCM SRAM) e STM32H7 (ITCM/DTCM). | Build Zephyr + inspeção ELF/MAP (quando toolchain/SDK disponível). |
| REQ-DOC-01 | OBR | Documentação completa em inglês (`README.md`) e português brasileiro (`README.pt-br.md`), 19 exemplos completos, guia de migração, licenças/atribuições preservadas e workflows de GitHub Actions. | Revisão de entregáveis na Fase 11. |
