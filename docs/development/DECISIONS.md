# Registro de Decisões Arquiteturais (ADRs) — `embedded_pidr`

Este arquivo mantém um histórico cumulativo e imutável das decisões arquiteturais relevantes. Nunca sobrescrever decisões antigas; caso uma decisão seja alterada no futuro, criar um novo `ADR-NNN` que substitua formalmente o anterior.

---

## ADR-001: Representação Numérica Incremental SOGI-Tustin, `fmaf()` e Compensação de Fase

- **Data**: 2026-12-04
- **Status**: **Substituída por ADR-006** (após verificação da branch `main` atualizada de `esp_pr` em `9203077344b0701a07ee18d96d42019bb94763fe`)
- **Contexto**: A especificação (`instructions.md`, Seção 8) enfatiza a preservação da representação incremental SOGI-Tustin, uso de `fmaf()` e suporte a compensação de fase (`cp`, `cq`, `track_p`, `track_q`). Contudo, na Sessão 1 foi inspecionada uma cópia local desatualizada de `esp_pr` (`107f4ce`) que ainda utilizava a matriz 2×2 direta (`qq, qp, pq, pp, qe, pe`), sem compensação de fase e sem `fmaf()` explícito.
- **Problema**: Escolher entre (A) replicar a matriz direta do `esp_pr` (`107f4ce`) para equivalência bit-a-bit ou (B) adotar a formulação incremental SOGI-Tustin matematicamente equivalente com `fmaf()` e compensação de fase opcional.
- **Alternativas Consideradas**:
  1. *Matriz direta (`qq, qp, pq, pp`) idêntica ao `esp_pr`*: mantém equivalência bit-a-bit com `esp_pr`, mas sofre severa perda de mantissa em `float` quando $f_i \ll f_s$ (ex.: 60 Hz ou 1 Hz a 100 kHz, onde $1 - 2r^2/d \approx 1$), causando rejeição de polos pelo critério de Jury e erro de regime permanente.
  2. *Formulação incremental SOGI-Tustin ($\Delta q_q = -2r^2/d$, $\Delta p_p = -2(v+r^2)/d$, $q_p = 2r/d$, $p_q = -2r/d$, $q_e$, $p_e$) com `fmaf()` e fase opcional*: matematicamente idêntica à do `esp_pr` em precisão infinita, porém preserva os 24 bits de mantissa dos incrementos pequenos em `float`, suporta teste de Jury diretamente em forma incremental e viabiliza compensação de fase com caminho rápido sem fase.
- **Decisão Adotada (Proposta)**: Adotar a **Alternativa 2** (representação incremental SOGI-Tustin em `float` preparada em `double`, com `fmaf()` e compensação de fase opcional $\phi_j$).
- **Justificativa**: Atende integralmente à Seção 8 da especificação e resolve a principal limitação numérica do `esp_pr` em altas taxas de amostragem (20–100 kHz), mantendo equivalência matemática verificável contra referência `double` e dentro de tolerância apertada contra `esp_pr` nos casos onde `esp_pr` é numericamente estável.
- **Consequências**: Em precisão simples, as saídas de `embedded_pidr` serão **mais precisas** que as de `esp_pr` (`107f4ce`), portanto não serão bit-a-bit idênticas ao `esp_pr`. Os testes de regressão usarão tolerâncias fundamentadas contra `esp_pr` e validação rigorosa contra a referência `double`.
- **Limitações**: Ainda sujeita à resolução finita dos estados `q` e `p` em `float` (24 bits) em razões extremas $f_s / f_i$.
- **Condições para Revisão**: Caso o responsável prefira compatibilidade bit-a-bit estrita com `esp_pr` (`107f4ce`) em detrimento da representação incremental.

---

## ADR-002: Formulação de Anti-Windup Centralizado (Modo Fixo vs Modo Variável)

- **Data**: 2026-12-04
- **Status**: **Aprovada** (2026-12-04 — com detalhamento para modo variável e opção legada Euler)
- **Contexto**: Nos repositórios originais há divergência entre `esp_pid` e `esp_pr`/`esp_anti_windup`:
  - `esp_pid` (`6f0e509`) usa aproximação linear Euler `(u_real - v_cand) * dt_s / T_t` e recompõe `unsaturated_output` e `output` na mesma amostra após corrigir o integrador.
  - `esp_pr` (`107f4ce`) e `esp_anti_windup` (`e972cff`) usam $\alpha_{aw} = -\operatorname{expm1}(-T_s / T_t)$ pré-calculado e aplicam a correção como subpasso pós-amostra (sem alterar o `applied` já saturado da amostra corrente).
- **Problema**: Unificar o mecanismo de anti-windup para PID, PR e PIDR preservando coerência matemática, estabilidade para $T_t$ pequeno e clareza na regressão contra `esp_pid`.
- **Alternativas Consideradas**:
  1. *Modo fixo*: $\alpha_{aw} = -\operatorname{expm1}(-T_s/T_t)$ pré-calculado em `double`, aplicado pós-amostra; *Modo variável (`pidr_update_variable_dt`)*: usar $\alpha_{aw} = -\operatorname{expm1f}(-dt_s/T_t)$ pós-amostra (consistência matemática unificada).
  2. *Modo fixo*: $-\operatorname{expm1}(-T_s/T_t)$ pós-amostra; *Modo variável*: usar Euler `dt_s / T_t` com clamp em `[0, 1]` para evitar chamada a `expm1f()` por amostra no caminho variável e ficar mais próximo do `esp_pid`.
- **Decisão Adotada (Aprovada)**: No modo de intervalo fixo, adotar obrigatoriamente $\alpha_{aw} = \text{(float)}(-\operatorname{expm1}(-T_s/T_t))$ pré-calculado em `double` com correção pós-amostra como comportamento padrão da arquitetura unificada (sem recalcular exponenciais na execução periódica). No modo de intervalo variável (somente PID sem ressonadores), utilizar a estratégia exponencial $-\operatorname{expm1f}(-dt_s/T_t)$ como padrão, avaliando seu custo computacional, e preservar opcionalmente a estratégia Euler linear (`dt_s / T_t`) para configurações exclusivamente PID que exijam compatibilidade legada ou menor custo computacional. Não utilizar aproximações da exponencial sem fundamentação matemática e testes de precisão. Nos testes de regressão, distinguir explicitamente: (1) equivalência P/I/D; (2) equivalência na ausência de saturação; (3) equivalência no modo legado (se habilitado); e (4) diferenças esperadas decorrentes da estratégia exponencial pós-amostra.
- **Justificativa**: $-\operatorname{expm1}(-dt/T_t)$ é estritamente limitado a $[0, 1)$ mesmo se $T_t \ll dt_s$, evitando sobrecorreção/oscilação do integrador que ocorre no Euler linear quando $dt_s > T_t$.
- **Consequências**: Na regressão contra `esp_pid` com anti-windup ativo, a diferença esperada é da ordem de $\frac{1}{2}(T_s/T_t)^2$ (desprezível quando $T_t \gg T_s$, explícita quando $T_t \approx T_s$). No modo variável há uma chamada a `expm1f()` apenas quando saturado (`delta != 0`) e com anti-windup ativo.
- **Limitações**: Não reproduz bit-a-bit o comportamento do `esp_pid` quando $T_t \le dt_s$.
- **Condições para Revisão**: Se o responsável exigir custo zero de `expm1f` no modo variável (optando pela Alternativa 2) ou reprodução exata da fórmula Euler do `esp_pid`.

---

## ADR-003: Semântica da API de Tracking Externo (`pidr_apply_tracking`)

- **Data**: 2026-12-04
- **Status**: **Aprovada** (2026-12-04)
- **Contexto**: Em `esp_pid`/`esp_pr` v0.2, o modo externo desabilita o anti-windup interno e exige exatamente uma chamada a `apply_tracking(ctrl, weighted_increment)` após cada `update_result()`, bloqueando o próximo update caso não seja chamada. Já `instructions.md` (Seção 14) especifica `pidr_apply_tracking(&controller, actual_output)`, onde o anti-windup interno trata $u_{sat} - v$ e o tracking externo trata o residual adicional $\Delta u_{ext} = u_{actual} - u_{sat}$, evitando correção duplicada.
- **Problema**: Definir o contrato de `pidr_apply_tracking()` para ser simples, seguro contra correção duplicada e compatível com atuadores que aplicam limitações adicionais (slew rate, quantização, saturação física ou compartilhamento).
- **Alternativas Consideradas**:
  1. *Semântica da Seção 14 (opcional após `update`)*: `pidr_update()` executa anti-windup interno sobre $u_{sat} - v$ e registra o passo como elegível para tracking externo (uma única vez). `pidr_apply_tracking(&ctrl, actual_output)` é opcional; se chamada, calcula $\Delta u_{ext} = u_{actual} - u_{sat}$, aplica $\alpha_{aw} \cdot \Delta u_{ext}$ distribuído pelos pesos normalizados, marca o passo como já rastreado e rejeita segunda chamada no mesmo passo com `PIDR_ERR_INVALID_STATE`. Se o usuário não chamar `pidr_apply_tracking()`, o próximo `pidr_update()` funciona normalmente.
  2. *Modo explícito de incremento bruto (estilo v0.2)*: exigir modo separado `EXTERNAL` e passar incremento já multiplicado por $\alpha$ e peso.
- **Decisão Adotada (Aprovada)**: Adotar a **Alternativa 1** (`pidr_apply_tracking(&controller, actual_output)` opcional) com os seguintes requisitos obrigatórios:
  - Calcula internamente o residual adicional $\Delta u_{ext} = u_{actual} - u_{sat}$, evitando duplicação da correção de anti-windup interno;
  - A ausência de chamada de tracking não impede a próxima atualização;
  - Chamadas repetidas para a mesma amostra são rejeitadas (`PIDR_ERR_INVALID_STATE`) sem reaplicar a correção;
  - Chamadas inválidas (argumento não finito, overflow, estado inválido) não modificam nenhum estado;
  - O coeficiente de tracking aplicado corresponde ao período da amostra efetivamente processada (inclusive no modo variável);
  - Definir explicitamente o comportamento para chamadas atrasadas ou fora de ordem (avaliando identificador de amostra/sequência na Fase 2) preservando a simplicidade da API para aplicações que não utilizam tracking externo.
- **Justificativa**: Como `embedded_pidr` já unifica PID e PR internamente, o caso de uso principal de tracking externo passa a ser feedback de saída efetiva do atuador (slew rate, limites dinâmicos, modo manual/bumpless), tornando a Alternativa 1 muito mais ergonômica e exatamente aderente à Seção 14.
- **Consequências**: Se o anti-windup estiver desabilitado ($T_t = 0$), `pidr_apply_tracking` com $\Delta u_{ext} \neq 0$ precisa de comportamento definido (ex.: aceitar no-op ou retornar erro se não houver tempo de tracking; definiremos explicitamente na Fase 2).
- **Limitações**: Para coordenar múltiplos `embedded_pidr` independentes em um mesmo atuador, o usuário pode desabilitar a saturação interna (ou usar limites amplos) e passar a saída efetiva via `pidr_apply_tracking`.
- **Condições para Revisão**: Caso o responsável deseje também uma função adicional `pidr_apply_tracking_increment()` para compatibilidade direta com coordenadores externos estilo `esp_anti_windup`.

---

## ADR-004: Política Transacional em Falhas (Preservação de Estado sem Reset Automático)

- **Data**: 2026-12-04
- **Status**: **Aprovada** (2026-12-04)
- **Contexto**: `esp_pid` e `esp_pr` preservam o estado anterior intacto em caso de erro; `esp_anti_windup` faz reset total de todos os participantes por não ter acesso atômico aos estados internos deles.
- **Problema**: Definir o comportamento de `embedded_pidr` diante de argumentos inválidos ou overflow numérico (`NaN`/`Inf`).
- **Alternativas Consideradas**: (1) Reset automático total (estilo `esp_anti_windup`); (2) Commit transacional via workspace preservando todo o estado anterior intacto (estilo `esp_pid`/`esp_pr` e Seção 15).
- **Decisão Adotada**: Adotar **commit transacional completo via workspace** (Alternativa 2). Em qualquer erro durante `prepare`, `update`, `update_variable_dt` ou `apply_tracking`, nenhum estado persistente nem `*output` é alterado. A política de reset ou comando seguro pertence à aplicação.
- **Justificativa**: Exigência explícita da Seção 15 (`REQ-MEM-06`) e viabilizada pela arquitetura unificada com workspace.
- **Consequências**: Requer buffers de estados candidatos no `pidr_workspace_t` quando $N > 0$ (para $N = 0$, apenas variáveis locais escalares na pilha, sem workspace ressonante).
- **Limitações**: Atomicidade lógica contra erros não substitui sincronização concorrente entre tarefas/ISRs.
- **Condições para Revisão**: Nenhuma prevista.

---

## ADR-005: Licença e Atribuição dos Projetos de Referência

- **Data**: 2026-12-04
- **Status**: **Aprovada** (2026-12-04 — incorporação do `esp_pid` autorizada pelo proprietário sob licença MIT)
- **Contexto**: `esp_pr` e `esp_anti_windup` utilizam licença MIT (`Copyright (c) 2026 Smart Sensing`). `esp_pid` não possui arquivo `LICENSE` em seu repositório local, porém sua incorporação ao `embedded_pidr` sob licença MIT foi explicitamente autorizada pelo responsável, respeitados eventuais direitos de terceiros.
- **Problema**: Definir a licença do `embedded_pidr` preservando atribuições.
- **Alternativas Consideradas**: Licença MIT com atribuição explícita aos três projetos de referência (`smartsensingme/esp_pid`, `esp_pr`, `esp_anti_windup`).
- **Decisão Adotada (Proposta)**: Adotar a licença **MIT** para o `embedded_pidr`, preservando os avisos de copyright e atribuição aos três repositórios originais.
- **Justificativa**: Compatível com `esp_pr` e `esp_anti_windup` e amplamente adequada a componentes embarcados C99 / ESP-IDF / Zephyr.
- **Consequências**: O arquivo `LICENSE` será criado na fase apropriada com a devida atribuição.
- **Limitações**: Caso `esp_pid` venha a adotar licença diferente da MIT no futuro, revisar compatibilidade.
- **Condições para Revisão**: Indicação contrária do responsável pelo projeto.

---

## ADR-006: Preservação Direta da Realização Incremental SOGI-Tustin do `esp_pr` (`9203077`)

- **Data**: 2026-12-04
- **Status**: **Aprovada** (substitui `ADR-001`)
- **Contexto**: A verificação da branch `main` remota no GitHub revelou que o `esp_pr` atualizado (commit `9203077344b0701a07ee18d96d42019bb94763fe`, referenciado também pelo `esp_anti_windup` commit `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8`) já implementa integralmente a realização incremental SOGI-Tustin com os coeficientes `(k1, k2, ke, g, cp, cq, track_p, track_q)`, `fmaf()`, compensação de fase opcional (`cp = cos(phi)`, `cq = -sin(phi)`), caminhos especializados com e sem fase, fast-path quando `correction == 0.0f` e verificação estrita de Jury diretamente sobre `(k1, k2, g)` em `double` após quantização para `float`.
- **Problema**: Definir o contrato de migração do núcleo ressonante do `esp_pr` atualizado para o `embedded_pidr`.
- **Alternativas Consideradas**:
  1. Redesenhar uma formulação incremental própria (proposto originalmente no `ADR-001` antes de identificar o commit `9203077`).
  2. Preservar diretamente a implementação numérica atual de `esp_pr` (`9203077`), mantendo suas equações, estrutura de coeficientes, ordem das operações `fmaf()`, escalonamento de estados, validação de Jury e otimizações de caminho crítico, eliminando apenas o limite global fixo de 16 ressonadores e dependências de framework.
- **Decisão Adotada**: Adotar a **Alternativa 2** — preservar diretamente a implementação numérica de `esp_pr` (`9203077`) como referência obrigatória do núcleo ressonante do `embedded_pidr`.
- **Justificativa**: Não há razão técnica para reinventar um algoritmo já implementado, otimizado e testado. A preservação direta garante paridade numérica rigorosa nos testes de regressão contra `esp_pr` (`9203077`), preserva o menor número de operações em ponto flutuante (`q_new = fmaf(g, p_new + p_prev, q_prev)`) e evita divergências sutis de arredondamento.
- **Consequências**:
  - Os testes de regressão PR do `embedded_pidr` terão como referência obrigatória `esp_pr` (`9203077`), buscando equivalência numérica estreita (e até bit-a-bit quando compilado com as mesmas flags/FMA no modo PR equivalente).
  - O commit anterior `107f4ce` (matriz direta) permanece registrado apenas como referência histórica opcional para demonstrar as vantagens numéricas da versão incremental.
  - Qualquer alteração futura na ordem das operações matemáticas do núcleo ressonante exigirá justificativa formal, testes de precisão/regressão, benchmark e novo ADR.
- **Limitações**: Continua sujeito à resolução finita de 24 bits dos estados `(p, q)` em `float` para razões extremas $f_s / f_i$.
- **Condições para Revisão**: Somente se testes numéricos ou benchmarks em alvo demonstrarem necessidade formal de revisão com justificativa matemática e aprovação explícita.

---

## ADR-007: Preparação em Dois Passos com Zero Bytes de Workspace de Preparação

- **Data**: 2026-12-04
- **Status**: **Aprovada / Implementada (Fase 2)**
- **Contexto**: A especificação exige garantia transacional em `pidr_prepare()` (em caso de erro, `*model` e o buffer `coeffs[]` não podem ser parcialmente alterados), proibindo alocação dinâmica, VLAs e limites globais fixos.
- **Problema**: Como garantir atomicidade de `coeffs[]` sem obrigar a aplicação a alocar um segundo buffer permanente de coeficientes apenas para preparação?
- **Alternativas Consideradas**:
  1. Exigir um `pidr_prepare_workspace_t` com um buffer extra `scratch_coeffs[N]` (custo de $+32N$ bytes na pilha ou RAM da aplicação).
  2. **Preparação em dois passos (two-pass)**: Passo 1 valida integralmente toda a configuração escalar e todos os $N$ ressonadores (incluindo Nyquist, representabilidade e estabilidade de Jury pós-quantização na Fase 4) sem escrever nenhum byte em `*model` nem em `coeffs[]`; somente se todos os $N$ ramos passarem, o Passo 2 grava os coeficientes e comita `*model`.
- **Decisão Adotada**: Adotar a **Alternativa 2** (preparação em dois passos, **0 bytes** de workspace de preparação).
- **Justificativa**: Elimina completamente a necessidade de workspace de preparação, simplifica a API para o usuário e garante atomicidade 100% em falhas sem VLAs, `malloc` ou limite global. O custo extra de CPU ocorre exclusivamente na inicialização (fora do caminho crítico de tempo real).
- **Consequências**: `pidr_prepare()` executa dois laços lineares $O(N)$ em contexto de inicialização (Flash). O mesmo padrão é aplicado a `pidr_make_harmonics()`.
- **Limitações**: Nenhum impacto no caminho periódico.

---

## ADR-008: API Dual de Tracking Externo (Simples + Verificada por `sample_id`)

- **Data**: 2026-12-04
- **Status**: **Aprovada / Implementada na API (Fase 2; lógica RT na Fase 6)**
- **Contexto**: Conforme `ADR-003` e revisão da Fase 2 (Seção 12), uma função que recebe apenas `(&controller, actual_output)` impede chamadas duplicadas na mesma amostra, mas não consegue distinguir um valor atrasado proveniente de uma amostra anterior caso o usuário já tenha chamado `pidr_update()` novamente.
- **Problema**: Manter a API simples para casos comuns e, simultaneamente, permitir detecção rigorosa de chamadas atrasadas ou fora de ordem.
- **Decisão Adotada**: Disponibilizar:
  1. `pidr_apply_tracking(&controller, actual_output)`: aplica o residual $\Delta u_{ext} = u_{actual} - u_{sat}$ exclusivamente à última amostra válida (antes do próximo `update`), rejeitando segunda chamada com `PIDR_ERR_INVALID_STATE`.
  2. `pidr_get_sample_id(&controller)` + `pidr_apply_tracking_for_sample(&controller, sample_id, actual_output)`: verifica `sample_id == controller->sample_id`, rejeitando chamadas atrasadas ou fora de ordem com `PIDR_ERR_INVALID_STATE` sem mutar o estado.
- **Justificativa**: Custo no caminho crítico reduzido a um único incremento inteiro (`++controller->sample_id`, pulando 0 em wrap-around se necessário), sem penalizar quem não utiliza tracking externo.
- **Consequências**: Aplicações simples chamam apenas `pidr_apply_tracking()`; aplicações assíncronas ou com pipeline de atuador podem validar a amostra exata com `pidr_apply_tracking_for_sample()`.

---

## ADR-009: Contrato Portátil C99 para Validação de Aliasing e Sobreposição de Buffers

- **Data**: 2026-12-04
- **Status**: **Aprovada / Implementada (Fase 2)**
- **Contexto**: Em ISO C99 (§6.5.8), comparações relacionais (`<`, `<=`, `>`, `>=`) entre ponteiros para objetos independentes constituem **comportamento indefinido (UB)**, enquanto igualdade (`==`, `!=`) entre `const void *` é totalmente bem-definida.
- **Problema**: Validar restrições de sobreposição de buffers sem introduzir UB nem dependências de arquitetura (`uintptr_t` não garante linearidade de endereçamento em C99 estrito).
- **Decisão Adotada**:
  - Validar portavelmente em tempo de execução: ponteiros nulos, overflow de `count * sizeof(T)` em `size_t`, capacidades insuficientes e **aliasing exato de ponteiros-base** via `==` (`states == candidate_states`, `diag == candidate_outputs`, `coeffs == states`, etc.).
  - Documentar explicitamente como **pré-condição contratual da aplicação** que buffers distintos fornecidos pela aplicação não possuam sobreposição parcial de regiões de memória (condição adicionalmente verificada por AddressSanitizer nos testes).
- **Justificativa**: 100% conforme ISO C99 estrito e livre de UB sob UBSan/ASan.

---

## ADR-010: Diagnósticos Individuais Opcionais e Especialização por Enumeração Estática

- **Data**: 2026-12-04
- **Status**: **Aprovada / Implementada (Fase 2)**
- **Contexto**: Em microcontroladores com RAM restrita (ex.: DTCM/CCM), manter `float diag_resonator_outputs[N]` e `float candidate_outputs[N]` permanentemente custa $8N$ bytes extras mesmo quando a aplicação só precisa dos diagnósticos escalares.
- **Decisão Adotada**:
  1. Tornar `diag_resonator_outputs` (em `pidr_instance_storage_t`) e `candidate_outputs` (em `pidr_workspace_t`) **opcionais** mesmo quando $N > 0$: passar `NULL` economiza $4N$ bytes por instância e $4N$ bytes no workspace. Os diagnósticos escalares (`pidr_diagnostics_t`, 48 B) permanecem sempre consistentes e disponíveis (incluindo os campos necessários ao tracking externo).
  2. Selecionar uma enumeração `pidr_exec_path_t` (`NONE`, `P`, `PI`, `PID`, `PR_NO_PHASE`, `PR_PHASE`, `PIDR_NO_PHASE`, `PIDR_PHASE`) uma única vez em `pidr_prepare()`, usando `switch` direto sobre funções `static inline` / unidades de compilação dedicadas (sem ponteiros de função indiretos no caminho crítico e sem duplicação de algoritmos).
- **Justificativa**: Reduz consumo de RAM sem sacrificar consistência de snapshots e oferece despacho previsível e amigável ao inlining do compilador.

---

## ADR-011: Contrato Explícito de Modo de Pesos de Anti-Windup (`AUTO` vs `EXPLICIT`)

- **Data**: 2026-12-04
- **Status**: **Aprovada / Definida na API (implementação matemática de distribuição na Fase 6)**
- **Contexto**: Em C99, campos omitidos em inicializadores designados (`pidr_config_t cfg = { .kp = 1.0f, .ki = 5.0f, ... };`) são zerados implicitamente. Sem um seletor explícito, não é possível distinguir entre um peso omitido (`0.0f` por omissão) e um ramo deliberadamente excluído do anti-windup (`0.0f` intencional).
- **Decisão Adotada**: Manter o enum `pidr_aw_weight_mode_t` em `pidr_config_t`:
  - `PIDR_AW_WEIGHTS_AUTO = 0` (padrão por zero-inicialização): atribui pesos automáticos documentados entre ações dinâmicas habilitadas (PID puro: $w_I = 1$; PR puro: $w_j = K_{r,j}/\sum K_r$ compatível com `esp_pr`; PIDR: política padrão a ser formalizada e validada na Fase 6).
  - `PIDR_AW_WEIGHTS_EXPLICIT`: utiliza exatamente `aw_weight_i` e `resonators[j].aw_weight` fornecidos pela aplicação, normalizados na preparação; peso `0.0f` exclui explicitamente o ramo da correção e todos os pesos `0.0f` desabilitam correção mantendo a saturação global.
- **Justificativa**: Garante ergonomia sem armadilhas de zero-inicialização em C99, preservando controle total para aplicações avançadas.
- **Limitações**: A política matemática definitiva de distribuição automática para PIDR (I + R simultâneos) será validada experimentalmente em malha fechada na Fase 6.

---

## ADR-012: Política Automática Hierárquica ($\beta = 0{,}5$) e Política Explícita de Pesos de Anti-Windup

- **Data**: 2026-12-04
- **Status**: **Aprovada e Implementada (Fase 6B)**
- **Contexto**: Em controladores PIDR com $N$ ressonadores, a política uniforme $w_I = w_{R,j} = 1/(N+1)$ dilui o peso do integrador conforme $N$ cresce (nas simulações da Fase 6A com $N=7$, ISE degradou 5,1× e $\max|I|$ cresceu 3,7×).
- **Decisão Adotada**:
  - `PIDR_AW_WEIGHTS_AUTO = 0`: distribuição **hierárquica** entre grupo integral e grupo ressonante:
    - Somente I ($K_i \neq 0$, sem ressonadores ativos): $w_I = 1$.
    - Somente R ($K_i = 0$, $\sum K_r > 0$): $w_{R,j} = K_{r,j} / \sum K_r$ (idêntico a `esp_pr` `9203077`).
    - I + R ativos: $w_I = \beta = 0{,}5$ e $w_{R,j} = (1 - \beta) K_{r,j} / \sum K_r$ (invariante a $N$ e equivalente à composição original `esp_pid + esp_pr + esp_anti_windup` 1:1).
  - `PIDR_AW_WEIGHTS_EXPLICIT`: normaliza conjuntamente os pesos fornecidos entre ações elegíveis com escala invariante em `double`; peso `0.0f` exclui explicitamente o ramo; todos `0.0f` desabilitam correção sem fallback silencioso para `AUTO`.
- **Justificativa**: Simulações da Fase 6A (`sim_phase6a_aw_policies.c`) e regressão da Fase 6B (`test_phase6b_aw_regression.c`) comprovaram invariância de desempenho e paridade com a composição original.

---

## ADR-013: Elegibilidade de Ramos e Exclusão de Ações com Ganho Zero

- **Data**: 2026-12-04
- **Status**: **Aprovada e Implementada (Fase 6B)**
- **Decisão Adotada**: Apenas integrador com $K_i \neq 0$ e ressonadores com $K_{r,j} > 0$ são elegíveis para anti-windup (ramos com $K_{r,j} = 0$ recebem `track_p = track_q = 0`, conforme `esp_pr` `9203077`, evitando excitação espúria de ramos desabilitados). Em modo `PIDR_AW_WEIGHTS_EXPLICIT`, atribuir peso $> 0$ a ação inativa ($K_i = 0$ ou $K_{r,j} = 0$) retorna `PIDR_ERR_INVALID_ARG` (conforme `esp_anti_windup` `ba7b730`).

---

## ADR-014: Escopo Completo do Modo Legado `PIDR_AW_EULER_LEGACY` (PID Puro)

- **Data**: 2026-12-04
- **Status**: **Aprovada e Implementada (Fase 6B)**
- **Contexto**: Conforme `ADR-002`, o modo padrão é exponencial pós-amostra, porém `esp_pid` (`6f0e509`) usa coeficiente linear $dt_s / T_t$ **e** recomposição de `unsaturated_output`/`output` na mesma amostra.
- **Decisão Adotada**: Quando explicitamente selecionado `PIDR_AW_EULER_LEGACY` (permitido apenas para `N == 0`; retorna `PIDR_ERR_UNSUPPORTED` se `N > 0`), preservar **ambas** as características do `esp_pid` (coeficiente $dt_s / T_t$ não clampado + recomposição na mesma amostra), isolado estritamente em `finish_pid_only_step()` com zero impacto nos caminhos PR e PIDR.

---

## ADR-015: Contrato de Casos de Borda e Retry do Tracking Externo

- **Data**: 2026-12-04
- **Status**: **Aprovada e Implementada (Fase 6C)**
- **Decisão Adotada**: Em `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()`:
  1. `actual_output` fora de `[output_min, output_max]` **não** é saturado automaticamente;
  2. Falhas (`NaN`/`Inf`, overflow, `sample_id` incorreto, workspace inválido) preservam integralmente o estado da última atualização (incluindo AW interno já aplicado) e permitem **retry** com valor válido (proteção contra duplicação considera apenas chamadas concluídas com sucesso);
  3. Quando $T_t = 0$, `last_dt_valid == false`, residual zero ou correção arredondada para zero (`correction == 0.0f`), a chamada válida é aceita como no-op seguro que consome a oportunidade de tracking da amostra (`tracking_applied = true`, `PIDR_OK`, zero mutação de estados).

---

## ADR-016: Convenção de Diagnósticos Pré-Anti-Windup

- **Data**: 2026-12-04
- **Status**: **Aprovada e Implementada (Fases 6B–6C)**
- **Decisão Adotada**: Preservar em `pidr_diagnostics_t` (`proportional`, `integral`, `derivative`, `resonant_total`) e em `diag_resonator_outputs[]` as contribuições **anteriores** ao subpasso de anti-windup (alinhado ao `esp_pr` `9203077`), garantindo que a soma das contribuições diagnosticadas corresponda sempre a `unsaturated_output` ($v[k]$). Os estados corrigidos permanecem acessíveis em `controller->integral_state` e `controller->states[]`, sem aumento de `sizeof()`.

---

## ADR-017: Proibição de Tracking Externo no Modo Legado `PIDR_AW_EULER_LEGACY`

- **Data**: 2026-12-04
- **Status**: **Aprovada e Implementada (Fase 6C)**
- **Contexto**: Em `PIDR_AW_EULER_LEGACY` (`ADR-014`), o anti-windup interno aplica correção linear $\Delta t / T_t$ e **recompõe a saída na mesma amostra**, podendo trazer `output` para dentro dos limites quando $\Delta t / T_t > 1$. Consequentemente, o residual $\Delta u_{ext} = u_{actual} - u_{sat}$ perde a propriedade de decomposição ortogonal sobre $u_{sat}$ definida em `ADR-002`, gerando risco de dupla correção ou sobrecorreção se `pidr_apply_tracking*()` for combinado com o modo legado.
- **Decisão Adotada**: Em `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()`, retornar `PIDR_ERR_UNSUPPORTED` quando `model->anti_windup_mode == PIDR_AW_EULER_LEGACY`, preservando integralmente estados, diagnósticos, `sample_id` e flags de tracking. Aplicações que exigem tracking externo devem utilizar o modo padrão `PIDR_AW_EXPONENTIAL`.
- **Justificativa**: Elimina ambiguidade matemática e qualquer possibilidade de dupla correção no modo legado, mantendo o contrato de residual exato restrito ao modo exponencial pós-amostra.

---

## ADR-018: Integração Nativa ESP-IDF Externa ao Núcleo, Versão Mínima `>=5.0` e Relocação Seletiva `noflash`

- **Data**: 2026-12-04
- **Status**: **Implementada e Validada em Compilação/ELF/MAP (Fase 8)**
- **Contexto**: O núcleo C99 (`include/`, `src/`) não pode conter atributos (`IRAM_ATTR`, `DRAM_ATTR`), headers nem condicionais do ESP-IDF. Durante a auditoria do ELF da Fase 8 no ESP-IDF v6.0, observou-se ainda que `pidr_get_sample_id()` reside em `src/pidr_lifecycle.c` (unidade de Flash), mas pode ser chamada na malha de tempo real junto a `pidr_apply_tracking_for_sample()`.
- **Decisão Adotada**:
  1. Utilizar `CMakeLists.txt` dual (`if(ESP_PLATFORM) ... idf_component_register(... LDFRAGMENTS "esp_idf/linker.lf")`), `Kconfig` com `CONFIG_EMBEDDED_PIDR_IN_IRAM` desabilitado por padrão (`default n`), e `idf_component.yml` com restrição `idf: ">=5.0"` (baseada nas APIs efetivamente usadas; testado empiricamente em ESP-IDF v6.0 e compatível por análise com v5.x).
  2. Relocar seletivamente em `esp_idf/linker.lf` via esquema `noflash` (`text -> iram0_text`, `rodata -> dram0_data`) apenas `pidr_update`, `pidr_pid_core`, `pidr_resonator_core`, `pidr_anti_windup` e a função isolada `pidr_lifecycle: pidr_get_sample_id`, mantendo preparação, ciclo de vida e diagnósticos em Flash.
  3. Rejeitar com `FATAL_ERROR` em `CMakeLists.txt` (sem fallback silencioso para Flash) caso `CONFIG_EMBEDDED_PIDR_IN_IRAM=y` seja solicitado em alvo sem suporte (ex.: `IDF_TARGET=linux`) ou com `linker.lf` ausente.
  4. Distinguir explicitamente Objetivo A (desempenho em IRAM) de Objetivo B (execução segura sem cache): o modo fixo exponencial em ESP32/ESP32-S3/ESP32-P4 atende ambos no plano de código/constantes (requerendo dados da aplicação em DRAM interna, nunca PSRAM), enquanto modo variável (`expm1f` em Flash), Euler legado no ESP32 (`__divsf3` em Flash) e alvos sem FPU como ESP32-C3/C6 (`fmaf` da `libm` em Flash) não são cache-off safe sem relocação adicional de bibliotecas pela aplicação.
- **Justificativa**: Preserva 100% da portabilidade ISO C99 do núcleo, conserva IRAM, evita falha oculta de `pidr_get_sample_id()` em Flash sob cache-off e documenta com precisão o comportamento real observado no disassembly de cada arquitetura.

---

## ADR-019: Integração Nativa Zephyr RTOS Externa ao Núcleo, Seleção Estrita de Memória Executável e Segurança STM32G4/STM32H7

- **Data**: 2026-12-04
- **Status**: **Implementada e Validada em Compilação/ELF/MAP (Fase 9)**
- **Contexto**: O núcleo C99 (`include/`, `src/`) não pode conter `__ramfunc`, `#ifdef __ZEPHYR__`, headers Zephyr/CMSIS nem atributos de seção. Além disso, alvos ARM Cortex-M apresentam particularidades críticas de memória: (a) no STM32G474, a CCM SRAM executável (32 KiB em `0x10000000`) possui alias físico em `0x20018000..0x2001FFFF` incluído nos 128 KiB padrão de `sram0` no Zephyr; (b) no STM32H743, `soc_m7.c` só inicializa o ECC de 64 bits da ITCM quando `chosen { zephyr,itcm = &itcm; }` está presente; (c) no STM32F4, CCM é somente dados (D-Bus) e não executável; (d) no Zephyr, `CONFIG_LTO` declara `depends on !CODE_DATA_RELOCATION`.
- **Decisão Adotada**:
  1. Fornecer integração nativa exclusivamente externa via `zephyr/module.yml`, `zephyr/Kconfig` e `zephyr/CMakeLists.txt` (compatibilidade confirmada em Zephyr `4.4.99` e avaliada por análise para `>= 3.7 LTS`), compilando exatamente os mesmos 7 arquivos C99 em `src/` sob `-std=c99 -Wall -Wextra -Wpedantic`.
  2. Manter `CONFIG_EMBEDDED_PIDR_RELOCATE=n` por padrão; quando habilitada (`select CODE_DATA_RELOCATION`), relocar seletivamente via `zephyr_code_relocate()` (com `NOKEEP` por padrão) apenas `pidr_update.c`, `pidr_pid_core.c`, `pidr_resonator_core.c`, `pidr_anti_windup.c` e isoladamente `pidr_get_sample_id()` via `FILTER ".*pidr_get_sample_id"` sobre `pidr_lifecycle.c`.
  3. Implementar seleção `AUTO` estrita (prioridade: 1º `arm,itcm`, 2º CCM SRAM executável em STM32G4/F3) e `MANUAL` validada, com `FATAL_ERROR` obrigatório (sem fallback silencioso para Flash ou SRAM convencional) para regiões inexistentes, não executáveis (`DTCM`, `FLASH`, CCM de STM32F4), sobreposição física `sram0` > 96 KiB + `ccm0@0x10000000` no STM32G4, ou ITCM sem `chosen { zephyr,itcm }` no STM32H7.
  4. Documentar explicitamente a presença de veneers (`__memcpy_veneer` para `N > 0` e `__expm1f_veneer` para modo variável) apontando para Flash, distinguindo aceleração de desempenho de independência absoluta da Flash, bem como a diferença real de ABI ARM (`sizeof(pidr_model_t) = 84 B` por short enums AAPCS vs `96 B` no ESP-IDF).
- **Justificativa**: Garante zero regressão na portabilidade C99 do núcleo, previne bugs graves de hardware (corrupção por aliasing de CCM no STM32G4 e falha de ECC na ITCM no STM32H7) ainda em tempo de configuração CMake, e torna a relocação 100% auditável por `scripts/verify_zephyr_elf.py`.

---

## ADR-020: Conclusão da Primeira Versão Pública Independente de Hardware Físico e Adiamento de Validação Física para a Fase 12

- **Data**: 2026-12-04
- **Status**: **Aprovada e Implementada (Fase 10B)**
- **Contexto**: Ao final da Fase 10A, o núcleo portátil C99 (`include/`, `src/`), as integrações CMake, ESP-IDF v6.0 e Zephyr 4.4.99, e toda a infraestrutura de benchmarks embarcados (`benchmarks/`) encontram-se implementados, compilados e auditados via testes no host (AppleClang 21.0.0 e GNU GCC 16.2.0, 24/24 CTest, ASan+UBSan, testes numéricos prolongados) e inspeção ELF/MAP. Entretanto, não há placas físicas conectadas para execução em hardware real neste ciclo.
- **Decisão Adotada**:
  1. Concluir a primeira versão pública do `embedded_pidr` **sem depender de execução em hardware físico**, reorganizando o roadmap em: **Fase 10A** (infraestrutura de benchmarks, concluída), **Fase 10B** (auditoria técnica final e preparação para lançamento), **Fase 11** (documentação pública, exemplos, licença e CI) e **Fase 12** (validação física, medições de ciclos em MCU e otimizações fundamentadas em medições — atividade futura fora do escopo da primeira versão).
  2. Manter **congelamento funcional** do núcleo C99 (`include/`, `src/`), proibindo otimizações especulativas sem evidência física (como substituição de `memcpy()` em `pidr_resonator_commit()`, exclusão condicional de ressonadores `REQ-PERF-03` ou ajustes de layout de structs).
  3. Distinguir explicitamente em toda a documentação técnica e pública: (1) testado em execução no host, (2) validado por compilação cruzada, (3) validado por auditoria ELF/MAP, (4) compatibilidade avaliada por análise técnica (ESP-IDF 5.x, Zephyr 3.7 LTS), e (5) validação física ainda não realizada. **Nunca** declarar validação física ou fabricar/estimar ciclos de MCU.
- **Justificativa**: Evita bloqueio indefinido do lançamento da primeira versão estável, preserva o rigor científico e a transparência sobre o alcance real das verificações executadas, e mantém pronta toda a infraestrutura de benchmarks da Fase 10A para execução imediata na Fase 12 assim que hardware estiver disponível.
