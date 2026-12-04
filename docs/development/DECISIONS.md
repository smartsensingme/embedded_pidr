# Registro de Decisões Arquiteturais (ADRs) — `embedded_pidr`

Este arquivo mantém um histórico cumulativo e imutável das decisões arquiteturais relevantes. Nunca sobrescrever decisões antigas; caso uma decisão seja alterada no futuro, criar um novo `ADR-NNN` que substitua formalmente o anterior.

---

## ADR-001: Representação Numérica Incremental SOGI-Tustin, `fmaf()` e Compensação de Fase

- **Data**: 2026-12-04
- **Status**: **Proposta — Aguardando aprovação do responsável**
- **Contexto**: A especificação (`instructions.md`, Seção 8) enfatiza a preservação da representação incremental SOGI-Tustin, uso de `fmaf()` e suporte a compensação de fase (`cp`, `cq`, `track_p`, `track_q`). Contudo, a inspeção direta do código-fonte de `esp_pr` (`107f4ce`) revelou que o componente original utiliza a matriz 2×2 direta (`qq, qp, pq, pp, qe, pe`), sem compensação de fase e sem `fmaf()` explícito.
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
- **Status**: **Proposta — Aguardando aprovação do responsável**
- **Contexto**: Nos repositórios originais há divergência entre `esp_pid` e `esp_pr`/`esp_anti_windup`:
  - `esp_pid` (`6f0e509`) usa aproximação linear Euler `(u_real - v_cand) * dt_s / T_t` e recompõe `unsaturated_output` e `output` na mesma amostra após corrigir o integrador.
  - `esp_pr` (`107f4ce`) e `esp_anti_windup` (`e972cff`) usam $\alpha_{aw} = -\operatorname{expm1}(-T_s / T_t)$ pré-calculado e aplicam a correção como subpasso pós-amostra (sem alterar o `applied` já saturado da amostra corrente).
- **Problema**: Unificar o mecanismo de anti-windup para PID, PR e PIDR preservando coerência matemática, estabilidade para $T_t$ pequeno e clareza na regressão contra `esp_pid`.
- **Alternativas Consideradas**:
  1. *Modo fixo*: $\alpha_{aw} = -\operatorname{expm1}(-T_s/T_t)$ pré-calculado em `double`, aplicado pós-amostra; *Modo variável (`pidr_update_variable_dt`)*: usar $\alpha_{aw} = -\operatorname{expm1f}(-dt_s/T_t)$ pós-amostra (consistência matemática unificada).
  2. *Modo fixo*: $-\operatorname{expm1}(-T_s/T_t)$ pós-amostra; *Modo variável*: usar Euler `dt_s / T_t` com clamp em `[0, 1]` para evitar chamada a `expm1f()` por amostra no caminho variável e ficar mais próximo do `esp_pid`.
- **Decisão Adotada (Proposta)**: No modo de intervalo fixo, adotar obrigatoriamente $\alpha_{aw} = (float)(-\operatorname{expm1}(-T_s/T_t))$ pré-calculado em `double` com correção pós-amostra (conforme Seção 13.2 e `esp_pr`/`esp_anti_windup`). No modo de intervalo variável (somente PID sem ressonadores), adotar $-\operatorname{expm1f}(-dt_s/T_t)$ (Alternativa 1) para manter semântica idêntica entre modo fixo e variável, documentando nos testes de regressão a diferença $O((T_s/T_t)^2)$ em relação à fórmula Euler do `esp_pid`.
- **Justificativa**: $-\operatorname{expm1}(-dt/T_t)$ é estritamente limitado a $[0, 1)$ mesmo se $T_t \ll dt_s$, evitando sobrecorreção/oscilação do integrador que ocorre no Euler linear quando $dt_s > T_t$.
- **Consequências**: Na regressão contra `esp_pid` com anti-windup ativo, a diferença esperada é da ordem de $\frac{1}{2}(T_s/T_t)^2$ (desprezível quando $T_t \gg T_s$, explícita quando $T_t \approx T_s$). No modo variável há uma chamada a `expm1f()` apenas quando saturado (`delta != 0`) e com anti-windup ativo.
- **Limitações**: Não reproduz bit-a-bit o comportamento do `esp_pid` quando $T_t \le dt_s$.
- **Condições para Revisão**: Se o responsável exigir custo zero de `expm1f` no modo variável (optando pela Alternativa 2) ou reprodução exata da fórmula Euler do `esp_pid`.

---

## ADR-003: Semântica da API de Tracking Externo (`pidr_apply_tracking`)

- **Data**: 2026-12-04
- **Status**: **Proposta — Aguardando aprovação do responsável**
- **Contexto**: Em `esp_pid`/`esp_pr` v0.2, o modo externo desabilita o anti-windup interno e exige exatamente uma chamada a `apply_tracking(ctrl, weighted_increment)` após cada `update_result()`, bloqueando o próximo update caso não seja chamada. Já `instructions.md` (Seção 14) especifica `pidr_apply_tracking(&controller, actual_output)`, onde o anti-windup interno trata $u_{sat} - v$ e o tracking externo trata o residual adicional $\Delta u_{ext} = u_{actual} - u_{sat}$, evitando correção duplicada.
- **Problema**: Definir o contrato de `pidr_apply_tracking()` para ser simples, seguro contra correção duplicada e compatível com atuadores que aplicam limitações adicionais (slew rate, quantização, saturação física ou compartilhamento).
- **Alternativas Consideradas**:
  1. *Semântica da Seção 14 (opcional após `update`)*: `pidr_update()` executa anti-windup interno sobre $u_{sat} - v$ e registra o passo como elegível para tracking externo (uma única vez). `pidr_apply_tracking(&ctrl, actual_output)` é opcional; se chamada, calcula $\Delta u_{ext} = u_{actual} - u_{sat}$, aplica $\alpha_{aw} \cdot \Delta u_{ext}$ distribuído pelos pesos normalizados, marca o passo como já rastreado e rejeita segunda chamada no mesmo passo com `PIDR_ERR_INVALID_STATE`. Se o usuário não chamar `pidr_apply_tracking()`, o próximo `pidr_update()` funciona normalmente.
  2. *Modo explícito de incremento bruto (estilo v0.2)*: exigir modo separado `EXTERNAL` e passar incremento já multiplicado por $\alpha$ e peso.
- **Decisão Adotada (Proposta)**: Adotar a **Alternativa 1** (semântica da Seção 14): `pidr_apply_tracking(&ctrl, actual_output)` opcional, usando residual $\Delta u_{ext} = u_{actual} - u_{sat}$, mesmo $\alpha_{aw}$ (ou $\alpha_{track}$ configurado) e pesos normalizados, com bloqueio de chamadas repetidas no mesmo passo (`tracking_applied` flag), rejeição de chamada antes de qualquer `update` ou após `reset`, e garantia transacional em caso de `actual_output` inválido/overflow.
- **Justificativa**: Como `embedded_pidr` já unifica PID e PR internamente, o caso de uso principal de tracking externo passa a ser feedback de saída efetiva do atuador (slew rate, limites dinâmicos, modo manual/bumpless), tornando a Alternativa 1 muito mais ergonômica e exatamente aderente à Seção 14.
- **Consequências**: Se o anti-windup estiver desabilitado ($T_t = 0$), `pidr_apply_tracking` com $\Delta u_{ext} \neq 0$ precisa de comportamento definido (ex.: aceitar no-op ou retornar erro se não houver tempo de tracking; definiremos explicitamente na Fase 2).
- **Limitações**: Para coordenar múltiplos `embedded_pidr` independentes em um mesmo atuador, o usuário pode desabilitar a saturação interna (ou usar limites amplos) e passar a saída efetiva via `pidr_apply_tracking`.
- **Condições para Revisão**: Caso o responsável deseje também uma função adicional `pidr_apply_tracking_increment()` para compatibilidade direta com coordenadores externos estilo `esp_anti_windup`.

---

## ADR-004: Política Transacional em Falhas (Preservação de Estado sem Reset Automático)

- **Data**: 2026-12-04
- **Status**: **Adotada** (alinhada à Seção 15 da especificação)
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
- **Status**: **Proposta — Aguardando confirmação**
- **Contexto**: `esp_pr` e `esp_anti_windup` utilizam licença MIT (`Copyright (c) 2026 Smart Sensing`). `esp_pid` não possui arquivo `LICENSE` em seu repositório local.
- **Problema**: Definir a licença do `embedded_pidr` preservando atribuições.
- **Alternativas Consideradas**: Licença MIT com atribuição explícita aos três projetos de referência (`smartsensingme/esp_pid`, `esp_pr`, `esp_anti_windup`).
- **Decisão Adotada (Proposta)**: Adotar a licença **MIT** para o `embedded_pidr`, preservando os avisos de copyright e atribuição aos três repositórios originais.
- **Justificativa**: Compatível com `esp_pr` e `esp_anti_windup` e amplamente adequada a componentes embarcados C99 / ESP-IDF / Zephyr.
- **Consequências**: O arquivo `LICENSE` será criado na fase apropriada com a devida atribuição.
- **Limitações**: Caso `esp_pid` venha a adotar licença diferente da MIT no futuro, revisar compatibilidade.
- **Condições para Revisão**: Indicação contrária do responsável pelo projeto.
