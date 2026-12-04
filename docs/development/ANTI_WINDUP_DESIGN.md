# Projeto Matemático e Arquitetural — Anti-Windup Centralizado e Tracking Externo (Fase 6A)

> **Status**: Fase 6A concluída (fundamentação matemática, simulações e plano de implementação). **Nenhuma alteração no núcleo de produção (`include/`, `src/`) foi realizada nesta subfase.** A implementação ocorrerá nas Fases 6B (anti-windup interno), 6C (tracking externo) e 6D (validação integrada), após aprovação das decisões pendentes (`ADR-012` a `ADR-016`).

---

## 1. Equações Definitivas e Convenção Temporal Completa

### 1.1. Índices Temporais (Sem Ambiguidades)

Para cada amostra discreta $k \ge 0$, distinguem-se quatro instantes lógicos:
- $[k-1]$: estados efetivados (comitados) na amostra anterior (zero em $k=0$ e após `pidr_reset()`).
- $*$ (candidato linear): estados e contribuições produzidos pelos núcleos PID e ressonante **antes** da saturação e do anti-windup.
- $+$ (candidato corrigido): estados após a aplicação do subpasso pós-amostra de anti-windup interno.
- $[k]$ (comitado): estados efetivados atomicamente ao final de `pidr_update()`, utilizados como $[k-1]$ na amostra $k+1$.

### 1.2. Sequência Matemática da Amostra $k$

1. **Erro compartilhado** (unidades de entrada):
   $$e[k] = r[k] - y[k]$$
2. **Avaliação linear dos núcleos** (sobre $[k-1]$ intocados):
   - Proporcional: $u_P[k] = K_p e[k]$
   - Integral candidato: $I^*[k] = I[k-1] + K_i T_s e[k]$, $u_I[k] = I^*[k]$
   - Derivativa filtrada: $d_f^*[k] = d_f[k-1] + \alpha_d (d_{\text{raw}}[k] - d_f[k-1])$, $u_D[k] = K_{d,\text{signed}} d_f^*[k]$
   - Ressonadores $j \in \{0,\dots,N-1\}$ (SOGI-Tustin incremental com `fmaf()`):
     $$\Delta p_j = \operatorname{fmaf}(k_{1,j}, p_j[k-1], \operatorname{fmaf}(k_{2,j}, q_j[k-1], k_{e,j}(e[k] + e[k-1])))$$
     $$p_j^*[k] = p_j[k-1] + \Delta p_j, \qquad q_j^*[k] = \operatorname{fmaf}(g_j, p_j^*[k] + p_j[k-1], q_j[k-1])$$
     $$u_{R,j}[k] = \begin{cases} p_j^*[k] & \text{se } \neg\text{phase\_compensated} \\ \operatorname{fmaf}(c_{p,j}, p_j^*[k], c_{q,j} q_j^*[k]) & \text{se } \text{phase\_compensated} \end{cases}$$
3. **Soma global, saturação única e residual interno** (unidades de saída):
   $$v[k] = ((u_P[k] + u_I[k]) + u_D[k]) + \sum_{j=0}^{N-1} u_{R,j}[k]$$
   $$u[k] = \operatorname{clamp}(v[k], u_{\min}, u_{\max}), \qquad \Delta u[k] = u[k] - v[k]$$
4. **Correção total pós-amostra** (unidades de saída):
   $$\delta[k] = \alpha_{aw}[k] \cdot \Delta u[k]$$
   - **Fast-path obrigatório**: se `delta == 0.0f` (não saturado ou $T_t = 0$), pula integralmente qualquer atualização de anti-windup ($I^+ = I^*$, $p_j^+ = p_j^*$, $q_j^+ = q_j^*$).
5. **Aplicação aos estados dinâmicos participantes** (somente se $\delta[k] \neq 0$):
   - **Integrador** (se $w_I > 0$):
     $$I^+[k] = \operatorname{fmaf}(w_I, \delta[k], I^*[k])$$
   - **Ressonadores** (preservando `track_p = w_{R,j} c_{p,j}` e `track_q = w_{R,j} c_{q,j}` já pré-calculados em `double -> float`, sem multiplicar por peso duas vezes):
     - Sem fase: $p_j^+[k] = \operatorname{fmaf}(\text{track\_p}_j, \delta[k], p_j^*[k])$, $q_j^+[k] = q_j^*[k]$ (pula escrita em $q_j$).
     - Com fase: $p_j^+[k] = \operatorname{fmaf}(\text{track\_p}_j, \delta[k], p_j^*[k])$, $q_j^+[k] = \operatorname{fmaf}(\text{track\_q}_j, \delta[k], q_j^*[k])$.
   - Ações P e D **nunca** recebem correção de anti-windup.
6. **Validação e commit transacional**: verificar `isfinite()` em $I^+[k]$ e em todos $(p_j^+[k], q_j^+[k])$; somente então efetivar $I[k]=I^+[k]$, $p_j[k]=p_j^+[k]$, $q_j[k]=q_j^+[k]$, histórico, diagnósticos, `sample_id` e publicar `*output = u[k]` (sem recalcular $u[k]$, salvo no modo legado `PIDR_AW_EULER_LEGACY` se aprovado).

---

## 2. Demonstração da Identidade de Distribuição Global e Efeitos de Quantização

Considere a variação instantânea produzida pela correção $\delta[k]$ sobre a contribuição de cada ação dinâmica:
- Integrador: $\Delta I = I^+ - I^* = w_I \delta$.
- Ressonador $j$:
  $$\Delta u_{R,j} = c_{p,j}(p_j^+ - p_j^*) + c_{q,j}(q_j^+ - q_j^*) = c_{p,j}(w_{R,j} c_{p,j} \delta) + c_{q,j}(w_{R,j} c_{q,j} \delta) = w_{R,j} \delta (c_{p,j}^2 + c_{q,j}^2)$$
Em aritmética exata, $c_{p,j}^2 + c_{q,j}^2 = \cos^2\phi_j + (-\sin\phi_j)^2 = 1$, portanto $\Delta u_{R,j} = w_{R,j}\delta$. Com a normalização global $w_I + \sum_{j=0}^{N-1} w_{R,j} = 1$:
$$\Delta I + \sum_{j=0}^{N-1} \Delta u_{R,j} = \left(w_I + \sum_{j=0}^{N-1} w_{R,j}\right)\delta = \delta$$

- **Efeito da quantização em `float`**: após cast de `double` para `float`, $|c_{p,j}^2 + c_{q,j}^2 - 1| \le 2\epsilon_{\text{float}} \approx 2{,}4\times 10^{-7}$, erro desprezível que não justifica divisões ou renormalizações no caminho periódico.
- **Unidades físicas**: $I^*$ e $I^+$ estão em unidades de saída (`[out]`); $(p_j, q_j)$ estão escalonados em `[out]`; $\Delta u$ e $\delta$ estão em `[out]`; $\alpha_{aw}$, $w_I$, $w_{R,j}$, $c_{p,j}$, $c_{q,j}$, $\text{track\_p}_j$ e $\text{track\_q}_j$ são adimensionais. Nenhum fator $K_i$, $K_r$, $T_s$ ou $\alpha_{aw}$ é duplicado.
- **Aviso formal**: a identidade algébrica $\Delta I + \sum \Delta u_{R,j} = \delta$ e o fato de $\alpha_{aw} \in [0, 1]$ **não constituem prova de estabilidade global em malha fechada** do sistema não linear saturado (especialmente sob dinâmicas ressonantes de alto $Q$ ou plantas com atraso).

---

## 3. Coeficiente $\alpha_{aw}$ e Casos de Fronteira de $T_t$ e `dt_s`

- **Modo fixo**: calculado uma única vez em `pidr_prepare()` em `double`:
  `aw_alpha = (Tt > 0) ? (float)(-expm1(-dt_d / (double)Tt)) : 0.0f;`
- **Modo variável (PID puro, padrão exponencial)**: calculado somente quando `valid_dt && aw_enabled && sat_error != 0.0f`:
  `step_aw_alpha = -expm1f(-dt_s / Tt);` (zero custo de `expm1f` quando não saturado!).

| Caso de Fronteira | Comportamento Definido |
|---|---|
| $T_t = 0$ | Anti-windup desabilitado (`aw_alpha = 0`, `aw_enabled = false`); saturação global mantida. |
| $T_t < 0$ ou $T_t$ `NaN`/`Inf` | Rejeitado em `pidr_prepare()` com `PIDR_ERR_INVALID_ARG`. |
| $T_t$ muito pequeno ($T_s/T_t \gtrsim 17$) | $-\operatorname{expm1}(-T_s/T_t)$ arredonda suavemente para `1.0f` em `float` (nunca excede 1; sem sobrecorreção). |
| $T_t$ muito grande ($T_s/T_t < \text{FLT\_TRUE\_MIN}$) | $-\operatorname{expm1}$ arredonda para `0.0f` (fast-path; comportamento contínuo sem erro). |
| `dt_s` inválido (`<= 0` ou `>= maximum_dt_s`) | `dt_valid = false`, `step_aw_alpha = 0.0f`; estados dinâmicos mantidos (zero correção AW). |
| Nenhuma ação dinâmica elegível (`w_sum == 0`) | `aw_weight_i = 0`, `track_p = track_q = 0`, `aw_enabled = false` (saturação pura sem correção). |

---

## 4. Comparação das Políticas de Distribuição de Pesos e Resultados das Simulações

Simulações executadas com [sim_phase6a_aw_policies.c](file:///Volumes/data2005/jalexdefranca/Coding/src/ESP-IDF/embedded_pidr/tests/numerical/sim_phase6a_aw_policies.c) em malha fechada (estabilidade linear previamente verificada):
- **Planta 1**: 1ª ordem $G_1(s) = 1/(0{,}01 s + 1)$ (ZOH exato, $f_s = 10\text{ kHz}$), controlador PIDR ($K_p=1{,}5$, $K_i=60$, $T_t=10\text{ ms}$, limites $\pm 2$, $N \in \{1, 3, 7\}$ harmônicos ímpares de 60 Hz com $f_c = 3\text{ Hz}$). Saturação prolongada por 0,35 s seguida de reversão de referência e perturbação harmônica de 180 Hz.

| $N$ | Política | Recup. (ms) | IAE | ISE | $\max\|I\|$ | $\sum\|p_j\|$ |
|---:|---|---:|---:|---:|---:|---:|
| 1 | Sem AW ($T_t=0$) | 278.7 | 0.4900 | 1.0140 | 27.58 | 19.87 |
| 1 | Uniforme $1/(N+1)$ | 79.3 | 0.0865 | 0.0356 | 1.69 | 9.70 |
| 1 | **Hierárquica ($\beta=0{,}5$)** | **79.3** | **0.0865** | **0.0356** | **1.69** | **9.70** |
| 1 | Composição Orig. (1:1) | 79.3 | 0.0868 | 0.0361 | 1.69 | 9.70 |
| 3 | Uniforme $1/(N+1)$ | 96.1 | 0.0950 | 0.0583 | 3.16 | 12.02 |
| 3 | **Hierárquica ($\beta=0{,}5$)** | **94.9** | **0.0906** | **0.0347** | **1.83** | **12.00** |
| 3 | Composição Orig. (1:1) | 94.9 | 0.0910 | 0.0355 | 1.83 | 12.00 |
| 7 | Sem AW ($T_t=0$) | 278.4 | 0.4857 | 1.0051 | 27.33 | 19.88 |
| 7 | Uniforme $1/(N+1)$ | 114.0 | 0.1466 | 0.1772 | 6.83 | 13.05 |
| 7 | **Hierárquica ($\beta=0{,}5$)** | **95.1** | **0.0916** | **0.0346** | **1.86** | **12.89** |
| 7 | Hierárquica ($\beta=0{,}3$) | 95.3 | 0.0897 | 0.0461 | 2.47 | 12.61 |
| 7 | Hierárquica ($\beta=0{,}7$) | 95.8 | 0.1047 | 0.0361 | 2.88 | 13.16 |
| 7 | Explícito I-only ($w_I=1$) | 113.5 | 0.1244 | 0.0427 | 4.20 | 13.55 |
| 7 | Explícito R-only ($w_R=1$) | 230.2 | 0.4411 | 0.9752 | 24.55 | 12.16 |
| 7 | Composição Orig. (1:1) | 95.0 | 0.0921 | 0.0355 | 1.86 | 12.89 |

- **Planta 2 (2ª ordem $f_n = 250\text{ Hz}$, $\zeta = 0{,}5$, PIDR $N=3$ com fase $\phi=0{,}2\text{ rad}$, limite interno $\pm 4$ e clamp externo do atuador $\pm 1{,}5$)**:
  - Sem tracking externo: `IAE = 0.1261`, `max|I| = 4.49`.
  - Com tracking externo residual ($\Delta u_{ext} = u_{actual} - u_{sat}$): **`IAE = 0.0667` (-47%)**, **`max|I| = 1.99` (-56%)**.

### Recomendação (`ADR-012` — pendente aprovação)
- **`PIDR_AW_WEIGHTS_AUTO` (padrão)**: **Política Hierárquica ($\beta = 0{,}5$)**:
  - Somente I ($K_i \neq 0$, sem ressonadores ativos): $w_I = 1$.
  - Somente R ($K_i = 0$, $\sum K_r > 0$): $w_{R,j} = K_{r,j} / \sum K_r$ (compatibilidade 100% com `esp_pr` `9203077`).
  - I + R ativos: $w_I = 0{,}5$ e $w_{R,j} = 0{,}5 \cdot K_{r,j} / \sum K_r$ (invariante ao número de ressonadores $N$, **5,1× menor ISE** que Uniforme para $N=7$, e equivalente à composição original `esp_pid + esp_pr + esp_anti_windup` com pesos 1:1).
- **`PIDR_AW_WEIGHTS_EXPLICIT`**: normaliza conjuntamente os pesos fornecidos apenas entre ramos elegíveis ($K_i \neq 0$ e $K_{r,j} > 0$). Peso `0.0f` exclui explicitamente o ramo; todos os pesos `0.0f` desabilitam correção sem fallback silencioso para `AUTO`.

---

## 5. Elegibilidade dos Ramos e Ressonadores de Ganho Zero (`ADR-013`)

- Um ramo com $K_{r,j} = 0$ possui $k_{e,j} = 0$ e **não é elegível** para receber anti-windup (`track_p = track_q = 0`), idêntico ao `esp_pr` (`9203077`), impedindo que um ramo desabilitado adquira energia via anti-windup e passe a contaminar a saída.
- Similarmente, se $K_i = 0$, o integrador não é elegível ($w_I = 0$).
- No modo `EXPLICIT`, atribuir peso $> 0$ a uma ação inativa ($K_i = 0$ ou $K_{r,j} = 0$) será rejeitado com `PIDR_ERR_INVALID_ARG` (consistente com `esp_anti_windup` `ba7b730`) para evitar erro silencioso de configuração.

---

## 6. Compatibilidade com o PID Legado (`ADR-014`)

O `esp_pid` (`6f0e509`) difere em dois pontos independentes: (1) usa fator linear $dt_s / T_t$ em vez de $-\operatorname{expm1}(-dt_s/T_t)$, e (2) recompõe `unsaturated_output` e `output` na **mesma amostra** após corrigir o integrador.
- **Proposta (`ADR-014`)**: quando o usuário seleciona explicitamente `PIDR_AW_EULER_LEGACY` (permitido apenas para `N == 0`, já validado em `pidr_prepare()`), preservar **ambas** as características do `esp_pid` (coeficiente $dt_s / T_t$ + recomposição na mesma amostra) isoladamente dentro de `finish_pid_only_step()`, com **zero impacto** nos caminhos PR e PIDR.

---

## 7. Tracking Externo (`ADR-015`)

- Equações:
  $$\Delta u_{ext} = u_{actual} - u_{sat}, \qquad \delta_{ext} = \alpha_{\text{step}} \cdot \Delta u_{ext}$$
  Em aritmética exata com o mesmo $\alpha_{\text{step}}$ e mesmos pesos:
  $$\delta_{int} + \delta_{ext} = \alpha_{\text{step}}(u_{sat} - v) + \alpha_{\text{step}}(u_{actual} - u_{sat}) = \alpha_{\text{step}}(u_{actual} - v)$$
  (em `float`, a aplicação em duas etapas difere da aplicação única por no máximo alguns ULPs de arredondamento).
- **Tabela completa de casos de borda**:
  - Não chamado: permitido; próximo `pidr_update()` funciona normalmente.
  - Chamado antes de qualquer `update` ou após `pidr_reset()`: `PIDR_ERR_INVALID_STATE`.
  - Chamado duas vezes para a mesma amostra (após 1ª chamada bem-sucedida): `PIDR_ERR_INVALID_STATE` sem mutar estados.
  - Chamada com `sample_id != controller->sample_id` (atrasada/fora de ordem): `PIDR_ERR_INVALID_STATE` sem mutar estados.
  - `actual_output` `NaN`/`Inf`: `PIDR_ERR_INVALID_ARG` sem mutar estados; **permite retry** com valor válido na mesma amostra (proteção contra duplicação considera apenas chamadas concluídas com sucesso).
  - Overflow em `actual_output - u_sat` ou em algum estado candidato: `PIDR_ERR_NUMERIC` sem mutar estados nem reverter a atualização anterior; **permite retry**.
  - `actual_output` fora de `[output_min, output_max]`: **não saturar automaticamente** (representa o valor físico efetivamente aplicado pelo atuador, ex.: feedforward/override manual).
  - `actual_output == u_sat` (ou `delta_ext == 0.0f`): fast-path sem percorrer ressonadores, marca `tracking_applied = true`, retorna `PIDR_OK`.
  - Anti-windup desabilitado ($T_t = 0$) ou amostra anterior com `dt_valid == false`: `last_step_aw_alpha == 0.0f` → aceita como no-op seguro (marca `tracking_applied = true`, `external_tracking_residual = actual_output - u_sat`, zero mutação de estados, retorna `PIDR_OK`), preservando ergonomia de loops que chamam tracking incondicionalmente.
  - Atualização posterior que falhou: não altera `sample_id` nem `tracking_applied`; estado válido anterior permanece íntegro.

---

## 8. Diagnósticos (`ADR-016`) e Limitações Matemáticas

- **Diagnósticos**: `proportional`, `integral`, `derivative`, `resonant_total` e `diag_resonator_outputs[]` preservam as contribuições **pré-anti-windup** usadas para calcular `unsaturated_output` ($v[k]$), garantindo que a soma das contribuições diagnosticadas sempre corresponda a `unsaturated_output`. Os estados corrigidos ficam diretamente acessíveis em `controller->integral_state` e `controller->states[]`.
- **Limitação inerente ao anti-windup global**: se integrador e ressonadores acumularem contribuições de sinais opostos grandes cuja soma permaneça dentro de `[output_min, output_max]`, $\Delta u = 0$ e o anti-windup global não atua (não introduzir limitadores internos arbitrários sem fundamentação).
- **Zero aumento de memória**: `pidr_model_t` (112 B), `pidr_controller_t` (128 B), `pidr_workspace_t` (24 B) e `pidr_resonator_coeff_t` (32 B) **já possuem todos os campos necessários** — zero alteração de `sizeof()` prevista!

---

## 9. Planos das Subfases 6B, 6C e 6D

### Fase 6B — Anti-windup interno centralizado
- **Arquivos**: criar `src/pidr_anti_windup.c`; atualizar `src/pidr_prepare.c` (cálculo de `aw_alpha` em `double` e normalização global de `aw_weight_i` + `track_p/q`), `src/pidr_update.c` (integração nos 3 caminhos especializados com fast-path `if (correction != 0.0f)`), `src/pidr_internal.h`, `CMakeLists.txt`.
- **Testes e aceitação**: regressão estrita contra `esp_pr` (`9203077`) com AW ativo (com/sem fase), paridade contra `esp_pid` (modo legado Euler) e diferença controlada no modo exponencial, testes com `AUTO`/`EXPLICIT`/pesos zero/$T_t=0$, atomicidade em overflow no AW, 0 regressão no fast-path não saturado, Debug/Release/ASan/UBSan.

### Fase 6C — Tracking externo
- **Arquivos**: implementar `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` em `src/pidr_anti_windup.c` (removendo placeholders de `src/pidr_update.c`), usando `controller->workspace` transacionalmente para $N > 0$ (e escalares na pilha para $N = 0$).
- **Testes e aceitação**: identidade $\delta_{int} + \delta_{ext} = \alpha(u_{actual} - v)$, todos os 13 casos de borda (omissão, duplicação, `sample_id` incorreto/atrasado, retry após falha, `actual_output` fora dos limites, `dt` inválido, $T_t = 0$, overflow em estado), Debug/Release/ASan/UBSan.

### Fase 6D — Validação integrada, malha fechada e benchmarks
- **Arquivos**: `tests/regression/test_phase6_aw_regression.c`, `tests/integration/test_phase6_closed_loop.c`, atualização de `benchmarks/generic/bench_pidr_host.c`.
- **Testes e aceitação**: regressão contra composição `esp_pid + esp_pr + esp_anti_windup` (`ba7b730`) com AW ativo (com/sem fase, pesos iguais/desiguais), escalabilidade $> 16$ ressonadores (até 128) com AW ativo, simulações em malha fechada (1ª e 2ª ordem, perturbações harmônicas, saturação prolongada, reversão, tracking externo), testes numéricos prolongados e benchmarks funcionalmente equivalentes em Debug, Release e ASan/UBSan.


---

## 9. Validação da Implementação na Fase 6B (2026-12-04)

- **Implementação concluída**: `src/pidr_prepare.c` (cálculo de `aw_alpha`, normalização hierárquica `AUTO` $\beta = 0{,}5$ e `EXPLICIT` com escala invariante em `double`, validação estrita de elegibilidade `ADR-013`), `src/pidr_anti_windup.c` (`pidr_aw_step_alpha`, `pidr_aw_apply_integral`, `pidr_aw_apply_resonators` com fast-path `correction == 0.0f` e caminhos com/sem fase em `fmaf`), e integração nos 3 caminhos de `src/pidr_update.c` (incluindo `PIDR_AW_EULER_LEGACY` isolado em `finish_pid_only_step()`).
- **Medição real da identidade de distribuição em `float`**: em `test_phase6b_anti_windup` ($N=3$, com compensação de fase, ganhos $K_r \in \{100, 10, 1\}$ em 2 décadas, 178 passos saturados), mediu-se $\max|(\Delta I + \sum \Delta u_{R,j}) - \delta| = 8{,}494\times 10^{-6}$ e erro relativo máximo $3{,}891\times 10^{-4}$ (consistente com o piso de arredondamento de 1 ULP em estados de magnitude $\sim 30$).
- **Interação entre `PIDR_AW_EULER_LEGACY` e tracking externo (`ADR-017` proposto)**: como o modo legado recompõe a saída na mesma amostra (podendo trazer `output` para dentro de $[u_{\min}, u_{\max}]$ quando $\Delta t / T_t > 1$), o residual $\Delta u_{ext} = u_{actual} - u_{sat}$ não preserva decomposição sem dupla correção. Propõe-se no `ADR-017` que `pidr_apply_tracking*()` na Fase 6C retorne `PIDR_ERR_UNSUPPORTED` quando `anti_windup_mode == PIDR_AW_EULER_LEGACY`.


---

## 10. Implementação e Validação do Tracking Externo na Fase 6C (2026-12-04)

- **Implementação concluída em `src/pidr_anti_windup.c`**: `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` compartilham o núcleo interno `apply_tracking_common()`, sem chamadas a código de Flash (`pidr_lifecycle.c`) e reutilizando `pidr_aw_step_alpha()`, `pidr_aw_apply_integral()` e `pidr_aw_apply_resonators()`.
- **Cálculo sob demanda de $\alpha_{aw}$ em intervalo variável**: quando `pidr_update_variable_dt()` executa sem saturação interna, `expm1f()` é evitado no `update` (`last_step_aw_alpha == 0.0f`); caso uma limitação externa ocorra e `residual != 0.0f`, o tracking calcula `-expm1f(-last_step_dt_s / Tt)` sob demanda e armazena em `last_step_aw_alpha`. Quando `residual == 0.0f`, `expm1f()` também é evitado.
- **Contrato de conclusão e retry**: toda chamada válida que retorna `PIDR_OK` (inclusive no-op com `correction == 0.0f`, $T_t = 0$ ou `last_dt_valid == false`) consome a oportunidade de tracking da amostra (`tracking_applied = true`). Qualquer falha (`PIDR_ERR_INVALID_ARG`, `PIDR_ERR_INVALID_STATE`, `PIDR_ERR_NUMERIC`, `PIDR_ERR_UNSUPPORTED`) preserva integralmente todos os estados e permite retry com argumento válido.
- **Restrição `ADR-017` aprovada e implementada**: `PIDR_AW_EULER_LEGACY` retorna `PIDR_ERR_UNSUPPORTED` em ambas as APIs sem alterar nenhum campo do controlador.
- **Equivalência 2-etapas vs 1-etapa em `float` e `double`**: validada em `test_phase6c_tracking_regression.c` (PID `3.58e-7`, PR `4.01e-5..7.25e-5`, PIDR `2.57e-5..2.44e-4`), compatível com o piso de precisão `float`-vs-`double` em 1.200 passos acoplados.


---

## 11. Encerramento da Fase 6 (Validação Integrada 6D, 2026-12-04)

- Toda a arquitetura de anti-windup centralizado e tracking externo (Fases 6A, 6B, 6C e 6D) está implementada e validada sem alterações matemáticas adicionais.
- Relatório consolidado de auditoria da Fase 6C, atomicidade de `last_step_aw_alpha`, precisão prolongada em 10.000 passos, malha fechada ZOH exata (plantas de 1ª e 2ª ordem), recuperação harmônica DFT e estudo de cancelamento interno disponível em `docs/development/INTEGRATED_VALIDATION.md`.
