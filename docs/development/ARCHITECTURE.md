# Arquitetura do Projeto `embedded_pidr`

> **Status do Documento**: Fase 0 (Revisada) — Análise completa das versões atualizadas dos três componentes de referência e arquitetura preliminar (*Planejado*). Nenhum código de produção do `embedded_pidr` foi implementado ainda.

---

## 1. Inventário e Análise dos Componentes de Referência

Os três repositórios de referência foram obtidos em clones isolados (`.references/`, sem modificar os repositórios originais) nas versões mais recentes da branch `main` no GitHub:

| Componente | Commit Atualizado (Referência Obrigatória) | Commit Anterior (Histórico) | Versão (`idf_component.yml`) | Licença | Dependências |
|---|---|---|---|---|---|
| `esp_pid` | `6f0e5092a8a86089511c4040ce7396d34c43cef6` | *(inalterado)* | `0.2.0` | Autorizado sob MIT pelo proprietário (sem arquivo `LICENSE` no repo) | `esp_err.h`, `esp_attr.h` (`IRAM_ATTR`), `<math.h>` |
| `esp_pr` | `9203077344b0701a07ee18d96d42019bb94763fe` | `107f4ce1235d4288ef7a1481a50dd1f30e7a081f` | `0.2.0` | MIT (2026 Smart Sensing) | `esp_err.h`, `esp_attr.h` (`#ifdef ESP_PLATFORM`), `<math.h>` |
| `esp_anti_windup` | `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8` | `e972cff0d570b472e7a00ad893f3d85274dfae59` | `0.2.0` | MIT (2026 Smart Sensing) | `esp_pid`, `esp_pr`, `esp_attr.h`, `sdkconfig.h`, `<math.h>` |

> Nota: `esp_pr` e `esp_anti_windup` mantêm `version: "0.2.0"` em `idf_component.yml` mesmo após as atualizações; a versão efetiva é sempre identificada pelo hash completo do commit.

### 1.1. Equações Efetivamente Encontradas em `esp_pid` (`6f0e509`)

1. **Validação de intervalo**:
   $$\text{valid\_dt} = (dt_s > 0) \land (\text{maximum\_dt\_s} == 0 \lor dt_s < \text{maximum\_dt\_s})$$
2. **Erro e ação proporcional**:
   $$e[k] = r[k] - y[k], \quad u_P[k] = K_p \cdot e[k]$$
3. **Ação derivativa filtrada** (somente se `valid_dt && previous_input_valid`):
   - Sobre erro: $d_{\text{raw}} = (e[k] - e[k-1]) / dt_s$, sinal $= +1$
   - Sobre medição: $d_{\text{raw}} = (y[k] - y[k-1]) / dt_s$, sinal $= -1$
   - Filtro passa-baixas de 1ª ordem ($\tau = 0 \Rightarrow \alpha_d = 1$):
     $$\alpha_d = \frac{dt_s}{\tau_d + dt_s}, \quad d_f[k] = d_f[k-1] + \alpha_d (d_{\text{raw}} - d_f[k-1])$$
   - Contribuição: $u_D[k] = \text{sign} \cdot K_d \cdot d_f[k]$
   - Histórico (`previous_error`, `previous_measurement`, `previous_input_valid = true`) é atualizado mesmo quando `valid_dt == false`.
4. **Ação integral (Euler retangular)**:
   $$I_{\text{cand}} = I[k-1] + \begin{cases} K_i \cdot e[k] \cdot dt_s & \text{se valid\_dt} \\ 0 & \text{caso contrário} \end{cases}$$
5. **Saturação e back-calculation interno**:
   $$v_{\text{cand}} = u_P[k] + I_{\text{cand}} + u_D[k], \quad u_{\text{real}} = \operatorname{clamp}(v_{\text{cand}}, u_{\min}, u_{\max})$$
   - Se modo `INTERNAL`, `valid_dt` e $T_t > 0$:
     $$I[k] = I_{\text{cand}} + (u_{\text{real}} - v_{\text{cand}}) \cdot \frac{dt_s}{T_t}$$
   - Recomposição final na mesma amostra:
     $$v[k] = u_P[k] + I[k] + u_D[k], \quad u[k] = \operatorname{clamp}(v[k], u_{\min}, u_{\max})$$
6. **Atomicidade**: calcula sobre cópia local `esp_pid_state_t next = pid->state;` e faz commit somente após todas as verificações `isfinite()`.
7. **Tracking externo (API 0.2)**: desabilita back-calculation interno; `esp_pid_apply_tracking(pid, correction)` soma `correction` diretamente em `integral_term` e atualiza `unsaturated_output` e `output`; exige chamada exatamente uma vez por passo (`tracking_pending`).

### 1.2. Equações Efetivamente Encontradas em `esp_pr` (`9203077` — Realização Incremental SOGI-Tustin)

1. **Modelo contínuo de cada ramo $i$ (com compensação de fase opcional $\phi_i = \text{phase\_lead\_rad}$)**:
   $$R_i(s) = \frac{2 K_{r,i} \omega_{c,i} (s \cos\phi_i - \omega_i \sin\phi_i)}{s^2 + 2 \omega_{c,i} s + \omega_i^2}, \quad \omega_i = 2\pi f_i, \quad \omega_{c,i} = 2\pi f_{c,i}$$
   Estados escalonados em unidades de saída $(p_i, q_i)$:
   $$\dot{q}_i = \omega_i p_i, \quad \dot{p}_i = -\omega_i q_i - 2\omega_{c,i} p_i + 2\omega_{c,i} K_{r,i} e, \quad u_i = \cos(\phi_i) p_i - \sin(\phi_i) q_i$$
2. **Preparação em `double` (`esp_pr_prepare`) com prewarping individual**:
   $$g_i = \tan\!\left(\frac{\pi f_i}{f_s}\right), \quad c_i = \frac{2 f_{c,i}}{f_i} g_i, \quad d_i = 1 + c_i + g_i^2$$
   $$k_{1,i} = -\frac{2(c_i + g_i^2)}{d_i}, \quad k_{2,i} = -\frac{2 g_i}{d_i}, \quad k_{e,i} = \frac{K_{r,i} c_i}{d_i}$$
   $$c_{p,i} = \begin{cases} 1 & \text{se } \phi_i = 0 \\ \cos(\phi_i) & \text{caso contrário} \end{cases}, \quad c_{q,i} = \begin{cases} 0 & \text{se } \phi_i = 0 \\ -\sin(\phi_i) & \text{caso contrário} \end{cases}$$
   $$\text{share}_i = \frac{K_{r,i}}{\sum_m K_{r,m}} \text{ (ou } 0 \text{ se } \sum K_r = 0\text{)}, \quad \text{track\_p}_i = \text{share}_i \cdot c_{p,i}, \quad \text{track\_q}_i = \text{share}_i \cdot c_{q,i}$$
   Todos os 8 coeficientes (`k1, k2, ke, g, cp, cq, track_p, track_q`) são convertidos para `float` somente após o cálculo em `double`. A flag `phase_compensated` é marcada como `true` somente se existir ao menos um ramo com `kr > 0.0f && (cp != 1.0f || cq != 0.0f)`.
3. **Verificação estrita de estabilidade de Jury após quantização para `float`** (em `double`, diretamente sobre os coeficientes incrementais em `float`):
   $$g k_2 = \text{(double)}g_i \cdot \text{(double)}k_{2,i}$$
   $$1 - \det(A) = g k_2 - k_{1,i} > 0 \;\land\; 1 - \text{tr}(A) + \det(A) = -2 g k_2 > 0 \;\land\; 1 + \text{tr}(A) + \det(A) = 4 + 2 k_{1,i} > 0$$
4. **Atualização periódica em `float` com `fmaf()` e despacho fora do laço**:
   $$e[k] = r[k] - y[k], \quad \text{input} = e[k] + e[k-1]$$
   Para cada ramo $i$:
   $$\Delta p = \operatorname{fmaf}(k_{1,i}, p_{\text{prev}}, \operatorname{fmaf}(k_{2,i}, q_{\text{prev}}, k_{e,i} \cdot \text{input}))$$
   $$p_{\text{new}} = p_{\text{prev}} + \Delta p$$
   $$q_{\text{new}} = \operatorname{fmaf}(g_i, p_{\text{new}} + p_{\text{prev}}, q_{\text{prev}})$$
   - Caminho rápido (`!phase_compensated`): $u_{R,i}[k] = p_{\text{new}}$ (sem multiplicações adicionais).
   - Caminho com fase (`phase_compensated`): $u_{R,i}[k] = \operatorname{fmaf}(c_{p,i}, p_{\text{new}}, c_{q,i} \cdot q_{\text{new}})$.
5. **Anti-windup pós-amostra com fast-path**:
   $$\alpha_{aw} = -\operatorname{expm1}\!\left(-\frac{1}{f_s T_t}\right) \text{ (pré-calculado em double)}$$
   $$\Delta u = u_{\text{applied}} - v_{\text{requested}}, \quad \text{correction} = \alpha_{aw} \cdot \Delta u$$
   - Se `correction == 0.0f`: laço de correção é completamente ignorado.
   - Se `!phase_compensated`: `next[i].p = fmaf(track_p, correction, next[i].p)` ($q$ inalterado).
   - Se `phase_compensated`: `next[i].p = fmaf(track_p, correction, next[i].p)` e `next[i].q = fmaf(track_q, correction, next[i].q)`.
6. **Outras características preservadas / evoluídas**:
   - `esp_pr_make_harmonics` aceita ponteiro opcional `const float *phase_lead_rad` (`NULL` para ramos sem compensação de fase).
   - `esp_pr_apply_tracking` possui fast-path imediato quando `correction == 0.0f` (sem percorrer ramos).
   - Limitação a eliminar no `embedded_pidr`: `ESP_PR_MAX_RESONATORS = 16U` fixo em modelo, estado, diagnósticos e arrays temporários na pilha.
   - *(Referência histórica)*: o commit anterior `107f4ce` utilizava matriz direta `qq, qp, pq, pp, qe, pe` sem compensação de fase e sem `fmaf()`; mantido apenas como referência histórica para comparação numérica, se útil.

### 1.3. Equações e Contrato Encontrados em `esp_anti_windup` (`ba7b730`)

- Única diferença em relação ao commit anterior `e972cff`: atualização de `idf_component.yml` para fixar `esp_pr` em `9203077344b0701a07ee18d96d42019bb94763fe`.
- Coordena de 1 a 8 participantes (`ESP_ANTI_WINDUP_MAX_PARTICIPANTS = 8U`) `esp_pid_t`/`esp_pr_t` em modo `EXTERNAL`, soma `requested_output`, satura uma única vez, calcula `correction = alpha * (applied - requested)` com $\alpha = -\operatorname{expm1f}(-dt_s/T_t)$ pré-calculado e distribui pelos pesos normalizados.
- Em falha durante `update`, faz reset total de todos os participantes (`esp_anti_windup_reset`) e zera `*result`.

---

## 2. Divergências Restantes e Resoluções Aprovadas

| # | Tema | Referência Original | Decisão Aprovada no `embedded_pidr` | ADR |
|---|---|---|---|---|
| D1 | Representação numérica dos ressonadores | **Sem divergência**: `esp_pr` (`9203077`) já implementa integralmente SOGI-Tustin incremental, `fmaf()`, fase opcional e Jury incremental. | Preservar diretamente a realização numérica, ordem de operações e otimizações de `esp_pr` (`9203077`), eliminando apenas o limite fixo de 16 ressonadores e dependências de framework. | `ADR-006` (substitui `ADR-001`) |
| D2 | Fórmula de anti-windup no PID | `esp_pid` usa Euler linear `dt/Tt` e recompõe saída na mesma amostra; `esp_pr`/`esp_anti_windup` usam $-\operatorname{expm1}(-T_s/T_t)$ pós-amostra. | Padrão unificado: $-\operatorname{expm1}(-T_s/T_t)$ pós-amostra (pré-calculado em `double` no modo fixo; `expm1f` no modo variável), com opção opcional de Euler linear para PID puro legado. | `ADR-002` (Aprovada) |
| D3 | Semântica de `apply_tracking` | `esp_pid`/`esp_pr` v0.2 recebem incremento de estado bruto e exigem chamada 1:1. | `pidr_apply_tracking(&ctrl, actual_output)` opcional, usando residual $\Delta u_{ext} = u_{actual} - u_{sat}$, proteção contra repetição/fora de ordem e sem duplicar correção interna. | `ADR-003` (Aprovada) |
| D4 | Recuperação em caso de falha | `esp_anti_windup` faz reset global; `esp_pid`/`esp_pr` preservam estado anterior intacto. | Atomicidade transacional via estados candidatos e workspace, preservando integralmente o último estado válido sem reset automático. | `ADR-004` (Aprovada) |
| D5 | Licença de `esp_pid` | `esp_pid` não possui arquivo `LICENSE` no repo; autorizado pelo proprietário sob MIT. | Licença MIT para `embedded_pidr` com atribuição explícita aos três projetos originais. | `ADR-005` (Aprovada) |

---

## 3. Arquitetura Preliminar do `embedded_pidr` (*Planejado*)

### 3.1. Formulação Matemática Unificada

Para uma amostra $k$ com $e[k] = r[k] - y[k]$:

$$v[k] = u_P[k] + u_I[k] + u_D[k] + \sum_{j=0}^{N-1} u_{R,j}[k]$$
$$u[k] = \operatorname{clamp}(v[k], u_{\min}, u_{\max}), \quad \Delta u[k] = u[k] - v[k]$$

Cada ressonador $j \in \{0, \dots, N-1\}$ executa **exatamente** a realização incremental SOGI-Tustin de `esp_pr` (`9203077`):

$$\Delta p_j = \operatorname{fmaf}(k_{1,j}, p_{j,\text{prev}}, \operatorname{fmaf}(k_{2,j}, q_{j,\text{prev}}, k_{e,j}(e[k] + e[k-1])))$$
$$p_{j,\text{new}} = p_{j,\text{prev}} + \Delta p_j$$
$$q_{j,\text{new}} = \operatorname{fmaf}(g_j, p_{j,\text{new}} + p_{j,\text{prev}}, q_{j,\text{prev}})$$
$$u_{R,j}[k] = \begin{cases} p_{j,\text{new}} & \text{se } \neg \text{phase\_compensated} \\ \operatorname{fmaf}(c_{p,j}, p_{j,\text{new}}, c_{q,j} q_{j,\text{new}}) & \text{se } \text{phase\_compensated} \end{cases}$$

No anti-windup centralizado pós-amostra ($\text{correction} = \alpha_{aw} \cdot \Delta u[k]$):
- Integrador (se ativo e $w_I > 0$): $I[k] \leftarrow \operatorname{fmaf}(w_I, \text{correction}, I[k])$.
- Ressonadores (se `correction != 0.0f` e $N > 0$):
  - Sem fase: $p_j \leftarrow \operatorname{fmaf}(\text{track\_p}_j, \text{correction}, p_j)$ com $\text{track\_p}_j = w_{R,j}$.
  - Com fase: $p_j \leftarrow \operatorname{fmaf}(\text{track\_p}_j, \text{correction}, p_j)$ e $q_j \leftarrow \operatorname{fmaf}(\text{track\_q}_j, \text{correction}, q_j)$, com $\text{track\_p}_j = w_{R,j} c_{p,j}$ e $\text{track\_q}_j = w_{R,j} c_{q,j}$.

### 3.2. Três Entidades Fundamentais de Memória

1. **`pidr_model_t` (Modelo Preparado — Imutável e Compartilhável)**:
   - Parâmetros escalares pré-calculados (`kp`, `ki_ts`, `kd_inv_ts`, `d_alpha`, `output_min`, `output_max`, `aw_alpha`, `aw_weight_i`, modo de anti-windup, flags de caminho especializado, `phase_compensated`, `resonator_count`, `sample_rate_hz`, `timing_mode`).
   - Ponteiro para buffer externo `pidr_resonator_coeff_t *coeffs` (`k1, k2, ke, g, cp, cq, track_p, track_q`, capacidade $\ge N$; `NULL` se $N = 0$).
2. **`pidr_controller_t` (Instância do Controlador — Mutável e Independente)**:
   - Ponteiro `const pidr_model_t *model`.
   - Estados escalares PID (`integral`, `filtered_derivative`, `prev_error`, `prev_measurement`, `last_dt_valid`, `last_aw_alpha`, flags de ciclo de vida e identificador/estado de tracking externo).
   - Ponteiro para buffer externo `pidr_resonator_state_t *res_states` (capacidade $\ge N$; `NULL` se $N = 0$).
   - Diagnósticos escalares do último commit + ponteiro opcional `float *diag_res_outputs` fornecido pela aplicação.
3. **`pidr_workspace_t` (Workspace — Scratchpad Transacional)**:
   - Buffers temporários `pidr_resonator_state_t *candidate_states` e `float *candidate_outputs` (capacidade $\ge N$; não exigido quando $N = 0$).

### 3.3. Organização Planejada dos Arquivos e Posicionamento em Memória

| Camada | Arquivos | Região Alvo (quando relocação ativa) |
|---|---|---|
| API Pública | `include/embedded_pidr.h` | — |
| Preparação / Ciclo de Vida | `src/pidr_prepare.c`, `src/pidr_lifecycle.c`, `src/pidr_diagnostics.c` | Flash (não relocados) |
| Caminho Crítico RT | `src/pidr_update.c`, `src/pidr_pid_core.c`, `src/pidr_resonator_core.c`, `src/pidr_anti_windup.c` | IRAM (ESP-IDF) / ITCM (STM32H7) / CCM SRAM (STM32G474) / SRAM (genérico) |
| Integração ESP-IDF | `CMakeLists.txt`, `Kconfig`, `idf_component.yml`, `esp_idf/linker.lf` | Externa ao núcleo |
| Integração Zephyr | `zephyr/module.yml`, `zephyr/CMakeLists.txt`, `zephyr/Kconfig` | Externa ao núcleo |

A arquitetura detalhada da API e das estruturas será fechada e validada na **Fase 2**.
