# Arquitetura do Projeto `embedded_pidr`

> **Status do Documento**: Fase 0 — Análise dos componentes de referência e arquitetura preliminar (*Planejado*). Nenhum código de produção do `embedded_pidr` foi implementado ainda.

---

## 1. Inventário e Análise dos Componentes de Referência

Os três repositórios de referência foram inspecionados integralmente em seus códigos-fonte (sem modificações):

| Componente | Commit de Referência | Versão | Licença | Dependências |
|---|---|---|---|---|
| `esp_pid` | `6f0e5092a8a86089511c4040ce7396d34c43cef6` | `0.2.0` | Sem arquivo `LICENSE` no repo | `esp_err.h`, `esp_attr.h` (`IRAM_ATTR`), `<math.h>` |
| `esp_pr` | `107f4ce1235d4288ef7a1481a50dd1f30e7a081f` | `0.2.0` | MIT (2026 Smart Sensing) | `esp_err.h`, `esp_attr.h` (`#ifdef ESP_PLATFORM`), `<math.h>` |
| `esp_anti_windup` | `e972cff0d570b472e7a00ad893f3d85274dfae59` | `0.2.0` | MIT (2026 Smart Sensing) | `esp_pid`, `esp_pr`, `esp_attr.h`, `sdkconfig.h`, `<math.h>` |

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
   - Recomposição final:
     $$v[k] = u_P[k] + I[k] + u_D[k], \quad u[k] = \operatorname{clamp}(v[k], u_{\min}, u_{\max})$$
6. **Atomicidade**: calcula sobre cópia local `esp_pid_state_t next = pid->state;` e faz commit somente após todas as verificações `isfinite()`.
7. **Tracking externo (API 0.2)**: desabilita back-calculation interno; `esp_pid_apply_tracking(pid, correction)` soma `correction` diretamente em `integral_term` e atualiza `unsaturated_output` e `output`; exige chamada exatamente uma vez por passo (`tracking_pending`).

### 1.2. Equações Efetivamente Encontradas em `esp_pr` (`107f4ce`)

1. **Modelo contínuo de cada ramo $i$**:
   $$R_i(s) = \frac{2 K_{r,i} \omega_{c,i} s}{s^2 + 2 \omega_{c,i} s + \omega_i^2}, \quad \omega_i = 2\pi f_i, \quad \omega_{c,i} = 2\pi f_{c,i}$$
   Realização em espaço de estados (unidades de saída):
   $$\dot{q}_i = \omega_i p_i, \quad \dot{p}_i = -\omega_i q_i - 2\omega_{c,i} p_i + 2\omega_{c,i} K_{r,i} e, \quad y_i = p_i$$
2. **Preparação em `double` (Tustin/trapezoidal com prewarping individual)**:
   $$r_i = \tan\!\left(\frac{\pi f_i}{f_s}\right), \quad v_i = \frac{2 f_{c,i}}{f_i} r_i, \quad d_i = 1 + v_i + r_i^2$$
   $$p_{e,i} = \frac{K_{r,i} v_i}{d_i}, \quad q_{e,i} = r_i p_{e,i}$$
   Coeficientes armazenados em `float` no `esp_pr` atual (**matriz direta**, não incremental):
   $$q_{q,i} = \frac{1 + v_i - r_i^2}{d_i}, \quad q_{p,i} = \frac{2 r_i}{d_i}, \quad p_{q,i} = -\frac{2 r_i}{d_i}, \quad p_{p,i} = \frac{1 - v_i - r_i^2}{d_i}$$
   $$\text{correction\_share}_i = \frac{K_{r,i}}{\sum_m K_{r,m}} \quad (\text{ou } 0 \text{ se } \sum K_r = 0)$$
3. **Verificação de estabilidade após quantização para `float`** (Jury estrito em `double`):
   $$\text{tr} = q_q + p_p, \quad \det = q_q p_p - q_p p_q$$
   $$1 - \det > 0 \land 1 - \text{tr} + \det > 0 \land 1 + \text{tr} + \det > 0$$
4. **Atualização periódica em `float`**:
   $$e[k] = r[k] - y[k], \quad u_{\text{in}}[k] = e[k] + e[k-1]$$
   $$q_i[k] = q_{q,i} q_i[k-1] + q_{p,i} p_i[k-1] + q_{e,i} u_{\text{in}}[k]$$
   $$p_i[k] = p_{q,i} q_i[k-1] + p_{p,i} p_i[k-1] + p_{e,i} u_{\text{in}}[k]$$
   $$v[k] = K_p e[k] + \sum_{i} p_i[k], \quad u[k] = \operatorname{clamp}(v[k], u_{\min}, u_{\max}), \quad \Delta u[k] = u[k] - v[k]$$
5. **Anti-windup pós-amostra**:
   $$\alpha_{aw} = -\operatorname{expm1}\!\left(-\frac{1}{f_s T_t}\right) \text{ (pré-calculado em double)}$$
   $$p_i[k] \leftarrow p_i[k] + \text{correction\_share}_i \cdot \alpha_{aw} \cdot \Delta u[k], \quad q_i[k] \text{ inalterado}$$
6. **Limitações atuais do `esp_pr`**:
   - Limite fixo `ESP_PR_MAX_RESONATORS = 16U` em modelo, estado, diagnósticos e arrays temporários na pilha;
   - Sem representação incremental (causa perda de mantissa em `qq`/`pp` quando $f_i \ll f_s$);
   - Sem compensação de fase;
   - Sem `fmaf()` explícito.

### 1.3. Equações e Contrato Encontrados em `esp_anti_windup` (`e972cff`)

- Coordena de 1 a 8 participantes (`ESP_ANTI_WINDUP_MAX_PARTICIPANTS = 8U`) dos tipos `esp_pid_t` e `esp_pr_t`, todos obrigatoriamente em modo `EXTERNAL` e com limites locais iguais aos do grupo.
- Normaliza pesos $w_i \ge 0$ uma única vez em `init`: $w_i \leftarrow w_i / \sum w_m$ (ou 0 se soma = 0). Rejeita peso $> 0$ para PID com $K_i = 0$ ou PR sem ganho ressonante.
- Pré-calcula $\alpha = -\operatorname{expm1f}(-dt_s / T_t)$ em `init`.
- Em `update`: chama `update_result` de cada participante, soma `requested_output`, satura uma única vez, calcula `correction = alpha * (applied - requested)`, e chama `apply_tracking(p, w_i * correction)` em cada participante.
- **Falha**: ao contrário de `esp_pid`/`esp_pr`, qualquer falha em `update` executa `esp_anti_windup_reset(group)` (zerando todos os participantes) e zera `*result`.

---

## 2. Divergências Identificadas entre Especificação e Código Original

| # | Tema | Código de Referência | Especificação (`instructions.md`) | Direção Proposta |
|---|---|---|---|---|
| D1 | Coeficientes dos ressonadores | `esp_pr` (`107f4ce`) usa matriz direta `qq, qp, pq, pp, qe, pe`, sem fase e sem `fmaf()`. | Seção 8 exige representação **incremental** SOGI-Tustin, `fmaf()` e suporte a compensação de fase (`cp, cq, track_p, track_q`). | Adotar representação incremental + `fmaf()` + fase opcional (**ADR-001** — pendente aprovação). |
| D2 | Fórmula de anti-windup no PID | `esp_pid` usa Euler linear `dt/Tt` e recompõe saída na mesma amostra. `esp_pr`/`esp_anti_windup` usam `-expm1(-Ts/Tt)` pós-amostra. | Seção 13.2 especifica `-expm1(-Ts/Tt)` pré-calculado e aplicação centralizada pós-amostra. | Usar `-expm1(-Ts/Tt)` pós-amostra no modo fixo; definir política do modo variável (**ADR-002** — pendente aprovação). |
| D3 | Semântica de `apply_tracking` | `esp_pid`/`esp_pr` v0.2 recebem incremento de estado já ponderado e exigem chamada obrigatória 1:1. | Seção 14 recebe `actual_output` do atuador e usa residual $\Delta u_{ext} = u_{actual} - u_{sat}$ sem duplicar correção interna. | Adotar semântica da Seção 14 com proteção contra chamadas repetidas (**ADR-003** — pendente aprovação). |
| D4 | Recuperação em caso de falha | `esp_anti_windup` faz reset total; `esp_pid`/`esp_pr` preservam estado anterior intacto. | Seção 15 exige atomicidade transacional preservando estado anterior, sem reset automático implícito. | Garantir rollback/commit atômico via workspace sem reset automático (**ADR-004**). |
| D5 | Licença de `esp_pid` | `esp_pid` não contém arquivo `LICENSE`; `esp_pr` e `esp_anti_windup` são MIT. | Seções 5 e 33 exigem preservação de licenças e atribuições. | Adotar MIT para `embedded_pidr` com atribuição aos três projetos de Smart Sensing (**ADR-005**). |

---

## 3. Arquitetura Preliminar do `embedded_pidr` (*Planejado*)

### 3.1. Formulação Matemática Unificada

Para uma amostra $k$ com entrada $e[k] = r[k] - y[k]$:

$$v[k] = u_P[k] + u_I[k] + u_D[k] + \sum_{j=0}^{N-1} u_{R,j}[k]$$
$$u[k] = \operatorname{clamp}(v[k], u_{\min}, u_{\max}), \quad \Delta u[k] = u[k] - v[k]$$

#### Formulação Incremental SOGI-Tustin (para cada ressonador $j$)

Partindo da discretização exata do `esp_pr` ($r = \tan(\pi f_j / f_s)$, $v = (2 f_{c,j} / f_j) r$, $d = 1 + v + r^2$):

$$\Delta q_q = -\frac{2 r^2}{d}, \quad q_p = \frac{2 r}{d}, \quad p_q = -\frac{2 r}{d}, \quad \Delta p_p = -\frac{2(v + r^2)}{d}$$
$$p_e = \frac{K_{r,j} v}{d}, \quad q_e = r p_e$$

Atualização incremental em `float` com `fmaf()` (preservando mantissa de $\Delta q_q$ e $\Delta p_p$):

$$q_j[k] = q_j[k-1] + \operatorname{fmaf}(\Delta q_q, q_j[k-1], \operatorname{fmaf}(q_p, p_j[k-1], q_e (e[k] + e[k-1])))$$
$$p_j[k] = p_j[k-1] + \operatorname{fmaf}(p_q, q_j[k-1], \operatorname{fmaf}(\Delta p_p, p_j[k-1], p_e (e[k] + e[k-1])))$$

Saída do ramo $j$:
- Sem compensação de fase ($\phi_j = 0$): $u_{R,j}[k] = p_j[k]$ (caminho otimizado, sem multiplicações adicionais).
- Com compensação de fase ($\phi_j \neq 0$): $c_p = \cos(\phi_j)$, $c_q = \sin(\phi_j)$, $u_{R,j}[k] = \operatorname{fmaf}(c_p, p_j[k], c_q \cdot q_j[k])$.

Estabilidade de Jury diretamente em termos incrementais (sem reconstruir $1 + \Delta$ antes da subtração):
- $1 - \det = -(\Delta q_q + \Delta p_p + \Delta q_q \Delta p_p - q_p p_q) > 0$
- $1 - \text{tr} + \det = \Delta q_q \Delta p_p - q_p p_q > 0$
- $1 + \text{tr} + \det = 4 + 2(\Delta q_q + \Delta p_p) + \Delta q_q \Delta p_p - q_p p_q > 0$

Correção de anti-windup / tracking para o ramo $j$ com parcela $\delta_j = w_{R,j} \cdot \alpha_{aw} \cdot \Delta u$:
- Sem fase: $p_j \leftarrow p_j + \delta_j$ ($q_j$ inalterado).
- Com fase: $p_j \leftarrow p_j + \text{track\_p}_j \cdot \delta_j$, $q_j \leftarrow q_j + \text{track\_q}_j \cdot \delta_j$, onde $\text{track\_p}_j = \cos(\phi_j)$, $\text{track\_q}_j = \sin(\phi_j)$, garantindo $\Delta u_{R,j} = (c_p \cos\phi_j + c_q \sin\phi_j)\delta_j = \delta_j$.

### 3.2. Três Entidades Fundamentais de Memória

1. **`pidr_model_t` (Modelo Preparado — Imutável e Compartilhável)**:
   - Contém parâmetros escalares pré-calculados (`kp`, `ki_ts`, `kd_inv_ts`, `d_alpha`, `output_min`, `output_max`, `aw_alpha`, `aw_weight_i`, flags de caminho especializado, `resonator_count`, `sample_rate_hz`, `timing_mode`).
   - Referencia buffer externo `pidr_resonator_coeff_t *coeffs` (capacidade $\ge N$; `NULL` se $N = 0$).
2. **`pidr_controller_t` (Instância do Controlador — Mutável e Independente)**:
   - Ponteiro `const pidr_model_t *model`.
   - Estados escalares PID (`integral`, `filtered_derivative`, `prev_error`, `prev_measurement`, flags de ciclo de vida e tracking).
   - Referencia buffer externo `pidr_resonator_state_t *res_states` (capacidade $\ge N$; `NULL` se $N = 0$).
   - Diagnósticos escalares do último commit + ponteiro opcional `float *diag_res_outputs` fornecido pela aplicação.
3. **`pidr_workspace_t` (Workspace — Scratchpad Transacional)**:
   - Referencia buffers temporários `pidr_resonator_state_t *candidate_states` e `float *candidate_outputs` (capacidade $\ge N$; `NULL` ou omitido se $N = 0$).
   - Pode ser vinculado à instância ou fornecido serialmente entre múltiplas instâncias.

### 3.3. Organização Planejada dos Arquivos e Posicionamento em Memória

| Camada | Arquivos | Região Alvo (quando relocação ativa) |
|---|---|---|
| API Pública | `include/embedded_pidr.h` | — |
| Preparação / Ciclo de Vida | `src/pidr_prepare.c`, `src/pidr_lifecycle.c`, `src/pidr_diagnostics.c` | Flash (não relocados) |
| Caminho Crítico RT | `src/pidr_update.c`, `src/pidr_pid_core.c`, `src/pidr_resonator_core.c`, `src/pidr_anti_windup.c` | IRAM (ESP-IDF) / ITCM (STM32H7) / CCM SRAM (STM32G474) / SRAM (genérico) |
| Integração ESP-IDF | `CMakeLists.txt`, `Kconfig`, `idf_component.yml`, `esp_idf/linker.lf` | Externa ao núcleo |
| Integração Zephyr | `zephyr/module.yml`, `zephyr/CMakeLists.txt`, `zephyr/Kconfig` | Externa ao núcleo |

### 3.4. Caminhos Especializados Planejados

Durante `pidr_prepare()`, uma enumeração `pidr_exec_path_t` (ou bitmask de capacidades) é determinada uma única vez:
- `PIDR_PATH_NONE` (nenhuma ação ativa $\Rightarrow v[k] = 0$, $u[k] = \operatorname{clamp}(0, u_{\min}, u_{\max})$)
- `PIDR_PATH_P`
- `PIDR_PATH_PI`
- `PIDR_PATH_PID` (cobre PD, D, I, PID — sem tocar em ponteiros/laços ressonantes)
- `PIDR_PATH_PR_NO_PHASE` / `PIDR_PATH_PR_PHASE` (sem cálculos I ou D)
- `PIDR_PATH_PIDR_NO_PHASE` / `PIDR_PATH_PIDR_PHASE` (ou laço separado por presença de fase)

A arquitetura detalhada da API e das estruturas será fechada e validada na **Fase 2**.
