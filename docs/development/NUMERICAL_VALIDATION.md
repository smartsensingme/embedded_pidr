# Validação Numérica e Tolerâncias de Referência — `embedded_pidr`

Este documento registra as referências matemáticas/numéricas, as tolerâncias fundamentadas por categoria de teste e os resultados experimentais medidos na **Fase 1** sobre os componentes de referência fixados (`esp_pid` `6f0e509`, `esp_pr` `9203077`, `esp_anti_windup` `ba7b730`).

---

## 1. Modelos de Referência Estabelecidos

| Referência | Implementação | Precisão | Papel nos Testes |
|---|---|---|---|
| **Ref A** | `esp_pr` (`9203077`) não modificado | `float` (preparação `double`) | Referência obrigatória de regressão para o núcleo ressonante incremental SOGI-Tustin (`k1, k2, ke, g, cp, cq, track_p, track_q`, `fmaf()`, fase, Jury, fast-path). |
| **Ref B** | `ref_sogi_inc_double_t` (`tests/references/ref_models.c`) | `double` (`fma()`) | Mesmas equações incrementais da Ref A em 64 bits; isola erros de quantização de coeficientes, arredondamento de estados e acumulação em `float`. |
| **Ref C** | `ref_sogi_tf_double_t` (`tests/references/ref_models.c`) | `double` (Direct-Form I) | Modelo matemático independente derivado diretamente de $R(s) = \frac{2 K_r \omega_c (s\cos\phi - \omega_0\sin\phi)}{s^2 + 2\omega_c s + \omega_0^2}$ via Tustin com prewarping ($b_0, b_1, b_2, a_1, a_2$). Valida a correção matemática da forma incremental. |
| **Ref PIDR+AW** | `ref_pidr_double_t` (`tests/references/ref_models.c`) | `double` | Modelo independente da arquitetura unificada aprovada (`ADR-002`, `ADR-003`, `ADR-004`, `ADR-006`) com anti-windup exponencial pós-amostra e tracking externo por residual. |

---

## 2. Tolerâncias Fundamentadas por Categoria

Não é utilizada uma tolerância global única. Cada categoria adota limites derivados da aritmética IEEE 754 e do condicionamento do problema:

| Categoria de Teste | Métrica | Tolerância Adotada | Justificativa Técnica |
|---|---|---|---|
| Coeficientes preparados (`k1, k2, g, cp, cq`) | Diferença absoluta (`float` vs `(float)double`) | $\le 1\text{ ULP}$ ($\le 10^{-7}$ para valores $O(1)$) | Ambos os cálculos ocorrem em `double` antes do cast final para `float`. |
| Coeficiente escalonado `ke` | Diferença absoluta | $\le 10^{-5}$ (relativa $\le 1\text{ ULP}$) | `ke` escala proporcionalmente a $K_r$ (ex.: $K_r \sim 500 \Rightarrow 1\text{ ULP} \sim 10^{-5}$). |
| Paridade interna vs externa (`esp_pid` / `esp_pr`) | Diferença absoluta em saída e estados | $\le 10^{-6}$ (saída), $\le 10^{-5}$ (estados acumulados) | Mesma aritmética `float`; pequenas diferenças surgem apenas da ordem de FMA / soma. |
| **Ref B vs Ref C** (validação matemática `double`) | Erro RMS relativo (regime bem condicionado $f_s/f_0 \le 10^4$) | $\le 10^{-6}$ (observado: $10^{-13}$ a $10^{-9}$) | Equivalência algébrica exata; diferença limitada apenas pelo condicionamento de Direct-Form I em `double` ($\epsilon_{\text{double}} / g^2$). |
| **Ref B vs Ref C** (extremo $f_s/f_0 = 10^5$) | Erro RMS relativo | $\le 5\times 10^{-5}$ (observado: até $1.19\times 10^{-6}$) | A $f_s/f_0 = 10^5$, $g^2 \approx 10^{-9}$ faz o próprio Direct-Form I em `double` perder ~10 dígitos significativos. |
| **Ref A (`float`) vs Ref B (`double`)** — faixa nominal ($10\text{–}50\text{ kHz} / 60\text{ Hz}$) | Erro RMS relativo / Ganho / Fase | $\le 5\times 10^{-3}$ RMS / $\le 0.5\%$ ganho / $\le 0.5^\circ$ fase (observado: $\le 1.1\times 10^{-6}$, $\le 0.0001\%$, $\le 0.0000^\circ$) | Margem segura sobre erro de arredondamento acumulado em `float` ao longo de $8\tau + 10$ ciclos. |
| **Ref A (`float`) vs Ref B (`double`)** — alta taxa ($100\text{ kHz} / 60\text{ Hz}$, $Q \le 100$) | Erro RMS relativo / Ganho / Fase | $\le 5\times 10^{-2}$ RMS / $\le 5\%$ ganho / $\le 3^\circ$ fase (observado: $\le 3.2\times 10^{-6}$, $\le 0.0003\%$, $\le 0.0001^\circ$) | Acomoda crescimento de $f_s/f_0$ e $Q$ elevado mantendo detecção imediata de regressões algorítmicas. |
| PID não saturado (`esp_pid` vs `double`) | Erro absoluto | $\le 10^{-4}$ (observado: $\le 2\times 10^{-5}$) | Acúmulo de integração retangular e filtro derivativo em `float` sobre 400–500 amostras. |
| Anti-windup `esp_pid` (Euler) vs `embedded_pidr` (exponencial pós-amostra) | Diferença esperada no integrador | Distinta de zero e limitada a $O(T_s/T_t)$ (observado: $5.36\times 10^{-2}$ para $T_s/T_t = 0.05$) | Diferença deliberada aprovada em `ADR-002`; nunca tratada como regressão nem usada para mascarar erros em P/I/D não saturado. |
| Composição `esp_pid + esp_pr + esp_anti_windup` vs `ref_pidr_double_t` | Erro absoluto (saída aplicada / solicitada / integrador) | $\le 10^{-4}$ aplicada, $\le 5\times 10^{-4}$ solicitada e $I$ (observado: $\le 2.5\times 10^{-5}$) | Valida paridade exata da convenção temporal pós-amostra entre a composição original e a arquitetura unificada. |

---

## 3. Resultados Medidos — Suíte Numérica Prolongada (`PIDR_BUILD_LONG_TESTS=ON`)

Ambiente: macOS arm64, AppleClang 21.0.0, `-std=c99 -O3` (sem `-ffast-math`). Duração escalada por $\tau = 1/(2\pi f_c)$ (mínimo $8\tau$ de acomodação + 10 ciclos exatos de demodulação em quadratura, até 2.500.000 amostras):

| Caso | $f_s$ (Hz) | $f_0$ (Hz) | $f_c$ (Hz) | $Q$ | $\phi$ (rad) | Amostras | `relRMS(A,B)` | `relRMS(B,C)` | Erro Ganho | Erro Fase ($^\circ$) | Erro Médio Abs |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `10k_60Hz_Q15_nophase` | 10000 | 60 | 2.00 | 15.0 | 0.00 | 8183 | `8.63e-07` | `3.27e-12` | 0.0000% | 0.0000 | `5.45e-05` |
| `10k_60Hz_Q15_phase30` | 10000 | 60 | 2.00 | 15.0 | 0.52 | 8183 | `8.48e-07` | `3.32e-12` | 0.0000% | 0.0000 | `5.34e-05` |
| `20k_60Hz_Q15_nophase` | 20000 | 60 | 2.00 | 15.0 | 0.00 | 16317 | `5.41e-07` | `7.08e-13` | 0.0000% | 0.0000 | `3.23e-05` |
| `20k_60Hz_Q15_phase45` | 20000 | 60 | 2.00 | 15.0 | 0.79 | 16317 | `5.50e-07` | `6.15e-13` | 0.0000% | 0.0000 | `3.25e-05` |
| `50k_60Hz_Q15_nophase` | 50000 | 60 | 2.00 | 15.0 | 0.00 | 40817 | `8.32e-07` | `1.73e-11` | 0.0000% | 0.0000 | `4.49e-05` |
| `50k_60Hz_Q15_phase30` | 50000 | 60 | 2.00 | 15.0 | 0.52 | 40817 | `8.36e-07` | `1.70e-11` | 0.0000% | 0.0000 | `4.52e-05` |
| `100k_60Hz_Q15_nophase` | 100000 | 60 | 2.00 | 15.0 | 0.00 | 81683 | `2.22e-06` | `1.19e-10` | 0.0002% | 0.0001 | `1.38e-04` |
| `100k_60Hz_Q15_phase30` | 100000 | 60 | 2.00 | 15.0 | 0.52 | 81683 | `2.25e-06` | `1.18e-10` | 0.0002% | 0.0001 | `1.39e-04` |
| `100k_60Hz_Q100_highKr` | 100000 | 60 | 0.30 | 100.0 | 0.00 | 441755 | `3.20e-06` | `1.07e-09` | 0.0003% | 0.0001 | `1.94e-03` |
| `100k_10Hz_Q10_nophase` | 100000 | 10 | 0.50 | 10.0 | 0.00 | 360000 | `5.83e-06` | `2.87e-10` | 0.0000% | 0.0002 | `1.69e-04` |
| `100k_10Hz_Q10_phase30` | 100000 | 10 | 0.50 | 10.0 | 0.52 | 360000 | `5.93e-06` | `3.01e-10` | 0.0000% | 0.0002 | `1.71e-04` |
| `100k_1Hz_Q5_nophase` | 100000 | 1 | 0.10 | 5.0 | 0.00 | 2300000 | `5.28e-06` | `1.31e-07` | 0.0004% | 0.0001 | `5.73e-05` |
| `100k_1Hz_Q50_extreme` | 100000 | 1 | 0.01 | 50.0 | 0.00 | 2500000 | `4.52e-06` | `6.30e-09` | 0.0004% | 0.0002 | `4.44e-05` |
| `100k_1Hz_Q5000_ultra` | 100000 | 1 | 0.0001 | 5000.0 | 0.00 | 2500000 | `2.51e-06` | `1.19e-06` | 0.0001% | 0.0001 | `4.56e-07` |
| `100k_1Hz_Q50000_jury` | 100000 | 1 | 1e-5 | 50000.0 | 0.00 | 2500000 | `4.49e-06` | `7.13e-07` | 0.0003% | 0.0002 | `8.29e-08` |
| `100k_1Hz_fc1e-13_rej` | 100000 | 1 | 1e-13 | $5\times 10^{12}$ | 0.00 | — | `JURY_REJECTED` | — | — | — | — |

---

## 4. Limitações Numéricas Efetivamente Identificadas

1. **Superioridade comprovada da forma incremental sobre Direct-Form I (biquad)**:
   - A $100\text{ kHz} / 1\text{ Hz}$ com $Q = 5000$, a realização incremental em **`float` de 32 bits** (Ref A) alcançou erro RMS relativo de `2.51e-06` frente à Ref B em `double`, praticamente empatando com o erro de `1.19e-06` que o **Direct-Form I em `double` de 64 bits** (Ref C) sofre por cancelamento catastrófico em $a_1 \approx -2 + O(g^2)$. Em `float`, um biquad convencional colapsaria completamente nesse regime.
2. **Fronteira física de estabilidade de Jury em `float`**:
   - Para $f_s = 100\text{ kHz}$ e $f_0 = 1\text{ Hz}$, o amortecimento adimensional $c = 2(f_c/f_0)g$ cai abaixo da resolução de `float` relativa a $g^2$ quando $c/g^2 \lesssim \epsilon_{\text{float}}/2 \approx 6\times 10^{-8}$ ($f_c \le 10^{-13}\text{ Hz}$). Nesse ponto, `k1` arredonda para $-2g^2/d$, resultando em $g k_2 - k_1 \le 0$ e rejeição segura por `esp_pr_prepare()`.
3. **Resolução finita dos estados `(p, q)` em `float`**:
   - Embora os coeficientes incrementais preservem 24 bits de mantissa, a soma `p_new = p_prev + dp` e `q_new = fmaf(g, p_new + p_prev, q_prev)` continua limitada à mantissa de 24 bits dos estados (`~6e-6` RMS em 2,5 milhões de amostras a $f_s/f_0 = 10^5$).
4. **Regime DC com ganhos ressonantes muito elevados**:
   - Confirmado pelo teste upstream `ref_upstream_esp_pr` (`0 Hz: relative RMS error 0.001675`), onde ganhos $K_r = 60{,}000$ amplificam pequeno vazamento DC residual de arredondamento `float` (~0.17% da resposta proporcional DC).

---

## 5. Revisão de Tolerâncias: Validação Matemática vs Regressão Numérica (Fase 2)

A partir da Fase 2, os testes distinguem formalmente duas categorias independentes de critério:

### 5.1. Validação Matemática (`float` vs modelos `double` independentes)
- **Objetivo**: Avaliar a proximidade entre a execução em precisão simples e os modelos matemáticos independentes (Ref B, Ref C, resposta analítica em frequência).
- **Critério**: Tolerâncias dependentes do regime numérico ($f_s/f_0$, $Q$, $K_r$, duração). Os valores da Seção 2 permanecem válidos para esta categoria.

### 5.2. Regressão Numérica (`embedded_pidr` vs `esp_pr` `9203077` / `esp_pid` `6f0e509`)
- **Objetivo**: Garantir que o `embedded_pidr` não introduza **nenhuma degradação numérica** frente às implementações de referência quando configurado de forma equivalente.
- **Critério (substancialmente mais rigoroso)**:
  - **Coeficientes preparados (`k1, k2, ke, g, cp, cq, track_p, track_q`)**: equivalência **bit a bit (0 ULP)** no mesmo compilador/arquitetura, ou $\le 1\text{ ULP}$ entre compiladores distintos.
  - **Modo PR equivalente (`embedded_pidr` vs `esp_pr` `9203077`)**: equivalência **bit a bit (0 ULP)** quando compilado com as mesmas flags e FMA; ou margem estrita baseada no erro real medido da Ref A ($\le 2\times$ o erro observado de `esp_pr`, ex.: $\le 2\times 10^{-6}$ RMS para $10\text{–}50\text{ kHz}/60\text{ Hz}$ e $\le 1\times 10^{-5}$ RMS para $100\text{ kHz}/60\text{ Hz}$), nunca tolerando degradação oculta dentro de folgas genéricas de validação matemática.
  - **Modo PID não saturado (`embedded_pidr` vs `esp_pid` `6f0e509`)**: equivalência $\le 4\text{ ULP}$ (ou $\le 1\times 10^{-6}$ relativo) em saídas e estados.

---

## 6. Análise Metodológica dos Testes Extremos de Regime Permanente

Na Seção 3, os casos extremos a $f_s = 100\text{ kHz}$ e $f_0 = 1\text{ Hz}$ com $Q = 5000$ ($f_c = 10^{-4}\text{ Hz}$) e $Q = 50000$ ($f_c = 10^{-5}\text{ Hz}$) executaram 2.500.000 amostras, equivalentes a apenas **25 segundos** de tempo simulado.

Como a constante de tempo da envoltória de um ressonador amortecido é:

$$\tau = \frac{1}{2\pi f_c} = \frac{Q}{\pi f_r}$$

para $f_r = 1\text{ Hz}$ e $Q = 5000$, tem-se $\tau \approx 1591{,}55\text{ s}$ (e para $Q = 50000$, $\tau \approx 15915{,}5\text{ s}$). Portanto, 25 s correspondem a apenas $0{,}0157\tau$: **a simulação a partir de estados nulos permanece integralmente em regime transitório**, e as medições de `gainErr%` e `phErr_d` nesses dois casos **não devem ser classificadas como medições de regime permanente**.

### Metodologia Corrigida para Fases Posteriores (Fases 4 e 7)

Em vez de exigir centenas de milhões de amostras para casos de $Q$ extremo, a validação de regime estacionário adotará:
1. **Avaliação direta da resposta em frequência discreta dos coeficientes quantizados em `float`**: calcular $H_{\text{float}}(e^{j\omega T_s})$ diretamente a partir da matriz incremental quantizada $(k_1, k_2, k_e, g, c_p, c_q)$ em aritmética de precisão dupla/elevada — custo $O(1)$, exato para qualquer $Q$.
2. **Inicialização dos estados em regime permanente**: inicializar $(p[0], q[0])$ no estado estacionário fasorial analítico para a frequência de excitação e simular alguns ciclos para medir deriva/erro estacionário em `float`.
3. **Separação explícita entre testes transitórios e estacionários**: somente classificar como "regime permanente" ensaios cuja acomodação efetiva satisfaça $t_{\text{settle}} \ge 8\tau$ (ou com inicialização estacionária).
4. **Referência opcional de precisão arbitrária (melhoria futura)**: utilizar script Python auxiliar com `mpmath` (ex.: 50–100 dígitos decimais) exclusivamente no ambiente de validação para arbitrar divergências entre Ref B (`double` incremental) e Ref C (`double` Direct-Form I) em regimes extremos ($f_s/f_0 \ge 10^5$), sem qualquer dependência no núcleo C99.

---

## 7. Resultados de Regressão Estrita e Regime Permanente — Fase 4 (`embedded_pidr` vs `esp_pr` `9203077`)

### 7.1. Regressão Estrita (`test_phase4_pr_regression`, 4 ramos harmônicos 1/3/5/7 a 14,4 kHz, 4800 amostras)

| Modo | Coeficientes (8 campos) | Estados `(p, q)` | Contribuições individuais | Saída total (`kp*e + sum(r_i)`) |
|---|---|---|---|---|
| Sem fase (`phase=0`) | **0 ULP** (bit a bit) | **0 ULP** (bit a bit) | **0 ULP** (bit a bit) | `1.29e-07` rel (`6.10e-05` abs) |
| Com fase (`phase=1`) | **0 ULP** (bit a bit) | **0 ULP** (bit a bit) | **0 ULP** (bit a bit) | `6.43e-08` rel (`3.05e-05` abs) |

*(A pequena diferença na saída total decorre exclusivamente da associatividade de soma: `u_p + (r0 + r1 + r2 + r3)` no núcleo desacoplado vs `(((u_p + r0) + r1) + r2) + r3` no `esp_pr`.)*

### 7.2. Validação Estacionária Real e Resposta em Frequência dos Coeficientes Quantizados

Avaliação direta de $H_{\text{float}}(e^{j\omega_0 T_s})$ sobre os coeficientes incrementais quantizados `(k1, k2, ke, g, cp, cq)` combinada com inicialização fasorial em regime permanente e simulação de 3 ciclos completos em `float`:

| Caso | `H_gainErr%` | `H_phErr_d` | `SS_relRMS(A,B)` | `SS_gainErr%` | `SS_phErr_d` |
|---|---:|---:|---:|---:|---:|
| `10k_60Hz_Q15` | 0.00000% | 0.00004° | `3.291e-07` | 0.00003% | 0.00000° |
| `20k_60Hz_Q15_ph30` | 0.00001% | 0.00002° | `8.643e-07` | 0.00007% | 0.00001° |
| `50k_60Hz_Q15` | 0.00000% | 0.00003° | `5.229e-07` | 0.00001% | 0.00003° |
| `100k_60Hz_Q15_ph30` | 0.00001% | 0.00005° | `1.003e-06` | 0.00000% | 0.00005° |
| `100k_10Hz_Q10` | 0.00000% | 0.00001° | `1.197e-06` | 0.00002% | 0.00005° |
| `100k_1Hz_Q5` | 0.00000% | 0.00000° | `4.555e-06` | 0.00019% | 0.00022° |
| `100k_1Hz_Q5000_ss` ($\tau \approx 1591{,}5\text{ s}$) | 0.00000% | 0.00679° | `7.927e-06` | 0.00060% | 0.00019° |


---

## 7. Validação Numérica da Fase 6B — Anti-Windup Interno Centralizado (2026-12-04)

Executada via `test_phase6b_anti_windup` e `test_phase6b_aw_regression` (20.527 verificações) em Release, Debug e ASan+UBSan:

| Cenário de Regressão | Passos Saturados | Erro Máximo de Estado | Erro Máximo de Saída | Observação |
|---|---:|---:|---:|---|
| PR vs `esp_pr` (`9203077`), sem fase | 1.402 | `5.72e-06` | `4.77e-06` | `0 ULP` nos 8 coeficientes (`k1..track_q`) e `aw_alpha` |
| PR vs `esp_pr` (`9203077`), com fase | 1.402 | `5.72e-06` | `7.15e-06` | `0 ULP` nos 8 coeficientes (`k1..track_q`) e `aw_alpha` |
| PID `EULER_LEGACY` fixo vs `esp_pid` (`6f0e509`) | 800 | `1.43e-06` | `0.00e+00` | Preserva recomposição na mesma amostra |
| PID `EULER_LEGACY` variável (incl. $\Delta t > T_t$) | 200 | `0 ULP` | `0 ULP` | Equivalência bit a bit com `esp_pid` |
| PID `EXPONENTIAL` vs `esp_pid` | 200 | `5.08e-01` | — | Diferença esperada entre $1-e^{-T_s/T_t}$ e $T_s/T_t$ |
| PIDR vs composição `1:1` (`AUTO`), sem fase | 1.387 | `I: 4.29e-06`, `R: 9.54e-06` | `9.06e-06` | vs `ref_pidr_double_t`: `1.29e-05` |
| PIDR vs composição `1:1` (`AUTO`), com fase | 1.339 | `I: 3.81e-06`, `R: 1.14e-05` | `1.05e-05` | vs `ref_pidr_double_t`: `6.95e-06` |
| PIDR vs composição `1:3` (`EXPLICIT`), sem fase | 1.370 | `I: 1.73e-06`, `R: 5.72e-06` | `4.29e-06` | vs `ref_pidr_double_t`: `6.92e-06` |
| PIDR vs composição `1:3` (`EXPLICIT`), com fase | 1.316 | `I: 1.43e-06`, `R: 1.53e-05` | `7.15e-06` | vs `ref_pidr_double_t`: `7.24e-06` |
| Identidade de distribuição em `float` ($N=3$, 2 décadas $K_r$) | 178 | $\max\|(\Delta I + \sum \Delta u_{R,j}) - \delta\| = 8{,}494\times 10^{-6}$ | rel `3.891e-04` | Limitado pelo piso de arredondamento ULP dos estados em `float` |


---

## 8. Validação Numérica da Fase 6C — Tracking Externo (2026-12-04)

Executada via `test_phase6c_external_tracking` (384 verificações) e `test_phase6c_tracking_regression` em Release, Debug e ASan+UBSan:

| Cenário | Passos Dupla Sat. | 2-Etapas vs 1-Etapa (`I` / `R`) | 2-Etapas vs `double` (`I` / `R`) |
|---|---:|---|---|
| `PID_fixed` | 313 | `3.58e-07` / `0.00e+00` | `9.69e-07` / `0.00e+00` |
| `PR_no_phase` | 1.041 | `0.00e+00` / `4.01e-05` | `0.00e+00` / `4.99e-05` |
| `PR_phase` | 1.004 | `0.00e+00` / `7.25e-05` | `0.00e+00` / `6.96e-05` |
| `PIDR_no_ph` | 1.083 | `2.57e-05` / `9.92e-05` | `2.72e-05` / `9.69e-05` |
| `PIDR_phase` | 1.057 | `5.72e-05` / `2.44e-04` | `5.49e-05` / `2.29e-04` |

- **Regressão vs `esp_pr` (`9203077`, `esp_pr_apply_tracking`)**: sem fase `max_state = 3.81e-06`, `max_out = 5.72e-06`; com fase `max_state = 4.77e-06`, `max_out = 7.63e-06`.
- **Simulações preliminares em malha fechada (saturação interna $\pm 10$, atuador externo dinâmico $\pm 3{,}2 / \pm 2{,}2$, saturação prolongada e reversão de referência)**:
  - Planta 1ª ordem: sem tracking (`ISE = 1.0562`, `max|I| = 11.38`) vs com tracking (`ISE = 0.7941`, `max|I| = 4.92`, **-25% ISE, -57% `max|I`**).
  - Planta 2ª ordem: sem tracking (`ISE = 1.1012`, `max|I| = 11.53`) vs com tracking (`ISE = 0.9781`, `max|I| = 5.11`, **-11% ISE, -56% `max|I`**).


---

## 9. Validação Numérica Prolongada da Fase 6D (2026-12-04)

- Executada análise prolongada de 10.000 passos (60 ciclos a 60 Hz) em `test_phase6d_openloop_precision.c`:
  - `PIDR_phase` ($\max|x_{ref}| = 47{,}77$): erro 2-etapas vs 1-etapa $\max = 2{,}63\times 10^{-4}$, `NRMSE = 1.91e-06`, janela inicial/final `2.44e-4 / 2.52e-4`; vs `double`: $\max = 2{,}41\times 10^{-4}$, `NRMSE = 1.85e-06`, janela inicial/final `2.29e-4 / 2.38e-4` (**zero deriva sistemática**).
- Recuperação de rejeição harmônica (DFT exata de 6 ciclos a 6000 Hz em `test_phase6d_closed_loop.c`): após saturação prolongada assimétrica + colapso dinâmico do atuador, todas as componentes 60/180/300/420 Hz recuperaram atenuação $> 97\%$ (`H60 = 0.0076`, `H180 = 0.0040`, `H300 = 0.0018`, `H420 = 0.0008`).
- Detalhes completos em `docs/development/INTEGRATED_VALIDATION.md`.
