# AGENTS.md — Instruções Permanentes para Agentes de IA no Repositório `embedded_pidr`

## 1. Objetivo do Projeto

O `embedded_pidr` é uma biblioteca autônoma, portátil e otimizada em C99 puro para implementação de controladores digitais **Proporcionais, Integrais, Derivativos e Multirressonantes (PIDR)** com:

- Uma única ação proporcional comum;
- Saturação global única;
- Anti-windup interno centralizado (back-calculation com distribuição ponderada);
- Tracking externo para correção residual de atuador;
- Quantidade arbitrária de ressonadores (sem limite global fixo);
- Alocação de memória 100% controlada pela aplicação (zero alocação dinâmica interna);
- Integração nativa externa com CMake convencional, ESP-IDF (6.x+) e Zephyr RTOS (com foco prioritário em STM32G474, STM32H7, ESP32, ESP32-S3 e ESP32-P4).

O projeto unifica e evolui os três componentes de referência obrigatórios (que **nunca** devem ser modificados):

- `esp_pid` (`6f0e5092a8a86089511c4040ce7396d34c43cef6`)
- `esp_pr` (`9203077344b0701a07ee18d96d42019bb94763fe`) — referência histórica anterior: `107f4ce1235d4288ef7a1481a50dd1f30e7a081f`
- `esp_anti_windup` (`ba7b730507b0d64069be29a1cc1d0da25bb3f2b8`) — referência histórica anterior: `e972cff0d570b472e7a00ad893f3d85274dfae59`

---

## 2. Protocolo Obrigatório de Início de Sessão

**Não presumir que o contexto de conversas anteriores esteja disponível.**

Ao iniciar qualquer sessão de trabalho neste repositório, o agente DEVE executar os seguintes passos **antes** de modificar qualquer arquivo:

1. Ler este arquivo (`AGENTS.md`);
2. Ler `docs/development/CURRENT_STATE.md`;
3. Ler `docs/development/REQUIREMENTS.md`;
4. Ler `docs/development/ARCHITECTURE.md`;
5. Ler `docs/development/ROADMAP.md`;
6. Ler as decisões relevantes em `docs/development/DECISIONS.md`;
7. Ler `docs/development/PROGRESS.md`;
8. Verificar o estado do repositório (`git status`, `git log -n 5`);
9. Identificar a fase atual e eventuais decisões pendentes de aprovação;
10. Continuar estritamente a partir do ponto registrado, sem pular fases.

---

## 3. Princípios Arquiteturais e Restrições Obrigatórias

### 3.1. Independência Completa de Frameworks no Núcleo

Os arquivos `.c` e cabeçalhos públicos do núcleo (`include/`, `src/`) DEVEM ser C99 estrito e **NÃO PODEM** conter:

- Dependências de ESP-IDF (`esp_err.h`, `esp_attr.h`, `sdkconfig.h`), Zephyr (`<zephyr/...>`), FreeRTOS, HAL, CMSIS, SO, periféricos ou timers;
- Diretivas condicionais de plataforma/framework (`#ifdef ESP_PLATFORM`, `#ifdef __ZEPHYR__`);
- Atributos específicos de compilador ou seção de memória (`IRAM_ATTR`, `__ramfunc`, `PIDR_CODE_ATTR`, `__attribute__((section(...)))`);
- Alocação dinâmica interna (`malloc`, `calloc`, `realloc`, `free`, `alloca`) ou VLAs no caminho crítico;
- Dependência de compilação sobre `esp_pid`, `esp_pr` ou `esp_anti_windup`.

Toda integração com frameworks e posicionamento em memória (IRAM, CCM SRAM, ITCM, SRAM) DEVE ocorrer **externamente** ao núcleo via CMake, Kconfig, ESP-IDF linker script fragments (`esp_idf/linker.lf`) e Zephyr code relocation (`zephyr_code_relocate()`).

### 3.2. Preservação da Precisão Numérica dos Ressonadores (Requisito Crítico)

- **NUNCA** substituir o núcleo ressonante SOGI-Tustin por biquad convencional, Forma Direta I ou Forma Direta II.
- Preservar diretamente a **realização numérica incremental SOGI-Tustin** já existente em `esp_pr` (`9203077`): coeficientes `(k1, k2, ke, g, cp, cq, track_p, track_q)`, prewarping individual por ramo (`g = tan(pi * f / fs)`), estados escalonados `(p, q)` atualizados via `dp = fmaf(k1, p_prev, fmaf(k2, q_prev, ke * input))`, `p_new = p_prev + dp`, `q_new = fmaf(g, p_new + p_prev, q_prev)`, compensação de fase opcional (`u = fmaf(cp, p_new, cq * q_new)` com `cp = cos(phi)`, `cq = -sin(phi)`) e caminhos especializados sem/com fase e fast-path quando `correction == 0.0f`.
- **NÃO** reinventar o algoritmo nem alterar a ordem das operações matemáticas sem justificativa formal.
- Executar toda preparação de coeficientes e funções transcendentais (`tan`, `sin`, `cos`, `expm1`) exclusivamente em `double` fora do caminho periódico.
- Executar a validação estrita de estabilidade de Jury **após** a quantização para `float`, diretamente sobre `(k1, k2, g)`: `g*k2 - k1 > 0`, `-2*g*k2 > 0`, `4 + 2*k1 > 0`.
- Executar o caminho crítico periódico em `float`, sem divisões desnecessárias, sem transcendentais e sem conversões implícitas para `double`.
- **NUNCA** habilitar `-ffast-math` ou `-Ofast`, pois invalidam verificações de `NaN`/`Inf` e alteram garantias numéricas.
- Qualquer mudança matemática ou na representação numérica exige: justificativa matemática, comparação com referência em `double` e com os componentes originais, testes de precisão/estabilidade/regressão, benchmark e novo ADR em `DECISIONS.md`.

### 3.3. Memória, Limites e Garantias Transacionais

- **Proibido limite global fixo de ressonadores** (como `MAX_RESONATORS = 16`). Usar `size_t` para contagens, capacidades e índices.
- Separar explicitamente **Modelo (imutável e compartilhável)**, **Instância (estados mutáveis independentes)** e **Workspace (buffers temporários para atomicidade transacional)**.
- Configurações sem ressonadores (`resonator_count == 0`, modo PID puro) NÃO devem exigir buffers, workspace ou laços ressonantes.
- Garantir **atomicidade transacional**: falhas de validação ou overflow numérico (`NaN`/`Inf`) durante `prepare`, `update` ou `apply_tracking` NÃO podem deixar estado parcialmente mutado nem resetar silenciosamente o controlador.

---

## 4. Convenções de Código

- Padrão: **C99** (`-std=c99 -Wall -Wextra -Wpedantic`).
- Cabeçalhos públicos devem possuir guardas de inclusão e bloco `extern "C"` para compatibilidade com C++.
- Prefixo público consistente: `pidr_` para funções, `pidr_*_t` para tipos, `PIDR_*` para enums/macros.
- Separação física de arquivos entre preparação (Flash: `pidr_prepare.c`, `pidr_lifecycle.c`, `pidr_diagnostics.c`) e caminho crítico de tempo real (relocável para IRAM/ITCM/CCM: `pidr_update.c`, `pidr_pid_core.c`, `pidr_resonator_core.c`, `pidr_anti_windup.c`).
- Códigos de erro próprios (`pidr_err_t`), independentes de `esp_err_t` ou `errno`.
- Não alterar os três repositórios de referência originais em nenhuma circunstância.

---

## 5. Procedimento de Desenvolvimento e Testes

1. Trabalhar **uma fase por vez** conforme `docs/development/ROADMAP.md`.
2. Não avançar de fase com falhas numéricas, arquiteturais ou critérios de aceitação não verificados.
3. Compilar e executar testes no host antes de encerrar cada fase (a partir da Fase 1):
   ```sh
   cmake -S . -B build -DPIDR_BUILD_TESTS=ON
   cmake --build build
   ctest --test-dir build --output-on-failure
   ```
   E com sanitizers (`-fsanitize=address,undefined`) quando aplicável.
4. Criar commits Git pequenos, coerentes e descritivos, separando alterações matemáticas, estruturais, de API e de integração de frameworks.
5. **Nunca** realizar operações destrutivas no histórico Git nem fazer `git push` sem autorização explícita do usuário.

---

## 6. Procedimento de Atualização da Documentação

Ao final de cada sessão ou alteração relevante:

- Atualizar `docs/development/CURRENT_STATE.md` com a última fase concluída, próxima fase pendente, commit de referência, decisões vigentes, resultados verificados, limitações, pendências e comandos reproduzíveis.
- Atualizar `docs/development/PROGRESS.md` com data, fase, arquivos alterados, comandos executados, resultados reais de testes (distinguindo claramente: *aprovado*, *reprovado*, *não executado*, *indisponível no ambiente*), limitações, pendências, próximo passo e hash do commit.
- Atualizar `docs/development/ROADMAP.md` distinguindo **Concluído** (implementado) de **Validado** (verificado com evidência).
- Registrar toda decisão arquitetural relevante em `docs/development/DECISIONS.md` com novo `ADR-NNN` (nunca sobrescrever ADRs antigos; superceder com novo ADR).
- Manter `docs/development/ARCHITECTURE.md` sincronizado apenas com o que está projetado/implementado (distinguindo claramente status *Planejado* vs *Implementado*).
- **Nunca** fabricar resultados de testes ou benchmarks, nem declarar validação física em hardware quando esta não ocorreu (`ADR-020`: a primeira versão pública é concluída independentemente de hardware físico, ficando medições físicas e otimizações dependentes de hardware para a futura Fase 12).
