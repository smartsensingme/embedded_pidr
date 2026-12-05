# Registro de Progresso — `embedded_pidr`

---

## Sessão 1 — 2026-12-04

- **Fase atual**: Fase 0 — Preparação e análise dos componentes originais
- **Objetivo da sessão**: Examinar o ambiente de desenvolvimento, inicializar o repositório, inspecionar integralmente os três repositórios de referência (`esp_pid`, `esp_pr`, `esp_anti_windup`) sem modificá-los, registrar commits e equações reais, identificar divergências e criar os seis arquivos de memória persistente do projeto.

### Ambiente de Desenvolvimento Observado

- **SO**: macOS (Apple Silicon / Darwin)
- **Compilador C/C++**: Apple clang 21.0.0 (`clang`, `cc`, `gcc` apontam para Apple clang)
- **Build / Testes**: `cmake` 4.5.0, `ninja` 1.13.2, `make` 3.81, `ctest` 4.5.0, `git` 2.56.1, `python3` 3.15.2
- **Zephyr / West**: `west` 1.5.0 instalado em `/Users/jalexdefranca/Library/Python/3.13/bin/west` (toolchain `arm-none-eabi-gcc` e workspace Zephyr não detectados no `PATH` atual)
- **ESP-IDF**: `idf.py`, `xtensa-esp32-elf-gcc` e `riscv32-esp-elf-gcc` não estão no `PATH` atual (variável `IDF_PYTHON_ENV_PATH=/Users/jalexdefranca/.espressif/python_env/idf6.0_py3.12_env` presente, indicando possível instalação local não exportada no shell padrão)

### Repositórios de Referência Analisados (somente leitura)

- `esp_pid`: `/Volumes/data2005/jalexdefranca/Coding/src/ESP-IDF/esp_pid` — commit `6f0e5092a8a86089511c4040ce7396d34c43cef6` (v0.2.0)
- `esp_pr`: `/Volumes/data2005/jalexdefranca/Coding/src/ESP-IDF/esp_pr` — commit `107f4ce1235d4288ef7a1481a50dd1f30e7a081f` (v0.2.0)
- `esp_anti_windup`: `/Volumes/data2005/jalexdefranca/Coding/src/ESP-IDF/esp_anti_windup` — commit `e972cff0d570b472e7a00ad893f3d85274dfae59` (v0.2.0)

### Arquivos Criados ou Modificados

- `.gitignore` (criado)
- `AGENTS.md` (criado)
- `docs/development/REQUIREMENTS.md` (criado)
- `docs/development/ARCHITECTURE.md` (criado)
- `docs/development/ROADMAP.md` (criado)
- `docs/development/DECISIONS.md` (criado)
- `docs/development/PROGRESS.md` (criado)

### Alterações Implementadas

- Inicializado repositório Git local na branch `main`.
- Concluída leitura e análise integral dos cabeçalhos, implementações C, CMakeLists, Kconfig, `idf_component.yml`, licenças, READMEs e testes dos três projetos originais.
- Documentados todos os requisitos (com IDs `REQ-*`), equações efetivamente implementadas nos projetos de referência, 5 divergências principais, arquitetura preliminar, roadmap de 12 fases (0–11) e 5 ADRs iniciais (`ADR-001` a `ADR-005`).
- Nenhum código de produção do `embedded_pidr` foi implementado (conforme restrição da Fase 0).

### Comandos Executados

- Inspeção de ambiente e toolchains (`cc`, `gcc`, `clang`, `cmake`, `ninja`, `ctest`, `git`, `python3`, `west`, `idf.py`).
- `git -C <repo> rev-parse HEAD` / `log` / `remote -v` / `status` nos três repositórios de referência (somente leitura).
- `git init -b main && mkdir -p docs/development`.

### Testes Executados

- **Testes unitários/regressão do `embedded_pidr`**: *Não executado* (Fase 0 — código e infraestrutura de testes iniciam na Fase 1).
- **Testes dos componentes originais**: *Não executado* (agendado para Fase 1, onde será criado o harness de regressão).
- **Builds embarcados (ESP-IDF / Zephyr / STM32)**: *Indisponível no ambiente atual* (toolchains embarcados não exportados no `PATH` atual).

### Falhas Encontradas e Correções

- Nenhuma falha de execução. Foram identificadas divergências importantes entre a descrição preliminar do prompt e o código real dos repositórios originais (registradas em `ARCHITECTURE.md` Seção 2 e `DECISIONS.md` ADR-001 a ADR-005).

### Limitações e Pendências

- **Decisões pendentes de aprovação do responsável**:
  - `ADR-001`: Adotar representação incremental SOGI-Tustin + `fmaf()` + compensação de fase opcional (vs matriz direta do `esp_pr`).
  - `ADR-002`: Adotar $-\operatorname{expm1}(-T_s/T_t)$ pós-amostra no modo fixo e $-\operatorname{expm1f}(-dt/T_t)$ no modo variável (vs Euler linear do `esp_pid`).
  - `ADR-003`: Adotar semântica da Seção 14 para `pidr_apply_tracking(ctrl, actual_output)` com residual $u_{actual} - u_{sat}$ (vs incremento bruto estilo v0.2).
  - `ADR-005`: Confirmar licença MIT para `embedded_pidr` (já que `esp_pid` não possui arquivo `LICENSE`).
- Toolchains ESP-IDF e Zephyr/ARM precisam ser exportados/disponibilizados nas Fases 8 e 9 para validação de compilação embarcada e inspeção ELF/MAP.

### Próximo Passo Recomendado

- Aguardar autorização do responsável sobre a conclusão da Fase 0 e aprovação dos ADRs 001, 002, 003 e 005.
- Após aprovação, iniciar a **Fase 1 — Ambiente de testes e referências numéricas** (CMake host, harness de referência dos três componentes originais, geração de vetores de regressão e modelo de referência em `double`).

### Commit

- Registrado no commit inicial da Fase 0 (ver `git log -n 1`).

---

## Sessão 2 — 2026-12-04 (Revisão Complementar da Fase 0)

- **Fase atual**: Fase 0 — Revisão complementar (atualização dos repositórios de referência e consolidação dos ADRs aprovados)
- **Objetivo da sessão**: Verificar commits locais vs remotos (`origin/main` no GitHub) dos três projetos de referência, obter clones isolados atualizados em `.references/` sem modificar os repositórios originais, inspecionar a implementação incremental SOGI-Tustin já existente no `esp_pr` atualizado, substituir `ADR-001` por `ADR-006`, registrar aprovação de `ADR-002` a `ADR-005` e atualizar todos os documentos persistentes.

### Comparação Local vs Remoto dos Repositórios de Referência

| Repositório | Working Tree Local | Commit Local Anterior | Commit Remoto Atualizado (`origin/main`) | Alterações no Remoto |
|---|---|---|---|---|
| `esp_pid` | Limpo | `6f0e5092a8a86089511c4040ce7396d34c43cef6` | `6f0e5092a8a86089511c4040ce7396d34c43cef6` | Sem alterações |
| `esp_pr` | Limpo | `107f4ce1235d4288ef7a1481a50dd1f30e7a081f` | `9203077344b0701a07ee18d96d42019bb94763fe` | 1 commit: implementação incremental SOGI-Tustin + compensação de fase opcional + `fmaf()` + Jury incremental + fast-paths |
| `esp_anti_windup` | Limpo | `e972cff0d570b472e7a00ad893f3d85274dfae59` | `ba7b730507b0d64069be29a1cc1d0da25bb3f2b8` | 1 commit: `idf_component.yml` atualizado para depender de `esp_pr` `9203077344b0701a07ee18d96d42019bb94763fe` |

> Os repositórios originais em `/Volumes/data2005/jalexdefranca/Coding/src/ESP-IDF/{esp_pid,esp_pr,esp_anti_windup}` permaneceram intactos. Os clones de referência isolados foram colocados em `.references/` (ignorado pelo Git).

### Funcionalidades e Otimizações Confirmadas no `esp_pr` Atualizado (`9203077`)

- Coeficientes incrementais em `float`: `k1`, `k2`, `ke`, `g`, `cp`, `cq`, `track_p`, `track_q` (preparados em `double`).
- Equações incrementais no caminho crítico com `fmaf()`:
  - `dp = fmaf(c->k1, p_prev, fmaf(c->k2, q_prev, c->ke * input))`
  - `p_new = p_prev + dp`
  - `q_new = fmaf(c->g, p_new + p_prev, q_prev)`
- Compensação de fase opcional (`phase_lead_rad`, `cp = cos(phi)`, `cq = -sin(phi)`), com flag `model->phase_compensated` calculada na preparação (somente `true` se houver ramo com `kr > 0` e fase não nula) e ramificação fora do laço.
- Validação estrita de Jury em `double` diretamente sobre `(k1, k2, g)` quantizados em `float`: `g*k2 - k1 > 0`, `-2*g*k2 > 0`, `4 + 2*k1 > 0`.
- Fast-path de anti-windup: laço de correção completamente pulado quando `correction == 0.0f` (tanto em `update_impl` quanto em `esp_pr_apply_tracking`).
- `esp_pr_make_harmonics()` atualizado com parâmetro opcional `const float *phase_lead_rad`.

### Arquivos Criados ou Modificados

- `.gitignore` (adicionado `.references/`)
- `AGENTS.md` (atualizados hashes de referência e equações exatas de `esp_pr` `9203077`)
- `docs/development/REQUIREMENTS.md` (atualizados `REQ-NUM-01` a `REQ-NUM-05`, `REQ-AW-01`, `REQ-AW-03` a `REQ-AW-05`)
- `docs/development/ARCHITECTURE.md` (atualizado com equações reais de `esp_pr` `9203077` e `esp_anti_windup` `ba7b730`, mantendo `107f4ce` apenas como nota histórica)
- `docs/development/DECISIONS.md` (`ADR-001` marcado como substituído por `ADR-006`; `ADR-002` a `ADR-005` marcados como aprovados com refinamentos; criado `ADR-006`)
- `docs/development/ROADMAP.md` (atualizada Fase 0 revisada e critérios refinados da Fase 1)
- `docs/development/PROGRESS.md` (registrada Sessão 2)

### Comandos Executados

- `git status --short`, `git remote -v`, `git rev-parse HEAD` nos três repositórios locais originais (somente leitura).
- `git ls-remote https://github.com/smartsensingme/{esp_pid,esp_pr,esp_anti_windup}.git refs/heads/main`.
- `git clone` dos três repositórios para `.references/`.
- `git log` / `git diff --stat` entre commits anteriores e atuais nos clones em `.references/`.

### Testes Executados

- **Testes unitários/regressão do `embedded_pidr`**: *Não executado* (Fase 0 — revisão documental; testes iniciam na Fase 1).
- **Testes dos componentes originais**: *Não executado* (agendado para Fase 1).

### Pendências e Próximo Passo Recomendado

- Nenhuma decisão arquitetural pendente (`ADR-002` a `ADR-006` aprovados).
- Aguardar autorização do responsável para iniciar a **Fase 1 — Ambiente de testes e referências numéricas** utilizando `.references/{esp_pid,esp_pr,esp_anti_windup}` nos commits validados.

### Commit

- Registrado no commit da revisão complementar da Fase 0 (ver `git log -n 1`).

---

## Sessão 3 — 2026-12-04 (Fase 1 — Ambiente de testes e referências numéricas)

- **Fase atual**: Fase 1 — Ambiente de testes e referências numéricas (**Validada**)
- **Objetivo da sessão**: Criar mecanismo reproduzível de obtenção das referências fixadas, infraestrutura CMake/CTest C99 (com sanitizers e separação entre testes rápidos e prolongados), modelos independentes de referência em `double` (Ref B incremental, Ref C função de transferência Tustin independente e PIDR+AW unificado), suítes de regressão/precisão numérica e documentação de tolerâncias. Nenhum código de produção do `embedded_pidr` foi implementado.

### Arquivos Criados ou Modificados

- `tests/references/references.manifest` (criado — URLs e hashes fixados dos 3 repositórios)
- `scripts/fetch_references.sh` (criado — script reproduzível de clone/checkout/verificação de hashes)
- `tests/references/stubs/esp_err.h` e `tests/references/stubs/esp_attr.h` (criados — stubs host-only isolados)
- `CMakeLists.txt` e `tests/CMakeLists.txt` (criados — C99 estrito `-Wall -Wextra -Wpedantic`, sem `-ffast-math`, opções `PIDR_BUILD_TESTS`, `PIDR_BUILD_LONG_TESTS`, `PIDR_ENABLE_SANITIZERS`)
- `tests/references/ref_models.h` e `tests/references/ref_models.c` (criados — Ref B, Ref C e PIDR+AW unificado em `double`)
- `tests/regression/test_ref_pid.c` (criado — 2.557 verificações separando P/I/D de anti-windup)
- `tests/regression/test_ref_pr.c` (criado — comparação Ref A vs Ref B vs Ref C, multi-harmônicos com/sem fase, projeção ortogonal e fast-path)
- `tests/regression/test_ref_anti_windup.c` (criado — 16.058 verificações comparando `esp_pid + esp_pr + esp_anti_windup` contra `ref_pidr_double_t` e semântica de tracking externo por residual)
- `tests/numerical/test_numerical_precision.c` (criado — 16 casos de $10\text{ kHz}/60\text{ Hz}$ até $100\text{ kHz}/1\text{ Hz}$, modo rápido e prolongado até 2,5M amostras)
- `docs/development/NUMERICAL_VALIDATION.md` (criado — tabela completa de resultados, tolerâncias justificadas e limitações numéricas)
- `docs/development/REQUIREMENTS.md` (adicionado `REQ-PERF-04` com requisitos explícitos de preservação de otimizações)
- `docs/development/ROADMAP.md` (Fase 1 marcada como **Validada**)
- `docs/development/PROGRESS.md` (registrada Sessão 3)

### Compilador, Flags e Comandos Executados

- **Compilador**: AppleClang 21.0.0.21000099 (`/usr/bin/cc`, arm64 macOS). Nota de ambiente: GNU GCC nativo não está instalado neste host (`/usr/bin/gcc` é alias para AppleClang); no macOS com Xcode + CommandLineTools divergentes, utilizou-se `-DCMAKE_OSX_SYSROOT=/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX.sdk`.
- **Flags**: `-std=c99 -Wall -Wextra -Wpedantic` (sem `-ffast-math` / `-Ofast`); `-UNDEBUG` nos testes upstream originais para manter `assert()` ativo em `Release`; `-fsanitize=address,undefined -fno-omit-frame-pointer -g` no build de sanitizers.
- **Comandos**:
  - `./scripts/fetch_references.sh`
  - `cmake -S . -B build-host -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT="$SDK" -DPIDR_BUILD_TESTS=ON && cmake --build build-host && ctest --test-dir build-host --output-on-failure`
  - `cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DCMAKE_OSX_SYSROOT="$SDK" -DPIDR_BUILD_TESTS=ON -DPIDR_ENABLE_SANITIZERS=ON && cmake --build build-asan && ctest --test-dir build-asan --output-on-failure`
  - `cmake -S . -B build-long -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT="$SDK" -DPIDR_BUILD_TESTS=ON -DPIDR_BUILD_LONG_TESTS=ON && cmake --build build-long --target test_numerical_precision && ./build-long/tests/test_numerical_precision`

### Resultados Reais dos Testes

- **Suíte padrão (Release, CTest)**: **Aprovado** — 7/7 testes aprovados em 0.25 s (`ref_upstream_esp_pid`, `ref_upstream_esp_pr`, `ref_upstream_esp_anti_windup`, `test_ref_pid`, `test_ref_pr`, `test_ref_anti_windup`, `test_numerical_precision`).
- **Suíte com AddressSanitizer + UndefinedBehaviorSanitizer**: **Aprovado** — 7/7 testes aprovados em 1.54 s, zero erros de memória ou comportamento indefinido.
- **Suíte numérica prolongada (`PIDR_BUILD_LONG_TESTS=ON`)**: **Aprovado** — 16/16 casos executados (até 2.500.000 amostras por caso); detalhes completos em `docs/development/NUMERICAL_VALIDATION.md`.
- **Build com GNU GCC**: *Indisponível no ambiente atual* (apenas AppleClang disponível no host macOS; GCC será coberto no CI da Fase 11).

### Falhas Encontradas e Correções Durante a Sessão

1. `CMakeTestCCompiler` falhou inicialmente por incompatibilidade entre `ld` do Xcode e `MacOSX27.2.sdk` em CommandLineTools -> resolvido especificando `-DCMAKE_OSX_SYSROOT` do Xcode.
2. Em `Release`, `-DNDEBUG` desativava `assert()` nos testes upstream -> corrigido com `-UNDEBUG` apenas nos 3 alvos upstream.
3. Em `test_ref_pr.c`, a tolerância inicial `1e-12` rad na avaliação em forma direta de `Ref C` falhou por `2.86e-12` rad (condicionamento $\epsilon_{\text{double}}/g^2$) -> ajustada com justificativa para `1e-10` rad.
4. No modo prolongado a $100\text{ kHz}/1\text{ Hz}$ ($Q=5000$), `Ref B vs Ref C` atingiu `1.19e-6` devido à perda de ~10 dígitos do próprio Direct-Form I em `double` -> documentado como evidência experimental da superioridade da forma incremental e ajustada tolerância de `Ref B vs Ref C` para casos extremos ($f_s/f_0 = 10^5$).

### Pendências e Próximo Passo Recomendado

- Limpar diretórios temporários de build antes de avançar se desejado (já estão no `.gitignore`).
- Aguardar autorização do responsável para iniciar a **Fase 2 — Arquitetura, API e gerenciamento de memória**.

### Commit

- Registrado no commit da Fase 1 (ver `git log -n 1`).

---

## Sessão 4 — 2026-12-04 (Fase 2 — Arquitetura, API e gerenciamento de memória)

- **Fase atual**: Fase 2 — Arquitetura, API e gerenciamento de memória (**Validada**)
- **Objetivo da sessão**: Definir a API pública definitiva (`include/embedded_pidr.h`), contratos internos (`src/pidr_internal.h`), ciclo de vida, validações de memória/capacidade/aliasing/overflow, diagnósticos opcionais (`src/pidr_lifecycle.c`, `src/pidr_diagnostics.c`), target CMake `embedded_pidr::embedded_pidr`, revisão de tolerâncias numéricas e metodologia de regime permanente, além de testes unitários e compatibilidade C++ em Debug, Release e ASan/UBSan.

### Arquivos Criados ou Modificados

- `include/embedded_pidr.h` (criado — API pública C99/C++, zero dependências de framework, zero limites globais)
- `src/pidr_internal.h` (criado — helpers portáteis C99 de overflow `size_t` e aliasing `==`)
- `src/pidr_lifecycle.c` (criado — `pidr_prepare` dois passos, `pidr_validate_model`, `pidr_invalidate_model`, `pidr_init`, `pidr_attach_workspace`, `pidr_reset`, `pidr_invalidate_controller`, `pidr_make_harmonics`, `pidr_get_sample_id` e stubs `PIDR_ERR_UNSUPPORTED` para Fases 3–6)
- `src/pidr_diagnostics.c` (criado — `pidr_get_diagnostics` com suporte opcional a contribuições individuais)
- `CMakeLists.txt` e `tests/CMakeLists.txt` (atualizados — target `embedded_pidr::embedded_pidr` e suporte C++ para `test_cpp_compat`)
- `tests/unit/test_phase2_memory_lifecycle.c` (criado — 70 verificações ativas em Debug e Release + tabela real de `sizeof()`)
- `tests/unit/test_cpp_compat.cpp` (criado — validação de compilação/linkagem C++)
- `docs/development/NUMERICAL_VALIDATION.md` (adicionadas Seções 5 e 6: validação matemática vs regressão numérica e análise de $\tau = Q/(\pi f_r)$ nos testes extremos)
- `docs/development/REQUIREMENTS.md` (adicionado `REQ-NUM-07`)
- `docs/development/DECISIONS.md` (adicionados `ADR-007` a `ADR-010`)
- `docs/development/ARCHITECTURE.md` (atualizado com arquitetura definitiva da Fase 2, contratos de memória e tabela de consumo)
- `docs/development/ROADMAP.md` (Fase 2 marcada como **Validada**)
- `docs/development/PROGRESS.md` (registrada Sessão 4)

### Resultados Reais dos Testes

- **Release (`build-host`, AppleClang 21.0.0, `-std=c99 -Wall -Wextra -Wpedantic`)**: **Aprovado** — 9/9 testes CTest aprovados em 2.04 s (7 da Fase 1 + `test_phase2_memory_lifecycle` com 70 checks + `test_cpp_compat`), zero warnings.
- **Debug (`build-debug`)**: **Aprovado** — 9/9 testes CTest aprovados em 1.87 s.
- **AddressSanitizer + UndefinedBehaviorSanitizer (`build-asan`)**: **Aprovado** — 9/9 testes CTest aprovados em 3.61 s, zero erros de memória ou UB.

### Limitações e Pendências

- `pidr_update()`, `pidr_update_variable_dt()`, `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` retornam `PIDR_ERR_UNSUPPORTED` nesta fase (implementação pertence às Fases 3–6).
- Sobreposição parcial arbitrária de arrays distintos não pode ser verificada portavelmente em C99 estrito sem UB (`ADR-009`), permanecendo pré-condição contratual da aplicação.
- Aguardar autorização do responsável para iniciar a **Fase 3 — Núcleo PID portátil**.

### Commit

- Registrado no commit da Fase 2 (ver `git log -n 1`).

---

## Sessão 5 — 2026-12-04 (Fase 3 — Núcleo PID portátil)

- **Fase atual**: Fase 3 — Núcleo PID portátil (**Validada**)
- **Objetivo da sessão**: Implementar o núcleo PID portátil desacoplado da coordenação global (`src/pidr_pid_core.c`), separar preparação (`src/pidr_prepare.c`) com pré-cálculo em `double -> float` para intervalo fixo, implementar `pidr_update()` e `pidr_update_variable_dt()` (`src/pidr_update.c`) com caminhos especializados P/PI/PID e proteção `maximum_dt_s`, e validar via testes unitários, regressão contra `esp_pid` (`6f0e509`), sanitizers, disassembly e benchmark preliminar no host.

### Arquivos Criados ou Modificados

- `include/embedded_pidr.h` (substituído `kd_inv_dt` por `kd_signed` em `pidr_model_t` e adicionado `last_step_dt_s` em `pidr_controller_t` — `sizeof` inalterados: 112 B e 128 B)
- `src/pidr_internal.h` (adicionados `pidr_pid_step_t`, `pidr_clampf()`, `pidr_next_sample_id()` e contratos internos do núcleo PID)
- `src/pidr_prepare.c` (criado — preparação em dois passos com pré-cálculo PID em `double -> float` e `pidr_make_harmonics`)
- `src/pidr_lifecycle.c` (atualizado — focado em validação, init, attach_workspace, reset, invalidate, sample_id)
- `src/pidr_pid_core.c` (criado — `pidr_pid_eval_fixed`, `pidr_pid_eval_variable_dt`, `pidr_pid_commit`)
- `src/pidr_update.c` (criado — `pidr_update`, `pidr_update_variable_dt` com saturação global provisória sem AW, e placeholders `PIDR_ERR_UNSUPPORTED` para tracking/ressonadores)
- `CMakeLists.txt` e `tests/CMakeLists.txt` (atualizados com novas unidades e testes da Fase 3)
- `tests/unit/test_phase3_pid_core.c` (criado — 208 verificações)
- `tests/regression/test_phase3_pid_regression.c` (criado — 32.444 verificações comparando `esp_pid` vs `embedded_pidr` fixo e variável)
- `docs/development/DECISIONS.md` (adicionado `ADR-011`)
- `docs/development/ARCHITECTURE.md`, `ROADMAP.md`, `PROGRESS.md` (atualizados)

### Resultados Reais dos Testes e Verificações

- **Release (`build-host`, AppleClang 21.0.0, `-std=c99 -Wall -Wextra -Wpedantic`)**: **Aprovado** — 11/11 testes CTest aprovados em 1.19 s, zero warnings.
- **Debug (`build-debug`)**: **Aprovado** — 11/11 testes aprovados em 0.97 s.
- **ASan + UBSan (`build-asan`)**: **Aprovado** — 11/11 testes aprovados em 2.68 s, zero erros de memória ou UB.
- **Regressão vs `esp_pid` (`6f0e509`)**:
  - `P_only` e `PI_only`: `0.00e+00` (bit a bit) em ambos os modos fixo e variável.
  - `truly_variable_dt` (com intervalos inválidos e hold): `0.00e+00` (bit a bit).
  - `PD_err_tau0`, `PID_err_filt`, `PID_meas_filt`: `0.00e+00` no modo variável; `1.43e-6` a `7.63e-6` no modo fixo (devido à multiplicação por `sample_rate_hz = 1000.0f` exato vs divisão por `0.001f` arredondado do `esp_pid`).
- **Disassembly (`objdump -d` em `pidr_pid_eval_fixed`)**: zero `fdiv`, zero conversões `double`, zero chamadas externas/`libm`, zero código ressonante.
- **Benchmark preliminar no host (10M iterações, Apple Silicon arm64, `-O3` — não extrapolar para MCUs)**:
  - `P_only`: `esp_pid` 12.78 ns vs `pidr_fix` 7.93 ns (`1.61x`)
  - `PI_only`: `esp_pid` 11.81 ns vs `pidr_fix` 8.61 ns (`1.37x`)
  - `PID_err_filt`: `esp_pid` 14.15 ns vs `pidr_fix` 9.46 ns (`1.50x`)
  - `PID_meas_filt`: `esp_pid` 12.38 ns vs `pidr_fix` 10.42 ns (`1.19x`)

### Limitações e Próximo Passo

- Ressonadores (`resonator_count > 0`) retornam `PIDR_ERR_UNSUPPORTED` em `pidr_update` (Fases 4–5).
- Anti-windup centralizado e `pidr_apply_tracking*` pertencem à Fase 6.
- Aguardar autorização do responsável para iniciar a **Fase 4 — Núcleo ressonante portátil**.

### Commit

- Registrado no commit da Fase 3 (ver `git log -n 1`).

---

## Sessão 6 — 2026-12-04 (Fase 4 — Núcleo ressonante portátil)

- **Fase atual**: Fase 4 — Núcleo ressonante portátil (**Validada**)
- **Objetivo da sessão**: Migrar integralmente a realização incremental SOGI-Tustin de `esp_pr` (`9203077`) para o `embedded_pidr` sem limite global fixo de ressonadores, com preparação atômica em dois passos em `double -> float` e teste estrito de Jury pós-quantização (`src/pidr_prepare.c`), execução em `float` com `fmaf()` e workspace transacional (`src/pidr_resonator_core.c`), caminho provisório PR-only em `src/pidr_update.c` preservando PID puro intacto, e validação completa (regressão 0-ULP, escalabilidade 0..128, resposta em frequência estacionária real incluindo $Q=5000$, sanitizers, disassembly e benchmarks preliminares).

### Arquivos Criados ou Modificados

- `src/pidr_resonator_core.c` (criado — `pidr_resonator_eval`, `pidr_resonator_commit`, 4 laços especializados sem/com fase e sem/com diagnósticos)
- `src/pidr_prepare.c` (adicionada discretização incremental SOGI-Tustin em `double -> float` + validação estrita de Jury pós-quantização em dois passos atômicos)
- `src/pidr_internal.h` (adicionados contratos `pidr_resonator_eval` e `pidr_resonator_commit`)
- `src/pidr_update.c` (adicionado caminho provisório PR-only sem I/D; PID puro $N=0$ inalterado; PIDR retorna `PIDR_ERR_UNSUPPORTED` até Fase 5)
- `CMakeLists.txt` e `tests/CMakeLists.txt` (adicionados `src/pidr_resonator_core.c`, `test_phase4_resonator_core`, `test_phase4_pr_regression`)
- `tests/unit/test_phase4_resonator_core.c` (criado — 3.635 verificações, $N=0..128$, injeção de falha no início/meio/fim, atomicidade de `prepare` e Jury)
- `tests/regression/test_phase4_pr_regression.c` (criado — 658.324 verificações: regressão 0-ULP contra `esp_pr` `9203077` + resposta em frequência quantizada e inicialização fasorial estacionária)
- `docs/development/ARCHITECTURE.md`, `NUMERICAL_VALIDATION.md`, `ROADMAP.md`, `PROGRESS.md` (atualizados)

### Resultados Reais dos Testes e Verificações

- **Release (`build-host`, AppleClang 21.0.0, `-std=c99 -Wall -Wextra -Wpedantic`)**: **Aprovado** — 13/13 testes CTest aprovados em 0.30 s, zero warnings.
- **Debug (`build-debug`)**: **Aprovado** — 13/13 testes aprovados em 0.58 s.
- **ASan + UBSan (`build-asan`)**: **Aprovado** — 13/13 testes aprovados em 2.35 s, zero erros de memória ou UB.
- **Regressão estrita vs `esp_pr` (`9203077`)**: `0 ULP` (bit a bit) nos 8 coeficientes, em todos os estados `(p, q)` e em todas as contribuições individuais (com e sem compensação de fase); saída total dentro de `1.29e-07` rel (associatividade de soma).
- **Disassembly (`objdump -d` em `pidr_resonator_core.c.o`)**: `14 fmadd` (FMA hardware single-precision), `0 fdiv`, `0 fcvt`, `0 bl` (zero chamadas externas/`libm`).
- **Benchmark preliminar no host (2M iterações PR / 10M PID, Apple Silicon arm64, `-O3` — não extrapolar para MCUs)**:
  - `N=1 (phase=0)`: `esp_pr` 12.66 ns vs `pidr_noDiag` 12.39 ns (`pidr_wDiag` 15.10 ns)
  - `N=16 (phase=0)`: `esp_pr` 26.37 ns vs `pidr_noDiag` 28.70 ns (`1.79 ns/res`)
  - `N=64 (phase=0)`: `pidr_noDiag` 90.17 ns (`1.41 ns/res` — linear $O(N)$)
  - Pure PID (`N=0, PID_err_filt`): 9.75 ns (Fase 3: 9.46 ns — sem regressão).

### Limitações e Próximo Passo

- Combinações PIDR (`(I ou D) + R`) retornam `PIDR_ERR_UNSUPPORTED` (Fase 5).
- Anti-windup centralizado e `pidr_apply_tracking*` pertencem à Fase 6.
- Aguardar autorização do responsável para iniciar a **Fase 5 — Unificação PIDR**.

### Commit

- Registrado no commit da Fase 4 (ver `git log -n 1`).

---

## Sessão 7 — 2026-12-04 (Fase 5 — Unificação PIDR)

- **Fase atual**: Fase 5 — Unificação PIDR (**Validada**)
- **Objetivo da sessão**: Unificar os núcleos PID (Fase 3) e ressonante incremental (Fase 4) em `src/pidr_update.c` com única ação proporcional, histórico compartilhado, soma global explícita, saturação global única, commit transacional conjunto e ponto de integração pronto para o anti-windup da Fase 6; validar todas as 16 combinações, superposição linear, regressão contra a composição original e benchmark reproduzível no host.

### Arquivos Criados ou Modificados

- `src/pidr_update.c` (adicionado `update_unified_pidr_path` mantendo intactos os caminhos especializados PID puro $N=0$ e PR puro)
- `tests/unit/test_phase3_pid_core.c` (ajustado teste de operação não suportada para `pidr_update_variable_dt` em modelo ressonante)
- `tests/unit/test_phase5_pidr_unification.c` (criado — 28.729 verificações: 16 combinações, superposição linear, falhas transacionais conjuntas, cancelamento antes da saturação, escalabilidade PIDR $N=1..128$)
- `tests/regression/test_phase5_pidr_regression.c` (criado — 12.084 verificações comparando `embedded_pidr` vs `esp_pid + esp_pr + esp_anti_windup` com $T_t = 0$)
- `benchmarks/generic/bench_pidr_host.c` (criado — benchmark reproduzível com 5 rodadas, mediana e dispersão)
- `tests/CMakeLists.txt` (registrados `test_phase5_pidr_unification`, `test_phase5_pidr_regression` e `bench_pidr_host`)
- `docs/development/ARCHITECTURE.md`, `ROADMAP.md`, `PROGRESS.md` (atualizados)

### Resultados Reais dos Testes e Benchmarks

- **Release (`build-host`)**: **15/15 aprovados** em 0.30 s, zero warnings.
- **Debug (`build-debug`)**: **15/15 aprovados** em 0.58 s.
- **ASan + UBSan (`build-asan`)**: **15/15 aprovados** em 2.41 s, zero erros de memória ou UB.
- **Suíte numérica prolongada (`build-long`)**: **16/16 casos aprovados**.
- **Regressão PIDR vs composição original (`Tt = 0`)**: **`res_states = 0 ULP`** em todos os 4 cenários (com/sem fase, derivada erro/medição, saturado/não saturado); `max_req = 3.81e-06`, `max_app = 1.91e-06` a `3.81e-06`.
- **Benchmark reproduzível no host (`bench_pidr_host`, Apple Silicon arm64, `-O3`, mediana de 5 rodadas — preliminar, não extrapolar para MCUs)**:
  - `PIDR N=1 (p=0)`: composição original **25.46 ns** vs `embedded_pidr` **14.06 ns** (**1.81× mais rápido**)
  - `PIDR N=5 (p=0)`: composição original **29.70 ns** vs `embedded_pidr` **18.74 ns** (**1.58× mais rápido**)
  - `PIDR N=16 (p=0)`: composição original **43.37 ns** vs `embedded_pidr` **30.67 ns** (**1.41× mais rápido**)
  - `PIDR N=64 (p=0)`: `embedded_pidr` **86.92 ns** (`1.36 ns/res`)
  - Investigação `PR N=5` (`esp_pr` 13.00 ns vs `pidr_PR_nD` 16.51 ns): diferença constante de ~3 ns entre $N=1..16$ decorrente do custo de chamada entre unidades de compilação sem LTO (`pidr_update.c` → `pidr_resonator_core.c` → `memcpy` commit) vs TU único em `esp_pr.c`; a inclinação marginal por ressonador é idêntica (~1.1 ns/res).

### Limitações e Próximo Passo

- A saturação global nesta fase ainda **não** aplica correção de anti-windup (estados dinâmicos podem acumular durante saturação até a Fase 6).
- `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` retornam `PIDR_ERR_UNSUPPORTED` até a Fase 6.
- Aguardar autorização do responsável para iniciar a **Fase 6 — Anti-windup centralizado e tracking externo**.

### Commit

- Registrado no commit da Fase 5 (ver `git log -n 1`).

---

## Sessão 8 — 2026-12-04 (Fase 6A — Fundamentação Matemática e Projeto do Anti-Windup)

- **Fase atual**: Fase 6A — Fundamentação matemática, análise das alternativas e decisões arquiteturais (**Validada**)
- **Objetivo da sessão**: Reorganizar a Fase 6 em 6A/6B/6C/6D no `ROADMAP.md`, auditar o ajuste de teste da Fase 5, formalizar matematicamente o anti-windup centralizado e o tracking externo, executar simulações comparativas em malha fechada (1ª e 2ª ordem, $N=1,3,7$) em ambiente de testes, e propor `ADR-012` a `ADR-016` sem alterar o núcleo de produção.

### Arquivos Criados ou Modificados

- `docs/development/ANTI_WINDUP_DESIGN.md` (criado — especificação matemática completa, prova de distribuição, casos de borda, resultados das simulações e planos 6B/6C/6D)
- `tests/numerical/sim_phase6a_aw_policies.c` (criado — protótipo reproduzível de simulações em malha fechada comparando 8 configurações de políticas em 1ª ordem e tracking externo em 2ª ordem)
- `tests/CMakeLists.txt` (registrado alvo `sim_phase6a_aw_policies`)
- `docs/development/ROADMAP.md` (Fase 6 subdividida em 6A [Validado], 6B, 6C e 6D)
- `docs/development/DECISIONS.md` (adicionados `ADR-012` a `ADR-016` como Propostas aguardando aprovação)
- `docs/development/ARCHITECTURE.md` e `PROGRESS.md` (atualizados)

### Verificações Executadas

- **Núcleo de produção (`include/`, `src/`)**: **0 arquivos modificados** (estritamente Fase 6A).
- **Auditoria do ajuste de teste da Fase 5**: confirmado que a adição de `pidr_reset(&ctrl)` em `test_phase5_pidr_unification.c:259` corrigiu apenas estado residual `q` deixado pelo passo 4 do próprio teste, sem alterar código de produção nem relaxar tolerâncias.
- **Simulações de políticas (`sim_phase6a_aw_policies`)**: executadas com sucesso; política hierárquica ($\beta=0{,}5$) manteve recuperação ~95 ms e `ISE ≈ 0.0346` de $N=1$ a $N=7$, enquanto uniforme degradou para `ISE = 0.1772` (5,1× pior) e `max|I| = 6.83` (3,7× pior) em $N=7$.
- **Suíte CTest existente**: 15/15 aprovados (Release).

### Pendências e Próximo Passo

- Aguardar aprovação do responsável sobre `ADR-012`, `ADR-013`, `ADR-014`, `ADR-015` e `ADR-016` e autorização para iniciar a **Fase 6B — Implementação do anti-windup interno centralizado**.

### Commit

- Registrado no commit da Fase 6A (ver `git log -n 1`).


---

## Sessão 9 — 2026-12-04 (Fase 6B — Implementação do anti-windup interno centralizado)

- **Fase atual**: Fase 6B — Implementação do anti-windup interno centralizado (**Validada**)
- **Objetivo da sessão**: Implementar integralmente o anti-windup interno centralizado no núcleo de produção (`src/pidr_prepare.c`, `src/pidr_anti_windup.c`, `src/pidr_update.c`) conforme `ADR-012`..`ADR-016` aprovados, com política automática hierárquica ($\beta = 0{,}5$), normalização explícita com escala invariante em `double`, fast-path `correction == 0.0f`, modo legado `PIDR_AW_EULER_LEGACY` isolado em PID puro, atomicidade transacional completa, regressão estrita contra `esp_pr`, `esp_pid` e composição `esp_pid + esp_pr + esp_anti_windup`, e benchmarks preliminares de overhead no host.

### Arquivos Criados ou Modificados

- `src/pidr_anti_windup.c` (criado — `pidr_aw_step_alpha`, `pidr_aw_apply_integral`, `pidr_aw_apply_resonators`)
- `src/pidr_internal.h` (adicionados contratos internos de anti-windup)
- `src/pidr_prepare.c` (implementados cálculo de `aw_alpha` em `double -> float`, `AUTO` hierárquica, `EXPLICIT` com escala invariante, elegibilidade estrita `ADR-013`, rejeição `PIDR_ERR_UNSUPPORTED` de `PIDR_AW_EULER_LEGACY` quando `N > 0`)
- `src/pidr_update.c` (integrado AW interno centralizado nos 3 caminhos `finish_pid_only_step`, `update_pr_only_path`, `update_unified_pidr_path`, com fast-path `correction != 0.0f` e modo legado Euler isolado em `finish_pid_only_step`)
- `CMakeLists.txt` e `tests/CMakeLists.txt` (adicionados `src/pidr_anti_windup.c`, `test_phase6b_anti_windup`, `test_phase6b_aw_regression`)
- `tests/unit/test_phase6b_anti_windup.c` (criado — PID exp/legado, PR sem/com fase, PIR/PIDR hierárquico, `EXPLICIT` relativo/extremo/zero, `ADR-013`, $T_t$ extremo, `dt` inválido, atomicidade em prepare e em overflow de I e ressonadores `0, N/2, N-1`, escalabilidade `N=32/64`, medição da identidade de distribuição em `float`)
- `tests/regression/test_phase6b_aw_regression.c` (criado — 20.527 verificações contra `esp_pr`, `esp_pid`, composição `esp_pid + esp_pr + esp_anti_windup` em pesos `1:1` e `1:3`, e `ref_pidr_double_t`)
- `benchmarks/generic/bench_pidr_host.c` (adicionada seção Phase 6B Anti-Windup Overhead: `AW_off` vs `AW_unsat` vs `AW_sat` vs `Comp_sat`)
- `docs/development/{DECISIONS,ANTI_WINDUP_DESIGN,ARCHITECTURE,ROADMAP,NUMERICAL_VALIDATION,PROGRESS}.md` (atualizados; adicionado `ADR-017` proposto para Fase 6C)

### Resultados Reais dos Testes e Verificações

- **Release (`build-host`, AppleClang 21.0.0, `-std=c99 -Wall -Wextra -Wpedantic`)**: **Aprovado** — 17/17 testes CTest aprovados em 0.56 s, zero warnings.
- **Debug (`build-debug`)**: **Aprovado** — 17/17 testes CTest aprovados em 2.25 s.
- **ASan + UBSan (`build-asan`)**: **Aprovado** — 17/17 testes CTest aprovados em 4.61 s, zero erros de memória ou UB.
- **Suíte numérica prolongada (`build-long`, `PIDR_BUILD_LONG_TESTS=ON`)**: **Aprovado** — `test_numerical_precision` aprovado em 0.20 s.
- **Auditoria estática (`include/`, `src/`)**: **Aprovado** — zero símbolos proibidos de framework/alocação dinâmica.
- **Consumo de memória (`test_phase2_memory_lifecycle`)**: **Inalterado** (`sizeof(pidr_model_t)=112 B`, `sizeof(pidr_controller_t)=128 B`, `sizeof(pidr_workspace_t)=24 B`, `sizeof(pidr_resonator_coeff_t)=32 B`, `sizeof(pidr_resonator_state_t)=8 B`).
- **Benchmark preliminar no host (Apple Silicon arm64, `-O3`, mediana de 5 ensaios — não extrapolar para MCUs)**:
  - Fast-path não saturado (`AW_unsat` vs `AW_off`): `PID_N0` 9.49 vs 9.54 ns; `PIDR_N5_noph` 19.08 vs 19.08 ns; `PIDR_N64_ph` 113.87 vs 113.84 ns (**overhead ~0 ns**).
  - Saturado (`AW_sat` vs composição `Comp_sat`): `PIDR_N1_noph` 18.06 vs 25.84 ns; `PIDR_N5_noph` 23.79 vs 33.59 ns; `PIDR_N5_phase` 28.30 vs 38.32 ns; `PIDR_N16_noph` 40.48 vs 52.30 ns; `PIDR_N16_ph` 63.89 vs 66.87 ns; `PIDR_N64_noph` 119.34 ns; `PIDR_N64_ph` 179.42 ns.

### Limitações e Próximo Passo

- `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` ainda retornam `PIDR_ERR_UNSUPPORTED` (escopo exclusivo da Fase 6C).
- Decisão pendente de aprovação antes da Fase 6C: **`ADR-017`** (rejeitar tracking externo com `PIDR_ERR_UNSUPPORTED` no modo legado `PIDR_AW_EULER_LEGACY`).
- Aguardar aprovação da Fase 6B, do `ADR-017` e autorização explícita para iniciar a **Fase 6C — Implementação do tracking externo**.

### Commit

- Registrado no commit da Fase 6B (ver `git log -n 1`).


---

## Sessão 10 — 2026-12-04 (Fase 6C — Implementação do tracking externo)

- **Fase atual**: Fase 6C — Implementação do tracking externo (**Validada**)
- **Objetivo da sessão**: Implementar integralmente `pidr_apply_tracking()` e `pidr_apply_tracking_for_sample()` em `src/pidr_anti_windup.c` compartilhando um único núcleo transacional `apply_tracking_common()` sobre o residual $\Delta u_{ext} = u_{actual} - u_{sat}$, reutilizando `pidr_aw_step_alpha()`, `pidr_aw_apply_integral()` e `pidr_aw_apply_resonators()`, com cálculo sob demanda de $\alpha_{aw}$ em intervalo variável não saturado, restrição `ADR-017` no modo `PIDR_AW_EULER_LEGACY`, retry após falha, fast-path $O(1)$ para `correction == 0.0f`, testes unitários, regressão de equivalência 2-etapas vs 1-etapa e `esp_pr`, simulações preliminares em malha fechada (1ª e 2ª ordem) e benchmarks no host.

### Arquivos Criados ou Modificados

- `src/pidr_anti_windup.c` (implementados `apply_tracking_common()`, `pidr_apply_tracking()`, `pidr_apply_tracking_for_sample()`)
- `src/pidr_update.c` (removidos stubs `PIDR_ERR_UNSUPPORTED` de `pidr_apply_tracking*`)
- `tests/CMakeLists.txt` (registrados `test_phase6c_external_tracking` e `test_phase6c_tracking_regression`)
- `tests/unit/test_phase6c_external_tracking.c` (criado — 384 verificações cobrindo todas as configurações, resíduos, ciclo de vida, wrap-around `uint32_t`, falhas/overflow em I e ressonadores `0, N/2, N-1`, retry, casos especiais, `ADR-015/016/017`)
- `tests/regression/test_phase6c_tracking_regression.c` (criado — equivalência 2-etapas vs 1-etapa em `float` e `double`, regressão vs `esp_pr_apply_tracking`, simulações preliminares em malha fechada de 1ª e 2ª ordem com atuador dinâmico)
- `benchmarks/generic/bench_pidr_host.c` (adicionada seção Phase 6C External Tracking Incremental Cost)
- `docs/development/{DECISIONS,ANTI_WINDUP_DESIGN,ARCHITECTURE,ROADMAP,NUMERICAL_VALIDATION,PROGRESS}.md` (atualizados; `ADR-015` e `ADR-017` marcados como Aprovados e Implementados)

### Resultados Reais dos Testes e Verificações

- **Release (`build-host`, AppleClang 21.0.0, `-std=c99 -Wall -Wextra -Wpedantic`)**: **Aprovado** — 19/19 testes CTest aprovados em 0.32 s, zero warnings.
- **Debug (`build-debug`)**: **Aprovado** — 19/19 testes CTest aprovados em 2.60 s.
- **ASan + UBSan (`build-asan`)**: **Aprovado** — 19/19 testes CTest aprovados em 4.99 s, zero erros de memória ou UB.
- **Suíte numérica prolongada (`build-long`, `PIDR_BUILD_LONG_TESTS=ON`)**: **Aprovado** — `test_numerical_precision` aprovado em 0.23 s.
- **Auditoria estática (`include/`, `src/`)**: **Aprovado** — zero símbolos proibidos de framework/alocação dinâmica.
- **Consumo de memória (`test_phase2_memory_lifecycle`)**: **Inalterado** (`sizeof(pidr_model_t)=112 B`, `sizeof(pidr_controller_t)=128 B`, `sizeof(pidr_workspace_t)=24 B`, `sizeof(pidr_resonator_coeff_t)=32 B`, `sizeof(pidr_resonator_state_t)=8 B`).
- **Benchmark preliminar no host (Apple Silicon arm64, `-O3`, mediana de 5 ensaios — não extrapolar para MCUs)**:
  - Fast-path `residual == 0` (`+Trk_res0`): `PID_N0` `-0.16 ns`, `PIDR_N1` `+1.03 ns`, `PIDR_N5` `+3.64 ns`, `PIDR_N16` `+3.26 ns`, `PIDR_N64_noph` `+2.58 ns`, `PIDR_N64_ph` `+0.45 ns` (**$O(1)$**).
  - Residual não nulo (`+Trk_simp` / `+Trk_id`): `PID_N0` `+5.90 / +5.91 ns`, `PIDR_N1` `+7.84 / +8.38 ns`, `PIDR_N5_noph` `+14.76 / +15.91 ns`, `PIDR_N16_noph` `+15.85 / +17.44 ns`, `PIDR_N64_noph` `+46.90 / +45.08 ns`, `PIDR_N64_ph` `+60.01 / +73.13 ns` (**$O(N)$**).

### Limitações e Próximo Passo

- `uint32_t sample_id` possui wrap-around natural após $2^{32}-1$ amostras (pulando `0`, que representa "nenhuma amostra válida"), e `pidr_reset()` reinicia o contador em `0`; identificadores antigos reutilizados após wrap-around completo ou após `pidr_reset()` seguido do mesmo número de atualizações não são distinguíveis.
- Aguardar aprovação da Fase 6C e autorização explícita para iniciar a **Fase 6D — Validação integrada, regressão completa, malha fechada e benchmarks**.

### Commit

- Registrado no commit da Fase 6C (ver `git log -n 1`).


---

## Sessão 11 — 2026-12-04 (Fase 6D — Validação integrada da Fase 6)

- **Fase atual**: Fase 6D — Validação integrada (**Validada** — Fase 6 integralmente concluída)
- **Objetivo da sessão**: Auditar as alterações nos testes da Fase 6C e a atomicidade de `last_step_aw_alpha`, validar injeção de falhas integrada em todos os estágios, escalabilidade $N \in \{0, 1, 3, 5, 16, 17, 32, 64, 128\}$ com AW e tracking ativos, precisão prolongada 2-etapas vs 1-etapa vs `double` em 10.000 passos, regressão integrada contra a composição `esp_pid + esp_pr + esp_anti_windup`, simulações reproduzíveis em malha fechada (ZOH exata, recuperação harmônica DFT, cancelamento interno) e consolidar `docs/development/INTEGRATED_VALIDATION.md`.

### Arquivos Criados ou Modificados

- `tests/unit/test_phase6d_integrated_faults_scalability.c` (criado — 1.773 verificações: teste de 7 etapas de `last_step_aw_alpha`, injeção de falhas nos estágios de update/tracking e ressonadores `0, N/2, N-1`, escalabilidade `N = 0..128`, modelo e workspace compartilhados)
- `tests/regression/test_phase6d_openloop_precision.c` (criado — 224.090 verificações: 10.000 passos 2-etapas vs 1-etapa vs `double` com NRMSE e comparação janela inicial/final, regressão composta em 2.000 passos)
- `tests/numerical/test_phase6d_closed_loop.c` (criado — 82.641 verificações: plantas ZOH exatas 1ª e 2ª ordem, comparação A/B/C/D, recuperação harmônica DFT 60/180/300/420 Hz, slew-rate + quantização + tracking opcional omitido, estudo de cancelamento interno e flag `--csv`)
- `tests/CMakeLists.txt` (registrados os 3 novos alvos da Fase 6D — total 22 testes CTest)
- `docs/development/INTEGRATED_VALIDATION.md` (criado — consolidação completa da Fase 6)
- `docs/development/{ROADMAP,NUMERICAL_VALIDATION,ANTI_WINDUP_DESIGN,PROGRESS}.md` (atualizados)

### Resultados Reais dos Testes e Verificações

- **Release (`build-host`, AppleClang 21.0.0, `-std=c99 -Wall -Wextra -Wpedantic`)**: **Aprovado** — 22/22 testes CTest aprovados em 0.16 s, zero warnings.
- **Debug (`build-debug`)**: **Aprovado** — 22/22 testes CTest aprovados em 0.99 s.
- **ASan + UBSan (`build-asan`)**: **Aprovado** — 22/22 testes CTest aprovados em 3.75 s, zero erros de memória ou UB.
- **Suíte numérica prolongada (`build-long`, `PIDR_BUILD_LONG_TESTS=ON`)**: **Aprovado** — `test_numerical_precision` aprovado em 0.20 s.
- **Auditoria estática (`include/`, `src/`)**: **Aprovado** — zero símbolos proibidos (`CLEAN: zero forbidden symbols`).
- **Consumo de memória**: inalterado (`112 B` / `128 B` / `24 B` / `48 B` / `32 B` / `8 B`).
- **Nenhum defeito no núcleo de produção foi encontrado**; zero arquivos de `include/` ou `src/` precisaram ser alterados.

### Limitações e Próximo Passo

- Validação em hardware embarcado, relocação IRAM/ITCM/CCM e benchmarks em ciclos de CPU pertencem às Fases 8–10.
- Aguardar aprovação da Fase 6D e autorização explícita para iniciar a **Fase 7 — Validação numérica, segurança de memória e desempenho genérico**.

### Commit

- Registrado no commit da Fase 6D (ver `git log -n 1`).


---

## Sessão 12 — 2026-12-04 (Fase 7 — Validação geral do núcleo portátil)

- **Fase atual**: Fase 7 — Validação numérica, segurança de memória e desempenho genérico (**Validada** — núcleo portátil C99 congelado e pronto para Fases 8–9)
- **Objetivo da sessão**: Auditar portabilidade ISO C99 sob warnings estritos, validar matriz de otimização (`-O0`, `-O2`, `-O3`, `-Os`, `-O3 -flto`) e sanitizers (ASan+UBSan), inspecionar instruções FMA, símbolos externos (`nm -u`), consumo de pilha e tamanho de código (`.text`), validar subnormais/FTZ, fronteira de Jury, ensaio prolongado de 200.000 amostras com AW/tracking intermitentes, consumo CMake independente (C99/C++17 sem `.references/`), esclarecer restrições da Planta 1 em `INTEGRATED_VALIDATION.md` e planejar detalhadamente a Fase 8 (ESP-IDF) e preliminarmente a Fase 9 (Zephyr).

### Arquivos Criados ou Modificados

- `tests/numerical/test_phase7_portability_numerical.c` (criado — 400.575 verificações: subnormais + FTZ experimental ARM64, fronteira de Jury 10..100 kHz / 60..1 Hz + rejeição `PIDR_ERR_UNSTABLE`, 200.000 amostras / 1.200 ciclos com AW/tracking intermitentes vs `double`, instâncias heterogêneas `N=0/5/32` com workspace compartilhado)
- `tests/CMakeLists.txt` (registrado `test_phase7_portability_numerical` — total 23 testes CTest)
- `docs/development/PORTABILITY_VALIDATION.md` (criado — auditoria completa da Fase 7 + planos detalhados das Fases 8 e 9)
- `docs/development/{INTEGRATED_VALIDATION,ROADMAP,PROGRESS}.md` (atualizados)

### Resultados Reais dos Testes e Verificações

- **Warnings estritos C99 (`-Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wcast-qual -Wundef`)**: **0 warnings** nos 7 arquivos `src/*.c`.
- **Auditoria estática (`include/`, `src/`)**: **CLEAN** — zero símbolos proibidos de framework/alocação dinâmica.
- **Matriz CTest (23/23 testes em todas as configurações)**:
  - `-O0` (`build-debug`): **23/23** (0.73 s)
  - `-O2`: **23/23** (4.22 s), `__TEXT = 10.640 B` (hot path `4.764 B`)
  - `-O3` (`build-host`): **23/23** (0.26 s), `__TEXT = 12.568 B` (hot path `4.808 B`)
  - `-Os`: **23/23** (4.20 s), `__TEXT = 10.092 B` (hot path `4.688 B`, -19,7% vs `-O3`)
  - `-O3 -flto`: **23/23** (4.19 s)
  - ASan + UBSan (`build-asan`): **23/23** (4.43 s)
  - Numérica prolongada (`build-long`): **1/1** (0.21 s)
- **Consumo CMake independente (`PIDR_BUILD_TESTS=OFF`, sem `.references/`)**: compilação e execução aprovadas em C99 (`app_c_pid`) e C++17 (`app_cpp_pidr`).
- **Nenhum defeito no núcleo de produção foi encontrado** (`include/` e `src/` inalterados).

### Limitações e Próximo Passo

- Compiladores GNU GCC nativo, LLVM Clang avulso, `clang-tidy`, `cppcheck` e toolchains cruzados 32 bits não estão instalados no host atual (registrado em `PORTABILITY_VALIDATION.md`).
- Aguardar aprovação da **Fase 7** e autorização explícita para iniciar a **Fase 8 — Integração ESP-IDF**.

### Commit

- Registrado no commit da Fase 7 (ver `git log -n 1`).

---

## Sessão 13 — 2026-12-04 (Fase 8 — Integração nativa com ESP-IDF)

- **Fase atual**: Fase 8 — Integração nativa com ESP-IDF (**Validada em compilação, linkedição e auditoria ELF/MAP**; execução em hardware físico pendente por ausência de placa conectada)
- **Objetivo da sessão**: Implementar a integração nativa do `embedded_pidr` como componente ESP-IDF (`CMakeLists.txt` dual, `idf_component.yml`, `Kconfig`, `esp_idf/linker.lf`, exemplos reproduzíveis e script de auditoria ELF/MAP) preservando 100% da portabilidade ISO C99 em `include/` e `src/`, compilar e auditar a matriz de alvos prioritários (`esp32`, `esp32s3`, `esp32p4`) e adicionais (`esp32c3`, `esp32c6`) com `CONFIG_EMBEDDED_PIDR_IN_IRAM` desabilitado e habilitado, analisar `fmaf()`, `memcpy()`, `expm1f()`, `__divsf3`, tamanhos reais em 32 bits, revalidar CMake genérico e criar `CURRENT_STATE.md` e `ESP_IDF_INTEGRATION.md`.

### Ambiente ESP-IDF Descoberto e Utilizado

- **SDK**: ESP-IDF `v6.0` (`/Users/jalexdefranca/.espressif/v6.0/esp-idf`, ativado via `source ~/.espressif/v6.0/esp-idf/export.sh`)
- **Toolchains**: `xtensa-esp-elf-gcc` `15.2.0` (`esp-15.2.0_20251204`) e `riscv32-esp-elf-gcc` `15.2.0` (`esp-15.2.0_20251204`)
- **Hardware físico conectado**: Nenhum (`/dev/cu.Bluetooth-Incoming-Port`, `/dev/cu.debug-console` apenas).
- **ESP-IDF 5.x**: Não instalado nesta máquina (compatibilidade `>=5.0` estabelecida por análise técnica).

### Arquivos Criados ou Modificados

- `include/*`, `src/*`: **0 arquivos modificados** (`git diff 356eb38 -- include/ src/` vazio; auditoria estática CLEAN).
- `CMakeLists.txt` (adaptado para modo dual `if(ESP_PLATFORM)` + CMake genérico com suporte a `BUILD_SHARED_LIBS` e erro explícito se `CONFIG_EMBEDDED_PIDR_IN_IRAM=y` em alvo sem suporte).
- `idf_component.yml` (criado — `version: "0.1.0"`, `license: "MIT"`, `idf: ">=5.0"`).
- `Kconfig` (criado — `CONFIG_EMBEDDED_PIDR_IN_IRAM`, padrão `n`).
- `esp_idf/linker.lf` (criado — relocação seletiva `noflash` de `pidr_update`, `pidr_pid_core`, `pidr_resonator_core`, `pidr_anti_windup` e `pidr_lifecycle: pidr_get_sample_id`).
- `examples/esp_idf/pid_basic/` (criado — PID fixo `N=0`, sem buffers ressonantes, AW interno).
- `examples/esp_idf/pidr_multiresonant/` (criado — PIDR 60/180/300 Hz com fase, AW interno, tracking externo com `sample_id` + `cpp_compat_check.cpp`).
- `examples/esp_idf/pidr_iram_relocation/` (criado — `CONFIG_EMBEDDED_PIDR_IN_IRAM=y`, `DRAM_ATTR` em buffers da aplicação, exercita fixo, tracking e variável).
- `scripts/verify_esp_idf_elf.py` (criado — auditoria automatizada de seções ELF, símbolos críticos/não-críticos, instruções FMA, chamadas externas e tamanhos `.map`).
- `docs/development/ESP_IDF_INTEGRATION.md` e `docs/development/CURRENT_STATE.md` (criados).
- `AGENTS.md`, `docs/development/{DECISIONS,ROADMAP,ARCHITECTURE,PORTABILITY_VALIDATION,PROGRESS}.md` (atualizados; criado `ADR-018`).

### Resultados Reais dos Testes e Auditorias

- **Matriz ESP-IDF v6.0 (15/15 builds + `verify_esp_idf_elf.py`)**: **Aprovado** — zero erros de compilação/linkedição e 100% dos símbolos nas seções esperadas:
  - `pidr_iram_relocation` (`IN_IRAM=n` e `IN_IRAM=y`) em **ESP32**, **ESP32-S3**, **ESP32-P4**, **ESP32-C3**, **ESP32-C6** (10 builds).
  - `pid_basic` (`IN_IRAM=n`) em **ESP32**, **ESP32-S3**, **ESP32-P4** (3 builds; custo do código ressonante incorporado: `699–704 B` em `pidr_resonator_core.c.obj`).
  - `pidr_multiresonant` (C + C++ `cpp_compat_check.cpp`, `IN_IRAM=n`) em **ESP32** e **ESP32-P4** (2 builds).
- **Auditoria FMA e dependências externas**:
  - **ESP32 / ESP32-S3**: 18× `madd.s` (hardware fused), `memcpy`/`memset` em ROM, `expm1f` em Flash (só var-dt exp.); `__divsf3` em Flash no ESP32 (só var-dt/Euler legado) e em ROM no ESP32-S3.
  - **ESP32-P4**: 18× `fmadd.s` (hardware fused), `fdiv.s` em hardware, `memcpy` em IRAM, `memset` em ROM, `expm1f` em Flash (só var-dt exp.).
  - **ESP32-C3 / ESP32-C6** (sem FPU): 0 FMA em hardware; `fmaf()` chama `libm` em **Flash** (não cache-off safe para ressonadores/AW sem relocar `libm:s_fmaf`).
- **Delta IRAM da biblioteca (`IN_IRAM=n` → `y`, `-Og`)**: ESP32 `+4.285 B`, ESP32-S3 `+4.309 B`, ESP32-P4 `+3.838 B` (+4 B DRAM `.rodata`), ESP32-C3 `+7.148 B` (+8 B), ESP32-C6 `+7.152 B` (+8 B).
- **Tamanhos reais 32 bits**: `pidr_model_t = 96 B`, `pidr_controller_t = 104 B`, `pidr_workspace_t = 12 B`, `pidr_diagnostics_t = 48 B`, `pidr_resonator_coeff_t = 32 B`, `pidr_resonator_state_t = 8 B`.
- **CMake genérico (host AppleClang 21.0.0)**:
  - Release estática (`build-host`): **23/23 CTest aprovados** (0.27 s).
  - ASan + UBSan (`build-asan`): **23/23 CTest aprovados** (3.59 s).
  - Biblioteca compartilhada (`-DBUILD_SHARED_LIBS=ON -DPIDR_BUILD_TESTS=OFF`): **Aprovado** (`libembedded_pidr.dylib`).
  - Consumidor independente sem `.references/` (C99 e C++17): **Aprovado**.
- **Execução em hardware físico ESP32**: *Não executado / indisponível no ambiente* (nenhuma placa conectada).

### Limitações e Próximo Passo

- Execução em hardware físico ESP32/S3/P4 e teste prático com cache desabilitado permanecem pendentes até disponibilidade de placa (ou Fase 10).
- Aguardar aprovação da **Fase 8** e autorização explícita para iniciar a **Fase 9 — Integração Zephyr RTOS**.

### Commit

- Registrado no commit da Fase 8 (`ab6ff6cd2c87aca39486c32ff803bffd542e9f74`).

---

## Sessão 14 — 2026-12-04 (Fase 9 — Integração nativa com Zephyr RTOS)

- **Fase atual**: Fase 9 — Integração nativa com Zephyr RTOS (**Validada em compilação, linkedição e auditoria ELF/MAP**; execução em hardware físico pendente por ausência de placa conectada)
- **Objetivo da sessão**: Implementar a integração nativa do `embedded_pidr` como módulo Zephyr RTOS (`zephyr/{module.yml,Kconfig,CMakeLists.txt}`, exemplos `examples/zephyr/`, overlays Devicetree para STM32G474 CCM SRAM e STM32H743 ITCM/DTCM, e auditor `scripts/verify_zephyr_elf.py`), preservando 100% da portabilidade ISO C99 em `include/` e `src/`, executar matriz de compilação, testes negativos, auditoria FPU/FMA/dependências/LTO/ABI/pilha e revalidar CMake genérico e ESP-IDF v6.0.

### Ambiente Zephyr Descoberto e Utilizado

- **Zephyr RTOS**: `4.4.99` (`v4.4.0-3838-gab92232cfcd1`, ativado via `source ~/.zephyr/exports.sh`)
- **Zephyr SDK / Toolchain**: `zephyr-sdk-1.0.1` (`arm-zephyr-eabi-gcc 14.3.0`, GNU ld `2.43.1`), West `v1.5.0`, CMake `4.5.0`, DTC `1.8.1`, Python `3.13.13`
- **Hardware físico conectado**: Nenhum (`/dev/cu.Bluetooth-Incoming-Port`, `/dev/cu.debug-console` apenas).
- **Versão mínima proposta**: `>= 3.7 LTS` (por `zephyr_code_relocate()` com `NOKEEP`/`FILTER` e `dt_comp_path()`/`zephyr,memory-region`; compatibilidade por análise; compilação empírica executada em `4.4.99`).

### Arquivos Criados ou Modificados

- `include/*`, `src/*`: **0 arquivos modificados** (`git diff ab6ff6c -- include/ src/` vazio; auditoria estática CLEAN).
- `zephyr/module.yml`, `zephyr/Kconfig`, `zephyr/CMakeLists.txt` (criados — módulo nativo Zephyr, relocação `CONFIG_EMBEDDED_PIDR_RELOCATE=n` padrão, `AUTO` ITCM→CCM executável e `MANUAL` validado, `NOKEEP`, `FILTER ".*pidr_get_sample_id"`, bloqueios anti double-counting STM32G4, ECC ITCM STM32H7, e regiões não executáveis).
- `examples/zephyr/pid_basic/` (criado — PID fixo `N=0` em Flash).
- `examples/zephyr/pidr_multiresonant/` (criado — PIDR 60/180/300 Hz com fase, AW interno e tracking `sample_id`).
- `examples/zephyr/pidr_relocation/` (criado — `prj.conf`, `prj_relocate.conf`, `prj_dtcm.conf`, `boards/nucleo_g474re.overlay`, `boards/nucleo_h743zi.overlay`).
- `scripts/verify_zephyr_elf.py` (criado — auditoria automatizada de regiões `MEMORY`, VMA/LMA, `data_copy_xip_relocation`, símbolos críticos/não-críticos, `vfma.f32`, chamadas externas, veneers e tamanhos `.map`).
- `docs/development/ZEPHYR_INTEGRATION.md` (criado) e `docs/development/{CURRENT_STATE,DECISIONS,ROADMAP,ARCHITECTURE,PORTABILITY_VALIDATION,PROGRESS}.md` (atualizados; criado `ADR-019`).

### Resultados Reais dos Testes e Auditorias

- **Matriz Zephyr (`4.4.99`, 9/9 configurações + `verify_zephyr_elf.py`)**: **Aprovado** em todas:
  - `nucleo_g474re` (`pidr_relocation` Flash, CCM `AUTO`, CCM `MANUAL` `RODATA=n`, `pid_basic`, `pidr_multiresonant`).
  - `nucleo_h743zi` (`pidr_relocation` Flash, ITCM+SRAM, ITCM+DTCM).
  - `nucleo_f446ze` (`pid_basic`, alvo genérico sem TCM).
- **Testes negativos da relocação (7/7)**: **Aprovado** — todos rejeitados com `FATAL_ERROR` sem fallback silencioso (região inexistente, `DTCM`, `FLASH`, alvo sem TCM em `AUTO`, CCM somente-dados em `nucleo_f429zi`, `sram0` 128 KiB sobreposto a `ccm0@0x10000000` no STM32G474, `ITCM` sem `chosen { zephyr,itcm }` no STM32H743).
- **Auditoria FPU/FMA/dependências/LTO/ABI/pilha**:
  - Cortex-M4F (`-mfpu=fpv4-sp-d16 -mfloat-abi=hard`) e Cortex-M7 (`-mfpu=fpv5-d16 -mfloat-abi=hard`): **18× `vfma.f32`** em hardware; zero chamadas a `libm fmaf()`.
  - Veneers identificados em CCM/ITCM: `__memcpy_veneer` → `memcpy` em Flash (apenas `N > 0`) e `__expm1f_veneer` → `expm1f` em Flash (apenas modo variável).
  - LTO no Zephyr: `config LTO` declara `depends on !CODE_DATA_RELOCATION` (mutuamente exclusivos no Zephyr; `NOKEEP` + `--gc-sections` validado em CCM/ITCM).
  - ABI ARM Cortex-M: `pidr_model_t = 84 B` (-12 B vs ESP-IDF por short enums AAPCS), `pidr_controller_t = 104 B`, `pidr_workspace_t = 12 B`, `pidr_diagnostics_t = 48 B`, `pidr_resonator_coeff_t = 32 B`, `pidr_resonator_state_t = 8 B`.
  - Pilha estática (`-fstack-usage -Os` Cortex-M4F): `pidr_update` máx. `132 B` na cadeia, `pidr_apply_tracking*` máx. `56 B`, `pidr_get_sample_id = 0 B`, `pidr_prepare` máx. `384 B`.
- **Revalidação de integrações anteriores**:
  - CMake genérico Release (`23/23 CTest`, 0.30 s), ASan+UBSan (`23/23 CTest`, 3.95 s), biblioteca compartilhada (`libembedded_pidr.dylib`): **Aprovado**.
  - ESP-IDF v6.0 representativo (`esp32` IRAM + `verify_esp_idf_elf.py`): **VERIFICATION PASSED** (`IRAM=4285 B, FLASH_TEXT=6167 B`).
- **Execução em hardware físico STM32G474 / STM32H743**: *Não executado / indisponível no ambiente* (nenhuma placa conectada).

### Limitações e Próximo Passo

- Validação em hardware físico STM32G474 / STM32H743 e benchmarks definitivos de ciclos/latência/jitter pertencem à **Fase 10**.
- Aguardar aprovação da **Fase 9** e autorização explícita para iniciar a **Fase 10 — Benchmarks em microcontroladores e otimização final**.

### Commit

- Registrado no commit da Fase 9 (ver `git log -n 1`).


---

## Sessão 15 — 2026-12-04 (Fase 10A — Infraestrutura de benchmarks embarcados)

- **Fase atual**: Fase 10A — Infraestrutura de benchmarks embarcados (**Validada em host, compilação cruzada e auditoria ELF/MAP**; execução física em MCU reservada à Fase 10B)
- **Objetivo da sessão**: Construir a infraestrutura completa e compartilhada de benchmarks embarcados e validação numérica (`benchmarks/{common,generic,esp_idf,zephyr}` + `scripts/analyze_benchmarks.py`), preservar integralmente `include/` e `src/` em ISO C99, investigar empiricamente a diferença ABI de `sizeof(pidr_model_t)`, compilar e auditar via ELF/MAP as matrizes ESP-IDF v6.0 e Zephyr 4.4.99 e documentar o protocolo de otimizações para a Fase 10B.

### Arquivos Criados ou Modificados

- `include/*`, `src/*`: **0 arquivos modificados** (`git diff ce00501 -- include/ src/` vazio).
- `benchmarks/common/pidr_bench_common.h`, `pidr_bench_stats.c`, `pidr_bench_cases.c`, `pidr_bench_validation.c`, `pidr_bench_orig_compare.c` (criados — núcleo C99 portátil sem `malloc`, 46 casos padronizados `N=0..128`, 10 casos de comparação com originais fixados, verificação de caminhos em runtime, hash FNV-1a dos coeficientes, validação `V1..V9` com 2.453 verificações, CSV de 43 colunas).
- `benchmarks/generic/bench_generic_runner.c` e `tests/CMakeLists.txt` (criado runner unificado no host + teste `test_phase10a_bench_validation`).
- `benchmarks/esp_idf/` (`CMakeLists.txt`, `sdkconfig*.defaults`, `main/{CMakeLists.txt,Kconfig.projbuild,main.c}`) — `esp_cpu_get_cycle_count()`, Core 0, `DRAM_ATTR`, presets Flash/IRAM/`-O2`/`-O3`/`-Os`/`-Og`/critical e comparação opcional com `.references/`.
- `benchmarks/zephyr/` (`CMakeLists.txt`, `Kconfig`, `prj*.conf`, `boards/{nucleo_g474re,nucleo_h743zi}.overlay`, `src/main.c`) — `DWT->CYCCNT` com desbloqueio `LAR` no Cortex-M7, `__dtcm_bss_section`, presets Flash/CCM/ITCM/DTCM/`-O2`/`-O3`/`-Os`/`-Og`/LTO-Flash.
- `scripts/analyze_benchmarks.py` (criado — parser/validador CSV `--strict`, auditor de `coeff_hash` e gerador de tabelas Markdown).
- `docs/development/BENCHMARK_INFRASTRUCTURE.md` (criado) e `docs/development/{CURRENT_STATE,ROADMAP,PROGRESS}.md` (atualizados).

### Resultados Reais dos Testes e Auditorias

- **Host CTest (AppleClang 21.0.0, Release e ASan+UBSan)**: **24/24 testes aprovados** (incluindo `test_phase10a_bench_validation`: `2.453/2.453` checks PASS, `worst_abs = 7.698e-06`, `worst_norm = 9.357e-07`, `coeff_digest = 0x52bd540d`).
- **Runner host completo + `scripts/analyze_benchmarks.py --strict`**: **Aprovado** — `56/56` linhas CSV válidas (`46` `embedded_pidr` + `10` originais), `path_verified == 1` em 100% dos casos, aprovado também sob ASan+UBSan.
- **Matriz ESP-IDF v6.0 (7/7 builds + `verify_esp_idf_elf.py`)**: **Aprovado** (`esp32-flash-o2`, `esp32-iram-o2`, `esp32-iram-o3-orig`, `esp32s3-flash-o2`, `esp32s3-iram-o2`, `esp32p4-flash-os`, `esp32p4-iram-o2` — 100% `VERIFICATION PASSED`, 18–19× HW FMA).
- **Matriz Zephyr 4.4.99 (7/7 builds + `verify_zephyr_elf.py`/ELF `nm`)**: **Aprovado** (`g474-flash-o2`, `g474-ccm-o2`, `g474-ccm-o3`, `g474-flash-lto`, `h743-flash-o2`, `h743-itcm-sram`, `h743-itcm-dtcm` com todos os 7 buffers de benchmark `9.956 B` confirmados em `DTCM` `0x20000000..0x200026e3` e `18× vfma.f32`).
- **Investigação ABI `sizeof(pidr_model_t)`**: confirmado empiricamente que `84 B` (Zephyr ARM) vs `96 B` (ESP-IDF Xtensa/RISC-V) resulta exclusivamente de `-fshort-enums` (`-fno-short-enums` em ARM produz `96 B`; `-fshort-enums` em RISC-V produz `84 B`).
- **Execução em hardware físico (ESP32/S3/P4 e STM32G474/H743)**: *Não executado / reservado à Fase 10B* (nenhuma placa conectada; zero valores de desempenho fabricados).

### Limitações e Próximo Passo

- Medições físicas em hardware real, comparação empírica de `coeff_hash` entre MCUs e avaliação experimental das otimizações pertencem à **Fase 10B**.
- Aguardar aprovação da **Fase 10A** e disponibilidade de hardware para iniciar a **Fase 10B**.

### Commit

- Registrado no commit da Fase 10A (ver `git log -n 1`).


---

## Sessão 16 — 2026-12-04 (Fase 10B — Auditoria técnica final e preparação para lançamento)

- **Fase atual**: Fase 10B — Auditoria técnica final e preparação para lançamento (**Validada**; primeira versão pública independente de hardware físico conforme `ADR-020`; aguardando autorização para iniciar a **Fase 11**)
- **Objetivo da sessão**: Reorganizar as fases restantes (10A, 10B, 11 e futura Fase 12), auditar integralmente o núcleo C99 (`include/`, `src/`) e a API pública (`embedded_pidr.h`), reexecutar a validação independente de hardware (incluindo GNU GCC 16.2.0), auditar integrações, benchmarks, organização do repositório e licenciamento, consolidar memória/compatibilidades/dependências do caminho crítico em `docs/development/RELEASE_READINESS.md` e atualizar toda a documentação persistente sem alterar o núcleo funcional.

### Arquivos Criados ou Modificados

- `include/*`, `src/*`: **0 arquivos modificados** (`git diff 356eb38 -- include/ src/` vazio — congelamento funcional integralmente preservado desde a Fase 7).
- `docs/development/RELEASE_READINESS.md` (criado — classificação objetiva dos requisitos, 0 bloqueadores reais, matriz de compatibilidade, consumo consolidado de memória, dependências externas do caminho crítico, lista de símbolos públicos, plano de documentação e CI da Fase 11).
- `docs/development/ROADMAP.md` (atualizado — reorganização 10A/10B/11 + nova seção detalhada da futura **Fase 12**).
- `docs/development/DECISIONS.md` (atualizado — adicionado `ADR-020`).
- `docs/development/CURRENT_STATE.md`, `docs/development/REQUIREMENTS.md`, `docs/development/ARCHITECTURE.md`, `docs/development/PORTABILITY_VALIDATION.md`, `docs/development/BENCHMARK_INFRASTRUCTURE.md`, `AGENTS.md`, `docs/development/PROGRESS.md` (atualizados).

### Resultados Reais dos Testes e Auditorias

- **Auditoria do núcleo C99 (`include/`, `src/`) e API pública (`embedded_pidr.h`)**: **Aprovada** — 0 defeitos bloqueadores, 0 tokens proibidos, todas as 14 funções públicas implementadas conforme contrato. Registradas melhorias cosméticas de Doxygen (`PIDR_AW_EULER_LEGACY`, `actual_output` sem clamp, distinção pré-AW vs estado interno em `pidr_diagnostics_t`, remoção de `"Phases 3–6"`) e `help` de `Kconfig` para a Fase 11 sem alterar código/ABI.
- **AppleClang 21.0.0 (`arm64-apple-darwin27.2.0`)**:
  - Warnings estritos C99 (`-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wcast-qual -Wundef`): **0 warnings**.
  - Release: **24/24 CTest aprovados** (`4.88 s`).
  - Debug: **24/24 CTest aprovados** (`4.74 s`).
  - ASan + UBSan: **24/24 CTest aprovados** (`6.74 s`).
  - Numérica prolongada (`PIDR_BUILD_LONG_TESTS=ON`): **1/1 aprovado** (`0.38 s`).
  - Biblioteca estática (`libembedded_pidr.a`) e compartilhada (`libembedded_pidr.dylib`) com `PIDR_BUILD_TESTS=OFF`: **Aprovadas**.
  - Consumidores externos C99 e C++17 em cópia isolada **sem `.references/`**: **Aprovados** (`ext_c99_out=1.501000`, `ext_cpp17_out=1.014548`).
- **GNU GCC 16.2.0 (`/opt/homebrew/bin/gcc-16` / `g++-16`)**:
  - Warnings estritos C99: **0 warnings**.
  - Release: **24/24 CTest aprovados** (`4.69 s`).
- **LLVM Clang avulso (Linux), `clang-tidy`, `cppcheck`, ESP-IDF 5.x, Zephyr 3.7 LTS**: *Não disponíveis neste host / pendentes para CI da Fase 11*.
- **Scripts de auditoria (`verify_esp_idf_elf.py`, `verify_zephyr_elf.py`, `analyze_benchmarks.py`)**: sintaxe validada (`py_compile` OK); evidências ELF/MAP das Fases 8, 9 e 10A integralmente preservadas.
- **Organização do repositório e licenciamento**: 0 caminhos absolutos locais no código/scripts/exemplos/benchmarks; `.gitignore` cobre corretamente todos os artefatos de build; `idf_component.yml` declara `MIT`; ausência do arquivo raiz `LICENSE` registrada como entregável pendente da Fase 11 (confirmar titular/ano).
- **Execução em hardware físico**: *Não executada / transferida para a futura Fase 12 (`ADR-020`)*.

### Limitações e Próximo Passo

- Nenhum bloqueador técnico para avançar à **Fase 11** (Documentação pública, exemplos finais, licença, `CHANGELOG.md` e GitHub Actions).
- Aguardar aprovação da **Fase 10B** e autorização explícita para iniciar a **Fase 11** (e confirmação do titular de copyright/ano para o arquivo `LICENSE`).

### Commit

- Registrado no commit da Fase 10B (ver `git log -n 1`).

---

## Sessão 17 — 2026-12-04 (Fase 11 — Documentação pública, CI e preparação da versão 0.1.0)

- **Fase atual**: Fase 11 — Documentação pública, CI e preparação da versão `0.1.0` (**Validada**; encerra o ciclo atual de desenvolvimento técnico; publicação remota aguarda autorização explícita; Fase 12 adiada conforme `ADR-020`)
- **Commit base**: `fe30c63f75286314a5175f8b8a5f6ac814c84505` (Fase 10B)

### Arquivos Criados ou Modificados

- **Congelamento funcional**: `src/*` **0 linhas alteradas** (`git diff fe30c63 -- src/` vazio); `include/embedded_pidr.h` atualizado **exclusivamente** em comentários Doxygen e cabeçalho SPDX-License-Identifier (sem alterar declarações, tipos, assinaturas ou layout de structs).
- **Licenciamento, versão e organização**: `LICENSE` (MIT, `Copyright (c) 2026 Smart Sensing`), `NOTICE` (atribuições a `esp_pid`, `esp_pr`, `esp_anti_windup`), `CHANGELOG.md` (`0.1.0`), `Doxyfile`, `.gitignore` (`__pycache__/`, `docs/api/html/`), `Kconfig` (incluindo `pidr_get_sample_id` no texto `help`), `zephyr/Kconfig` e `zephyr/CMakeLists.txt` (harmonização de copyright).
- **Exemplos públicos genéricos**: `examples/generic/{CMakeLists.txt,pid_pure.c,pr_pure.c,pidr_multiresonant.c,cpp_consumer.cpp}`.
- **Documentação pública**: `README.md` (EN), `README.pt-br.md` (PT-BR), `docs/user/images/{pidr_block_diagram.svg,sogi_tustin_incremental.svg}`, `docs/user/{QUICK_START.md,QUICK_START.pt-br.md,API_REFERENCE.md,MATHEMATICAL_ARCHITECTURE.md,ANTI_WINDUP.md,EXTERNAL_TRACKING.md,MEMORY_SIZING.md,CMAKE_INTEGRATION.md,ESP_IDF_INTEGRATION.md,ZEPHYR_INTEGRATION.md,MIGRATION_GUIDE.md,BENCHMARKS.md,VALIDATION_AND_LIMITATIONS.md}`.
- **Integração Contínua**: `.github/workflows/{host-matrix.yml,esp-idf.yml,zephyr.yml}`.
- **Documentação persistente**: `docs/development/{CURRENT_STATE.md,ROADMAP.md,ARCHITECTURE.md,RELEASE_READINESS.md,PROGRESS.md}`.

### Resultados Reais dos Testes e Auditorias

- **Auditoria de congelamento e independência**: `git diff fe30c63 -- src/` = `0` linhas; `0` tokens proibidos em `include/` e `src/`; `0` caminhos absolutos locais em `examples/`.
- **Scripts Python e Workflows YAML**: `py_compile` aprovado para `analyze_benchmarks.py`, `verify_esp_idf_elf.py` e `verify_zephyr_elf.py`; `PyYAML` estrito aprovado nos 3 workflows em `.github/workflows/` *(workflows ainda não executados remotamente no GitHub Actions)*.
- **Links internos Markdown**: **81/81 links internos verificados** sem quebras em 16 arquivos (`README.md`, `README.pt-br.md`, `CHANGELOG.md`, `docs/user/*.md`).
- **Host — AppleClang 21.0.0**:
  - Release + `PIDR_BUILD_LONG_TESTS=ON`: **24/24 CTest aprovados** (`4.87 s`).
  - Debug + ASan + UBSan: **24/24 CTest aprovados**.
  - Biblioteca compartilhada (`BUILD_SHARED_LIBS=ON`) + 4 exemplos genéricos (`pid_pure`, `pr_pure`, `pidr_multiresonant`, `cpp_consumer`) **sem `.references/`**: **Aprovados**.
- **Host — GNU GCC 16.2.0 (`/opt/homebrew/bin/gcc-16`)**:
  - Warnings estritos C99 (`-Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wcast-qual -Wundef`): **0 warnings**.
  - Release: **24/24 CTest aprovados** (`4.26 s`).
- **Compilação cruzada e ELF/MAP representativa**:
  - ESP-IDF v6.0 (`examples/esp_idf/pidr_iram_relocation`, `esp32s3`, `CONFIG_EMBEDDED_PIDR_IN_IRAM=y`): build + `verify_esp_idf_elf.py` **VERIFICATION PASSED** (`18× HW FMA`, `4.309 B` IRAM / `6.171 B` Flash).
  - Zephyr 4.4.99 (`nucleo_g474re`, `nucleo_h743zi`, `nucleo_f446ze`): matriz completa + 7/7 testes negativos preservados das Fases 9 e 10A (workspace Zephyr não encontrado no caminho padrão nesta sessão; somente 1 linha de comentário copyright ajustada em `zephyr/`).
- **Doxygen**: não instalado no host (opcional, não dependência de produção).
- **Execução física em hardware**: *Não executada / adiada para a Fase 12 (`ADR-020`)*.

### Pendências de Publicação

- Confirmação formal do titular de copyright (`Copyright (c) 2026 Smart Sensing`).
- Autorização explícita para `git push`, criação da tag `v0.1.0`, GitHub Release, primeira execução remota dos workflows CI e publicação opcional no ESP Component Registry.
