# Finalização normal dentro do prazo rígido — 30/11/2026

Base: `7f4eecf0ce5b8990857ffccf67b8dfce69764c7f`. PR #2 permanece DRAFT,
aberta e sem merge. Esta correção não executa a planta, não cria autorização
operacional e não reclassifica a preparação anterior como aprovada.

## Falha e causa

Dados informados pelo operador no `ipt-sim-01`, ainda sem nova execução:

- Run ID `0fba8fd740c4485da0ec7eaf1bb7095b`;
  `/home/marcus/nav2-armed-sync.O1HCwwRl/prepare-normal`.
- Imagem `sha256:0a790814aed6092b8ca1b4494d30585a9115d2697813a26a1c7f193792018cfb`.
- ARMING: `4806.517528233`; READY_READ_ONLY: `4809.466755997`.
- `WALL_DURATION_LIMIT`: `4986.517193137`, aproximadamente 180 s após
  a inicialização do adaptador. Supervisor em FINALIZING: `4986.573560137`.
- Resumo da sessão ausente; arquivos de telemetria presentes; zero publishers,
  container encerrado e credencial X11 revogada. Resultado continua **FAILED**.

O guard C++ corretamente limita sua própria vida a 180 s. A sessão também
esperava a duração integral antes de começar o encerramento, sem reservar o
flush do observer. Seu teste de duração usava um instante capturado antes das
leituras e validações do ciclo. I/O e escalonamento podiam fazer o guard vencer
antes da próxima decisão da sessão. O host ainda permitia `duration + 5` no
laço, mas continha imediatamente uma falha terminal; isso pode interromper a
sessão antes da gravação do resumo. Arquivos de telemetria isolados não provam R1.

A evidência fornecida não identifica qual atraso de escalonamento ocorreu.
A ausência de reserva é demonstrável no código e reproduzida sinteticamente;
não se atribui essa falha ao observer nem ao sincronismo DDS anteriormente corrigido.

## Alteração mínima e contrato

| Ponto | Comportamento novo |
| --- | --- |
| `commissioning_supervision.py`: plano e validação de conclusão | Origem monotônica comum registrada pelo host imediatamente antes de iniciar o container; conclusão normal planejada e prazo absoluto separados. |
| `commissioning_session.py`: laço e `finalize_processes` | Preparação normal começa a encerrar em `origem + duração − 5 s`. Planta encerrada primeiro; observer recebe SIGINT e dispõe de no máximo 2 s, sempre limitado pelo prazo absoluto. Heartbeats FINALIZING continuam. |
| `commissioning.py`: supervisão e confirmação | Prazo absoluto `origem + duração`, sem `+5`. Confirma resumo, telemetria, ausência de falhas, contenção e revogação X11 antes de registrar conclusão normal. |
| Validação terminal compartilhada | Releitura das evidências de falha, inclusive eventos do adaptador que possam anteceder o heartbeat. Um FAULT tardio impede sucesso. |
| `check_r1_evidence.py` | Revalida o timing arquivado, resultado da sessão, telemetria, falhas persistidas e revogação X11. Drills SIGSTOP não dependem de finalização normal impossível. |

Para `--duration 180`, os valores são **175 s planejados / 180 s absolutos**,
medidos desde a origem registrada pelo host. Os 5 s ficam dentro dos 180 s:
até 2 s para o observer e 3 s de margem para escalonamento, resumos, confirmação
do host, contenção e X11. A margem não garante escalonamento do sistema
operacional. Atraso que esgote o orçamento causa falha; não concede tempo extra.

Um atraso pequeno pode fazer a finalização começar depois de 175 s se ainda
houver orçamento. O instante real fica registrado. Um salto até o prazo
absoluto continua produzindo `WALL_DURATION_LIMIT`. O campo legado
`reason=DURATION_LIMIT_REACHED` significa conclusão no instante normal
planejado, nunca perdão do prazo de segurança.

Falhas de sensores, grafo, GID, lease, heartbeat ou processo continuam terminais.
A planta é encerrada antes da coleta final; o envelhecimento natural de dados
após esse encerramento deliberado não é uma nova amostra inválida. Erros reais
persistidos, saída não zero do observer, falta/corrupção de resumo, identidade
incorreta e timeout continuam impedindo R1. Coletar o log Docker pode ocorrer
depois da confirmação de contenção; isso não prolonga a vida da planta nem o
prazo de confirmação normal.

O adaptador C++, sua janela de 100 ms, requalificação ARMED, geometria, limites,
autoridade e watchdogs não mudam nesta correção. Também permanecem intactos o
modo Xvfb, a autenticação X11, os parâmetros Nav2 e a planta prospectiva.

## Validação offline

**801 testes PASS; 22 métodos de regressão novos; zero falhas, erros ou skips.**
Comando: `python3 -m unittest discover -s tests -v`. Core C++ real compilado
pelos testes existentes; nenhum processo ROS/Docker ou preparação no host foi
iniciado. `git diff --check` passou.

[Resumo verificável](evidence/normal_completion_offline_summary.json) e
[log integral](evidence/normal_completion_unit_tests.log).
As regressões cobrem a preparação normal de 180 s em relógio sintético,
proximidade do prazo, atraso de escalonamento, flush/timeout do observer,
telemetria ausente, falha durante encerramento e impossibilidade de declarar
sucesso após FAULT. As regressões anteriores de sincronização ARMED e contenção
continuam obrigatórias. Estes testes não substituem o build e a coleta na nova
imagem do `ipt-sim-01`.

## Procedimento local — aguardar autorização read-only de Marcus

**Os comandos abaixo são o plano de validação, não uma autorização para executá-lo.**
Não iniciar nova preparação no host antes de Marcus revisar a correção e
autorizar explicitamente esta validação read-only. Não há comando operacional,
START ou geração de autorização neste procedimento.

Preservar integralmente `/home/marcus/nav2-armed-sync.O1HCwwRl/` e
`/home/marcus/nav2-endpoint-diagnostic.Oot8FwYf/`, incluindo as duas tentativas
dinâmicas falhas, imagens, logs, Run IDs e autorizações consumidas. Não remover
`authorization.used`, sobrescrever resultados nem repetir uma pasta de saída.

### 1. Checkout isolado, diagnóstico X11 e build/probe com cache

Após a autorização read-only, executar em terminal da sessão gráfica local
de Marcus, sem sudo e preservando DISPLAY/XAUTHORITY. Informar o SHA completo
publicado com esta correção. O checkout anterior não recebe checkout/reset.

```bash
read -r -p 'SHA completo publicado da correção de finalização: ' deadline_commit
(
  set -euo pipefail
  [[ "$deadline_commit" =~ ^[0-9a-f]{40}$ ]]
  test "$deadline_commit" != 7f4eecf0ce5b8990857ffccf67b8dfce69764c7f
  previous_repo=/home/marcus/nav2-armed-sync.O1HCwwRl/gps_truck_nav
  test -d "$previous_repo"
  deadline_root=$(mktemp -d "$HOME/nav2-normal-deadline.XXXXXXXX")
  printf 'GUARDE ESTA PASTA: %s\n' "$deadline_root"
  printf '%s\n' "$deadline_commit" > "$deadline_root/checkout_commit.txt"
  git -C "$previous_repo" fetch origin engineering/2026-10-preflight-gates \
    2>&1 | tee "$deadline_root/fetch.log"
  git -C "$previous_repo" merge-base --is-ancestor "$deadline_commit" FETCH_HEAD
  git -C "$previous_repo" merge-base --is-ancestor \
    7f4eecf0ce5b8990857ffccf67b8dfce69764c7f "$deadline_commit"
  GIT_LFS_SKIP_SMUDGE=1 git -C "$previous_repo" worktree add --detach \
    "$deadline_root/gps_truck_nav" "$deadline_commit" \
    2>&1 | tee "$deadline_root/checkout.log"
  cd "$deadline_root/gps_truck_nav"
  git lfs checkout 2>&1 | tee "$deadline_root/lfs_checkout.log"
  git lfs fsck 2>&1 | tee "$deadline_root/lfs_fsck.log"
  test "$(git rev-parse HEAD)" = "$deadline_commit"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -I tools/auto_tuning/desktop_display.py diagnose \
    --output-dir "$deadline_root/display-diagnostic" \
    2>&1 | tee "$deadline_root/display-diagnostic-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$deadline_root/gps_truck_nav" --output-dir "$deadline_root/build" \
    2>&1 | tee "$deadline_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$deadline_root/gps_truck_nav" --build-dir "$deadline_root/build" \
    --output-dir "$deadline_root/probe" --navigation-profile candidate20kmh \
    2>&1 | tee "$deadline_root/probe-console.log"
)
```

Exigir `DISPLAY_DIAGNOSTIC_PASS`, `IMAGE_VALIDATED` e
`OBSERVATIONS_COLLECTED`. O build usa o cache Docker disponível; não usar
`--no-cache`, prune, remoção de imagens ou reinício do daemon. Os scripts da
imagem mudaram: provas da imagem antiga não aprovam esta imagem.
Se qualquer etapa falhar, conservar a pasta e interromper a sequência.

### 2. Três preparações desktop na nova imagem

Cada chamada cria uma sessão/Run ID novo. As duas janelas nativas permitem
observar a simulação estacionária. A preparação normal deve iniciar sua
finalização aproximadamente 175 s após a origem do host, sem publishers de
atuação. Os drills encerram antes disso quando a contenção é demonstrada.

```bash
read -r -p 'Pasta completa nav2-normal-deadline desta tentativa: ' deadline_root
(
  set -euo pipefail
  cd "$deadline_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$deadline_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  for drill in none adapter session; do
    case "$drill" in none) name=normal ;; *) name="$drill" ;; esac
    test ! -e "$deadline_root/prepare-$name"
    /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
      --repo "$deadline_root/gps_truck_nav" --build-dir "$deadline_root/build" \
      --probe-dir "$deadline_root/probe" --output-dir "$deadline_root/prepare-$name" \
      --gui-mode desktop --fault-drill "$drill" --duration 180 \
      2>&1 | tee "$deadline_root/prepare-$name-console.log"
  done
  /usr/bin/python3 -I tools/auto_tuning/check_r1_evidence.py \
    --root "$deadline_root" --output "$deadline_root/r1_evidence_review.json" \
    2>&1 | tee "$deadline_root/r1-review-console.log"
)
```

Uma falha interrompe a sequência. Não trocar a razão por sucesso, estender a
duração ou copiar um resumo de outra sessão. Encaminhar os artefatos da falha.

### 3. Inspeção legível por máquina dos prazos e resultados

O bloco somente lê evidências já existentes e escreve um relatório novo.
Também serve para inspecionar a preparação normal caso a sequência tenha parado.

```bash
read -r -p 'Pasta completa nav2-normal-deadline a inspecionar: ' deadline_root
/usr/bin/python3 -I - "$deadline_root" <<'PY'
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
rows = []
for name in ('prepare-normal', 'prepare-adapter', 'prepare-session'):
    directory = root / name
    report_path = directory / 'commissioning_report.json'
    if not report_path.is_file():
        rows.append({'preparation': name, 'status': 'REPORT_MISSING'})
        continue
    report = json.loads(report_path.read_text())
    plan = report.get('deadline_plan') or {}
    timing = report.get('completion_timing') or {}
    origin = plan.get('started_monotonic_s')
    def elapsed(value):
        return value - origin if isinstance(value, (int, float)) and isinstance(origin, (int, float)) else None
    rows.append({
        'preparation': name, 'run_id': report.get('run_id'),
        'status': report.get('status'), 'reason': report.get('reason'), 'error': report.get('error'),
        'image_id': report.get('image_id'), 'deadline_plan': plan,
        'planned_elapsed_s': elapsed(plan.get('planned_completion_monotonic_s')),
        'hard_elapsed_s': elapsed(plan.get('hard_deadline_monotonic_s')),
        'normal_start_elapsed_s': elapsed(timing.get('normal_completion_started_monotonic_s')),
        'plant_stop_elapsed_s': elapsed(timing.get('plant_stop_requested_monotonic_s')),
        'finalization_finished_elapsed_s': elapsed(timing.get('finalization_finished_monotonic_s')),
        'host_confirmed_elapsed_s': elapsed(report.get('normal_completion_confirmed_monotonic_s')),
        'telemetry_finalization': report.get('telemetry_finalization'),
        'normal_telemetry_confirmed': report.get('normal_telemetry_confirmed'),
        'actuator_publishers_created': report.get('actuator_publishers_created'),
        'containment': report.get('containment'), 'display_cleanup': report.get('display_cleanup'),
        'fault_drill_passed': report.get('fault_drill_passed'),
        'fault_to_host_containment_wall_s': report.get('fault_to_host_containment_wall_s'),
    })
result = {'read_only_evidence': rows, 'movement_authorized': False}
with (root / 'deadline_inspection.json').open('x') as stream:
    json.dump(result, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps(result, indent=2, allow_nan=False))
PY
```

O uso de `open('x')` preserva uma inspeção anterior; não apagar resultados para
repetir esse bloco. O validador R1 continua sendo a verificação objetiva, não
apenas a apresentação dos campos acima.

### 4. Cancelamento independente

Em outro terminal, informar a pasta exata da preparação ativa. O comando
verifica a identidade e encerra somente o container dessa sessão. Um
cancelamento não é uma preparação normal aprovada.

```bash
read -r -p 'Pasta completa da preparação ativa a encerrar: ' deadline_session
(
  set -euo pipefail
  test -f "$deadline_session/manifest.json"
  deadline_root=$(dirname "$deadline_session")
  /usr/bin/python3 -I "$deadline_root/gps_truck_nav/tools/auto_tuning/commissioning.py" stop \
    --session-dir "$deadline_session"
  /usr/bin/python3 -I "$deadline_root/gps_truck_nav/tools/auto_tuning/commissioning.py" status \
    --session-dir "$deadline_session"
)
```

## Critérios objetivos e artefatos

- Normal: `PREPARATION_COLLECTED`, `DURATION_LIMIT_REACHED`, `error=null`,
  `read_only_ready_observed=true`, `normal_telemetry_confirmed=true` e
  telemetria `VERIFIED`. Resumo do observer `TELEMETRY_COLLECTED`, `error=null`,
  Run ID/trial corretos e saída zero; resumo da sessão com código zero.
- Plano de 175/180 s; ordem dos timestamps válida; confirmação do host
  estritamente anterior ao prazo absoluto. Nenhum FAULT persistido, mesmo
  que exista um resumo de telemetria válido.
- Nas três preparações: zero publishers de atuação; container exato encerrado
  com `Running=false`, `Pid=0`; X11 `DESKTOP_ACCESS_REVOKED`, credencial removida,
  Run ID correspondente e retorno zero do guardião.
- Drills adaptador/supervisor: falha injetada identificada, contenção em menos
  de 3 s na mesma imagem e modalidade desktop; a ausência de finalização normal
  após SIGSTOP não é reaproveitada como uma aprovação de telemetria.
- Consolidação `R1_READ_ONLY_VALIDATED`. Qualquer quebra mantém o bloqueio.

Conservar a pasta nova inteira: SHA/checkout e logs LFS, diagnóstico X11,
build/probe, três manifests/reports e consoles, planos e completion_timing,
`session_summary.json`, guard heartbeats/faults, adapter events/heartbeats,
JSONL e resumo do observer, `containment.json`, `display_cleanup.json`,
`r1_evidence_review.json` e `deadline_inspection.json`. Não incluir segredos
X11 em pacotes de evidência nem modificar os arquivos antigos.

R1 aprovado continua sendo evidência read-only. Não autoriza terceiro ensaio,
movimento ou reutilização de autorização. Gate 0 e Gate 1 permanecem
`NOT_YET_VERIFIED`; qualquer ensaio dinâmico exige nova decisão humana posterior.
