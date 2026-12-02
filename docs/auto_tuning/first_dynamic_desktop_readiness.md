# Primeiro trecho retilíneo — prontidão e desktop nativo

Esta entrega prepara um único ensaio em simulação. **Não executar movimento,
criar/preencher autorização operacional ou chamar `execute` durante a coleta
read-only abaixo.** PR #2 permanece DRAFT, sem merge; Gates 0/1 permanecem
`NOT_YET_VERIFIED`.

Base comprovada pelo operador no ipt-sim-01:
`fd552cb26ab0613c7506261e566eca8ad2721a68`, em
`/home/marcus/nav2-gdm-fix.hwtYgB4A/`. Build, probe, R1 e desktop interativo
foram aprovados; contenções desktop de 0,887 s (adaptador) e 0,938 s
(supervisor), sem publishers de atuação. Essas evidências continuam válidas
para aquela imagem; não aprovam a identidade nova desta entrega.

O procedimento futuro solicita somente avanço retilíneo: rampa de 0,1 m/s²
por 3 s, patamar de 0,3 m/s por 8 s, desaceleração por 3 s e observação em zero.
A integral nominal é aproximadamente 3,3 m. O limite de 10 m é um envelope de
contenção e inspeção; **não é a distância desejada**. Não há curva, ré, teleop,
goal Nav2 ou MPPI neste ensaio.

## 1. Checkout isolado e acesso gráfico

Usar terminal da sessão gráfica local do Marcus no Ubuntu, sem sudo, sem SSH
forwarding e sem alterar DISPLAY/XAUTHORITY. Informar o SHA completo publicado
com esta entrega. O comando preserva checkout, imagens e evidências anteriores.
Não usar prune, `--no-cache`, `xhost`, rede do host ou modo privilegiado.

```bash
read -r -p 'SHA completo da entrega de prontidão dinâmica: ' trial_commit
(
  set -euo pipefail
  [[ "$trial_commit" =~ ^[0-9a-f]{40}$ ]]
  previous_repo=/home/marcus/nav2-gdm-fix.hwtYgB4A/gps_truck_nav
  test -d "$previous_repo"
  trial_root=$(mktemp -d "$HOME/nav2-first-dynamic.XXXXXXXX")
  printf 'Pasta completa desta tentativa: %s\n' "$trial_root"
  printf '%s\n' "$trial_commit" > "$trial_root/checkout_commit.txt"
  git -C "$previous_repo" fetch origin engineering/2026-10-preflight-gates \
    2>&1 | tee "$trial_root/git_fetch.log"
  git -C "$previous_repo" merge-base --is-ancestor "$trial_commit" FETCH_HEAD
  git -C "$previous_repo" merge-base --is-ancestor \
    fd552cb26ab0613c7506261e566eca8ad2721a68 "$trial_commit"
  test "$trial_commit" != fd552cb26ab0613c7506261e566eca8ad2721a68
  GIT_LFS_SKIP_SMUDGE=1 git -C "$previous_repo" worktree add --detach \
    "$trial_root/gps_truck_nav" "$trial_commit" \
    2>&1 | tee "$trial_root/worktree.log"
  cd "$trial_root/gps_truck_nav"
  git lfs checkout 2>&1 | tee "$trial_root/lfs_checkout.log"
  git lfs fsck 2>&1 | tee "$trial_root/lfs_fsck.log"
  test "$(git rev-parse HEAD)" = "$trial_commit"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -I tools/auto_tuning/desktop_display.py diagnose \
    --output-dir "$trial_root/display-diagnostic" \
    2>&1 | tee "$trial_root/display-diagnostic-console.log"
)
```

Exigir `DISPLAY_DIAGNOSTIC_PASS` e revogação/remoção confirmadas. Se faltarem
objetos LFS, não tratar pointers como malhas: buscar os objetos desse commit e
repetir checkout/fsck, preservando os logs da falha. Não atualizar o checkout
entre etapas.

## 2. Auditoria física e imagem correspondente

O relatório versionado [corridor_audit.md](corridor_audit.md) distingue visuais,
texturas e colisões e define o corredor varrido pelo footprint. Uma área que
parece livre na câmera não substitui esse resultado. Spawn, orientação e planta
permanecem intactos. `CORRIDOR_UNVERIFIED` ou `CORRIDOR_BLOCKED` impedem a futura
autorização, mas permitem coletar evidências read-only para esclarecer a causa.

Executar a auditoria estática sobre o checkout fixado. O retorno 2 preserva um
relatório `CORRIDOR_UNVERIFIED` ou `CORRIDOR_BLOCKED`; não equivale a aprovação.
Os includes instalados `ground_plane`/`sun` e a pose efetiva exigem a leitura
da imagem/runtime descrita no passo 4. Não mover o caminhão, reposicionar
modelos, pausar/resetar física ou alterar o cenário para aprovar.

```bash
read -r -p 'Pasta completa nav2-first-dynamic desta tentativa: ' trial_root
(
  set -euo pipefail
  mkdir -m 700 "$trial_root/corridor"
  corridor_rc=0
  /usr/bin/python3 -I "$trial_root/gps_truck_nav/tools/auto_tuning/corridor_audit.py" \
    --repo "$trial_root/gps_truck_nav" --output "$trial_root/corridor/static.json" \
    2>&1 | tee "$trial_root/corridor/static-console.log" || corridor_rc=$?
  test "$corridor_rc" = 0 || test "$corridor_rc" = 2
  /usr/bin/python3 -I - "$trial_root/corridor/static.json" <<'PY'
import json
from pathlib import Path
import sys
report = json.loads(Path(sys.argv[1]).read_text())
assert report['status'] in ('CORRIDOR_CLEAR', 'CORRIDOR_BLOCKED', 'CORRIDOR_UNVERIFIED')
print('Resultado estático:', report['status'])
PY
)
```

A implementação faz parte do contexto Docker: construir a imagem nova, mesmo
que muitas camadas sejam reutilizadas. Um tag ou ID antigo não contém a nova
supervisão. O build não reinicia o daemon nem instala ROS no host.

```bash
read -r -p 'Pasta completa nav2-first-dynamic desta tentativa: ' trial_root
(
  set -euo pipefail
  cd "$trial_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trial_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$trial_root/gps_truck_nav" --output-dir "$trial_root/build" \
    2>&1 | tee "$trial_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$trial_root/gps_truck_nav" --build-dir "$trial_root/build" \
    --output-dir "$trial_root/probe" --navigation-profile candidate20kmh \
    2>&1 | tee "$trial_root/probe-console.log"
)
```

Exigir `IMAGE_VALIDATED`, perfil `candidate20kmh`, fonte/imagem coincidentes e
probe concluído. `OBSERVATIONS_COLLECTED` não significa saúde integral do Nav2
nem autorização dinâmica. Falha interrompe a sequência; não pular uma etapa.

## 3. Regressões da imagem nova — todas sem movimento

Executar seis preparações: conclusão normal e as duas perdas de processo em
cada modalidade. A preparação não inicia fonte de comandos nem cria publisher
de atuação, inclusive para publicar zero. As três provas de cada modo mantêm
seus próprios run IDs. Os links abaixo referenciam somente o build/probe comuns;
não copiam nem convertem provas Xvfb em desktop.

```bash
read -r -p 'Pasta completa nav2-first-dynamic desta tentativa: ' trial_root
(
  set -euo pipefail
  cd "$trial_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trial_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  for gui_mode in xvfb desktop; do
    mode_root="$trial_root/$gui_mode"
    mkdir -m 700 "$mode_root"
    ln -s ../build "$mode_root/build"
    ln -s ../probe "$mode_root/probe"
    ln -s ../checkout_commit.txt "$mode_root/checkout_commit.txt"
    normal_duration=45
    if test "$gui_mode" = desktop; then normal_duration=180; fi
    /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
      --repo "$trial_root/gps_truck_nav" --build-dir "$trial_root/build" \
      --probe-dir "$trial_root/probe" --output-dir "$mode_root/prepare-normal" \
      --gui-mode "$gui_mode" --fault-drill none --duration "$normal_duration" \
      2>&1 | tee "$mode_root/prepare-normal-console.log"
    /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
      --repo "$trial_root/gps_truck_nav" --build-dir "$trial_root/build" \
      --probe-dir "$trial_root/probe" --output-dir "$mode_root/prepare-adapter" \
      --gui-mode "$gui_mode" --fault-drill adapter --duration 120 \
      2>&1 | tee "$mode_root/prepare-adapter-console.log"
    /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
      --repo "$trial_root/gps_truck_nav" --build-dir "$trial_root/build" \
      --probe-dir "$trial_root/probe" --output-dir "$mode_root/prepare-session" \
      --gui-mode "$gui_mode" --fault-drill session --duration 120 \
      2>&1 | tee "$mode_root/prepare-session-console.log"
    /usr/bin/python3 -I tools/auto_tuning/check_r1_evidence.py \
      --root "$mode_root" --output "$mode_root/r1_evidence_review.json" \
      2>&1 | tee "$mode_root/r1-review-console.log"
  done
)
```

Durante `desktop/prepare-normal`, usar Alt-Tab e somente os controles de
câmera. Verificar caminhão, corredor completo, piso, footprint e obstáculos,
incluindo laterais e o trecho de inspeção até 10 m. Não clicar em controles de
edição do mundo, força, reset ou navegação. Não há novo requisito cosmético.
Deixar a sessão normal terminar para verificar R1. As duas provas com SIGSTOP
terminam automaticamente e não exigem finalização normal impossível após o
bloqueio do processo. Fechar uma janela já supervisionada é falha, não um
encerramento normal aprovado.

## 4. Terminal independente — observar e cancelar

Enquanto a preparação desktop normal estiver pronta, o segundo terminal pode
registrar o estado vivo e a ausência de publishers. Este bloco apenas lê
evidências; não executa ROS ou comandos de movimento:

```bash
read -r -p 'Pasta completa nav2-first-dynamic desta tentativa: ' trial_root
(
  set -euo pipefail
  session_dir="$trial_root/desktop/prepare-normal"
  /usr/bin/python3 -I "$trial_root/gps_truck_nav/tools/auto_tuning/commissioning.py" status \
    --session-dir "$session_dir"
  /usr/bin/python3 -I - "$trial_root/gps_truck_nav" "$session_dir" <<'PY'
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

repo, session = map(Path, sys.argv[1:])
sys.path.insert(0, str(repo / 'tools/auto_tuning'))
import commissioning_supervision as safety

manifest = json.loads((session / 'manifest.json').read_text())
guard = safety.read_heartbeat(session / 'guard_heartbeat.json', safety.HeartbeatWatch(manifest['run_id']))
assert manifest['mode'] == guard['mode'] == 'prepare'
assert manifest['gui_mode'] == guard['gui_mode'] == 'desktop'
assert guard['ready'] is True and guard['gui_ready'] is True
assert guard['adapter']['publisher_created'] is False
assert guard['adapter']['observations_ready'] is True
assert guard['adapter']['clock_sync_pending'] is False
events = [json.loads(line) for line in (session / 'adapter/adapter_events.jsonl').read_text().splitlines()]
graph = next(item for item in reversed(events) if item.get('event') == 'GRAPH')
assert graph['valid'] is True
assert graph['input_publishers'] == 0 and graph['output_publishers'] == 0
stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
path = session / ('live_zero_publishers_' + stamp + '.json')
record = {'status': 'LIVE_READ_ONLY_ZERO_PUBLISHERS', 'run_id': manifest['run_id'],
          'guard': guard, 'graph': graph, 'movement_authorized': False}
with path.open('x') as stream:
    json.dump(record, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(path)
PY
)
```

Se ainda não estiver pronto, aguardar e repetir. Ausência ou falha de leitura
não comprova zero publishers. O registro GRAPH informa a última mudança;
heartbeat fresco e checks do adaptador são necessários para a leitura viva.

Ainda durante `desktop/prepare-normal`, coletar a geometria resolvida na imagem
e as poses efetivas. O bloco valida a identidade do container vivo antes do
`docker exec`; o auditor usa somente consultas de pose do Gazebo, sem publicar
Twist, goals, reposicionamento ou controle da física. Saída nova e única:
`desktop/prepare-normal/corridor-runtime.json`. Executar uma vez nessa sessão;
se já existir, preservar o arquivo e usar uma nova preparação para outra coleta.

```bash
read -r -p 'Pasta completa nav2-first-dynamic desta tentativa: ' trial_root
(
  set -euo pipefail
  /usr/bin/python3 -I - "$trial_root/gps_truck_nav" "$trial_root/desktop/prepare-normal" <<'PY'
import json
from pathlib import Path
import sys
import tempfile

repo, session = map(Path, sys.argv[1:])
sys.path.insert(0, str(repo / 'tools/auto_tuning'))
import commissioning
import commissioning_supervision as safety
import local_phase_a as phase

manifest = json.loads((session / 'manifest.json').read_text())
assert manifest['mode'] == 'prepare' and manifest['gui_mode'] == 'desktop'
guard = safety.read_heartbeat(session / 'guard_heartbeat.json', safety.HeartbeatWatch(manifest['run_id']))
assert guard['ready'] is True and guard['gui_ready'] is True
assert guard['adapter']['publisher_created'] is False
assert guard['adapter']['observations_ready'] is True
assert guard['adapter']['clock_sync_pending'] is False
assert not (session / 'corridor-runtime.json').exists()
operations = session / 'operations'
operations.mkdir(mode=0o700, exist_ok=True)
runner = phase.Runner(Path(tempfile.mkdtemp(prefix='corridor.', dir=operations)))
docker = phase.docker_prefix()
info = commissioning.inspect_bounded(runner, docker, manifest['container_id'], 'corridor_identity')
safety.verify_container(info, manifest)
assert info['State']['Running'] is True
runner.run('corridor_runtime', docker + ['exec', manifest['container_id'],
    'python3', '/opt/auto_tuning/tools/corridor_audit.py',
    '--config', '/opt/auto_tuning/config',
    '--share', '/ws/install/truck_bringup/share/truck_bringup',
    '--session-dir', '/evidence', '--output', '/evidence/corridor-runtime.json'], timeout=30)
report = json.loads((session / 'corridor-runtime.json').read_text())
assert report['status'] == 'CORRIDOR_CLEAR'
assert report['runtime']['run_id'] == manifest['run_id']
assert report['runtime']['image_id'] == manifest['image_id']
assert report['runtime']['source_commit'] == manifest['source']['commit']
assert report['runtime']['no_actuator_publisher'] is True
assert report['motion_authorized'] is False
print('CORRIDOR_CLEAR — revisar também a evidência e a inspeção humana atual.')
PY
)
```

Se o auditor não concluir antes do encerramento normal, manter o resultado como
UNVERIFIED e repetir somente uma preparação normal nova após revisar a causa.
Não estender limites ou desativar watchdogs. Um snapshot de poses e colisões
fundamenta a inspeção do corredor; não comprova estabilidade dinâmica ou frenagem.

**Cancelamento independente**, em qualquer sessão desta tentativa: informar o
caminho exato da pasta que contém `manifest.json`. O helper grava cancelamento
para o supervisor antes de consultar Docker, valida CID/labels/imagem/rede e
encerra exclusivamente o container dessa sessão. Não depende das janelas.

```bash
read -r -p 'Pasta completa nav2-first-dynamic desta tentativa: ' trial_root
read -r -p 'Pasta completa da sessão ativa a cancelar: ' session_dir
(
  set -euo pipefail
  test -f "$session_dir/manifest.json"
  /usr/bin/python3 -I "$trial_root/gps_truck_nav/tools/auto_tuning/commissioning.py" stop \
    --session-dir "$session_dir"
  /usr/bin/python3 -I "$trial_root/gps_truck_nav/tools/auto_tuning/commissioning.py" status \
    --session-dir "$session_dir"
)
```

Ctrl-C no terminal supervisor também contém a sessão. Uma tentativa cancelada
não aprova encerramento normal. Exigir `OWNED_SIMULATOR_TERMINATED`,
`Running=false`, `Pid=0` e revogação/remoção da credencial em
`display_cleanup.json`. O encerramento da planta precede a gravação de logs e
a revogação. Matar a simulação é contenção; não comprova frenagem física.

## 5. GO/NO-GO para revisão, sem aprovação automática

Depois das seis preparações, conferir os resultados salvos com os mesmos
validadores usados pela execução. O bloco não abre Docker/ROS, não gera
autorização e não consome o run ID. A conclusão normal desktop também precisa
demonstrar R1, janelas observadas e limpeza X11 com retorno zero/run ID correto.

```bash
read -r -p 'Pasta completa nav2-first-dynamic desta tentativa: ' trial_root
(
  set -euo pipefail
  /usr/bin/python3 -I - "$trial_root" <<'PY'
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
sys.path.insert(0, str(root / 'gps_truck_nav/tools/auto_tuning'))
import commissioning
import commissioning_supervision as safety

def read(path):
    return json.loads(path.read_text())

build = read(root / 'build/status.json')
assert build['status'] == 'IMAGE_VALIDATED'
source, image = build['source'], build['image_id']
assert source['commit'] == (root / 'checkout_commit.txt').read_text().strip()
for mode in ('xvfb', 'desktop'):
    review = read(root / mode / 'r1_evidence_review.json')
    assert review['status'] == 'R1_READ_ONLY_VALIDATED'
    assert review['source'] == source and review['image_id'] == image
    for suffix in ('normal', 'adapter', 'session'):
        directory = root / mode / ('prepare-' + suffix)
        assert read(directory / 'manifest.json')['gui_mode'] == mode
        assert read(directory / 'commissioning_report.json')['gui_mode'] == mode

normal = root / 'desktop/prepare-normal'
state = read(normal / 'manifest.json')
report = read(normal / 'commissioning_report.json')
commissioning.verify_preparation(report, source, image)
assert state['source'] == source and state['image_id'] == image
assert state['run_id'] == report['run_id']
assert state['model_sha256'] == safety.digest(root / 'gps_truck_nav' / commissioning.MODEL)
assert state['protocol_sha256'] == safety.digest(normal / 'protocol.json')
summary = read(normal / 'session_summary.json')
assert summary['run_id'] == state['run_id'] and summary['mode'] == 'prepare'
assert summary['gui_mode'] == 'desktop' and summary['desktop_windows_observed'] is True
assert summary['reason'] == report['reason'] == 'DURATION_LIMIT_REACHED'
assert report['normal_telemetry_confirmed'] is True
assert safety.verify_telemetry_confirmation(summary, state, normal) == report['telemetry_finalization']
cleanup = read(normal / 'display_cleanup.json')
assert cleanup == report['display_cleanup']
assert cleanup['status'] == 'DESKTOP_ACCESS_REVOKED'
assert cleanup['run_id'] == state['run_id']
assert type(cleanup['guardian_returncode']) is int and cleanup['guardian_returncode'] == 0
assert cleanup['authorization_revoked'] is True and cleanup['credentials_removed'] is True
proofs = []
for drill in ('adapter', 'session'):
    directory = root / 'desktop' / ('prepare-' + drill)
    proof_report = read(directory / 'commissioning_report.json')
    commissioning.verify_preparation(proof_report, source, image)
    proof = commissioning.verify_desktop_proof(directory, proof_report, state)
    assert proof['fault_drill'] == drill
    assert read(directory / 'display_cleanup.json') == proof_report['display_cleanup']
    proofs.append(proof)
assert len({state['run_id'], *(proof['run_id'] for proof in proofs)}) == 3
corridor_path = normal / 'corridor-runtime.json'
corridor = read(corridor_path) if corridor_path.is_file() else {'status': 'CORRIDOR_UNVERIFIED'}
corridor_status = corridor['status']
if corridor_status == 'CORRIDOR_CLEAR':
    assert corridor['runtime']['run_id'] == state['run_id']
    assert corridor['runtime']['image_id'] == image
    assert corridor['runtime']['source_commit'] == source['commit']
    assert corridor['runtime']['no_actuator_publisher'] is True
    assert corridor['motion_authorized'] is False
result = {'status': 'READ_ONLY_PREPARATIONS_VALIDATED', 'source': source, 'image_id': image,
          'desktop_normal_run_id': state['run_id'], 'desktop_proofs': proofs,
          'corridor_status': corridor_status, 'movement_authorized': False,
          'human_review_required': True, 'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED'}
stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
path = root / ('readiness_review_' + stamp + '.json')
with path.open('x') as stream:
    json.dump(result, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps(result, indent=2))
print('Relatório:', path)
PY
)
```

`READ_ONLY_PREPARATIONS_VALIDATED` não substitui o resultado do corredor nem a
revisão humana. O campo `corridor_status` precisa ser CLEAR, com conteúdo e
identidade do snapshot revisados, antes de considerar a autorização futura.

| Item | Critério verificável |
|---|---|
| Fonte e imagem | Checkout limpo no SHA aprovado; `IMAGE_VALIDATED`; build, probe e seis preparações com mesma fonte/ID de imagem. |
| Corredor | `CORRIDOR_CLEAR` fundamentado na geometria de colisão e no envelope completo; verificações runtime pendentes concluídas, quando exigidas; confirmação visual atual do operador. Aparência livre sozinha não aprova. |
| Xvfb | Trio novo aprovado e `R1_READ_ONLY_VALIDATED`; padrão preservado. |
| Desktop | Trio novo aprovado; `gui_mode=desktop`; duas janelas próprias observadas e supervisionadas; autenticação e GLX funcionais. |
| Preparação | `actuator_publishers_created=0`, nenhuma fonte, `error=null`, `PREPARATION_COLLECTED`. |
| Conclusão normal | Resumo válido do observer, saída zero, mesmo run ID/trial, `TELEMETRY_COLLECTED`, `error=null`, confirmação R1/integridade correspondente. |
| Provas de contenção | Falha do adaptador e do supervisor na mesma imagem e modalidade futura; `fault_drill_passed=true`, atraso inferior a 3 s e container encerrado. |
| X11 após cada sessão | `DESKTOP_ACCESS_REVOKED`, `guardian_returncode=0`, `authorization_revoked=true`, `credentials_removed=true`. |
| Identidade futura | Modelo/protocolo identificados por hashes; run ID da preparação selecionada ainda não consumido; `authorization.used` ausente. |
| Decisão humana | Revisor aceita os novos resultados; Marcus autoriza explicitamente um único trecho reto; operador identificado, validade curta e área confirmada. |
| START futuro | Janelas próprias e telemetria atuais prontas; inspeção final do corredor; terminal independente de cancelamento disponível; confirmação manual `START`. |

Qualquer divergência, ausência de evidência, `CORRIDOR_BLOCKED` ou
`CORRIDOR_UNVERIFIED` é NO-GO para movimento. R1 e as provas de contenção
validam preparação/supervisão; não aprovam a dinâmica, Gate 0, Gate 1 ou Nav2
autônomo. O primeiro trecho permanece pendente de decisão separada.

## 6. Autorização manual — somente depois da revisão

**Não executar esta seção na coleta atual.** Não criar autorização por script,
não preencher aprovação a partir do resultado de um checker e não reutilizar
templates/provas antigas. Esta seção descreve o registro que Marcus precisará
aprovar e o operador preencher manualmente numa decisão futura.

Usar `desktop/prepare-adapter` como identidade de preparação e
`desktop/prepare-session` como prova complementar, ambas da imagem nova.
O run ID é reservado por aquela preparação: uma tentativa `execute` o consome
por `authorization.used`, inclusive se o lançamento falhar. Nunca apagar,
renomear ou contornar esse arquivo. Uma nova tentativa exige nova preparação e
nova autorização explícita.

| Campo do JSON manual | Valor a conferir/preencher após a autorização humana |
|---|---|
| `schema_version`, `scope` | Inteiro `1`; `SIMULATION_COMMISSIONING`. |
| `run_id` | Exatamente o run ID de `desktop/prepare-adapter/manifest.json`. |
| `source_commit`, `image_id` | Commit aprovado e ID da imagem nova, iguais ao manifesto e às provas. |
| `model_sha256`, `protocol_sha256` | Valores exatos daquele manifesto, conferidos com os arquivos correspondentes. |
| `navigation_profile`, `trial` | `candidate20kmh`; somente `straight` neste marco. |
| `gui_mode` | `desktop`, vinculando a autorização à modalidade das duas provas; omissão é legado Xvfb e não autoriza desktop. |
| `operator` | Nome do operador presente, identificado. |
| `authorization_reference` | Referência rastreável à autorização explícita de Marcus para este único trecho e às evidências do corredor. |
| `expires_at_unix` | Instante UTC Unix futuro, escolhido manualmente; recomendar janela de 10 minutos, sempre dentro do máximo de 1 hora verificado pelo código. |
| `motion_authorized`, `area_confirmed_clear` | Somente registrar confirmação após a decisão explícita de Marcus e inspeção do corredor. Não são preenchidos nesta entrega. |

Manter o arquivo operacional privado e separado das instruções. `START` não
substitui a autorização vinculada à identidade; a autorização não substitui
`START`. O acesso às câmeras não publica comandos nem concede autoridade ROS.

O bloco abaixo é o comando futuro completo, **fora da coleta autorizada nesta
entrega**. Usar somente depois da revisão e da autorização explícita do único
trecho. Ele não cria nem preenche o arquivo de autorização; exige o documento
manual já aprovado. Não passar provas Xvfb para execução desktop. Copiar a pasta
de execução impressa para o terminal independente de cancelamento antes de
responder `START`.

```bash
read -r -p 'Pasta completa da tentativa já revisada e aprovada: ' trial_root
read -r -p 'Caminho completo da autorização manual aprovada para um trecho: ' authorization_file
(
  set -euo pipefail
  cd "$trial_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trial_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  test -f "$authorization_file"
  test ! -e "$trial_root/desktop/prepare-adapter/authorization.used"
  trial_stamp=$(date -u +%Y%m%dT%H%M%S%NZ)
  execution_dir="$trial_root/desktop/trial-straight-$trial_stamp"
  test ! -e "$execution_dir"
  printf 'Sessão futura; usar este caminho para cancelar: %s\n' "$execution_dir"
  /usr/bin/python3 -I tools/auto_tuning/commissioning.py execute \
    --repo "$trial_root/gps_truck_nav" --build-dir "$trial_root/build" \
    --probe-dir "$trial_root/probe" --output-dir "$execution_dir" \
    --prepare-dir "$trial_root/desktop/prepare-adapter" \
    --watchdog-proof-dir "$trial_root/desktop/prepare-session" \
    --authorization "$authorization_file" --gui-mode desktop --duration 60 \
    2>&1 | tee "$trial_root/desktop/trial-straight-$trial_stamp-console.log"
)
```

Após o início autorizado: observar avanço no sentido longitudinal previsto,
yaw residual, juntas, velocidade realizada e parada; cancelar diante de
comportamento inesperado. Não repetir a tentativa automaticamente. A fonte
solicita o perfil limitado, e o resultado físico é medido; não aumentar
limites, aceleração ou duração para produzir PASS.

## 7. Artefatos e preservação

Antes do movimento, encaminhar build/probe, seis preparações, dois relatórios
R1, diagnóstico X11, auditoria do corredor e observações humanas de inspeção.
Depois do futuro movimento autorizado, preservar também:

- `manifest.json`, `protocol.json`, `adapter_parameters.json` e identidade
  do container/imagem/commit;
- autorização manual consumida, `authorization.used` na preparação e
  `operator_start.json`, com a mesma identidade vinculada;
- `source/source_commands.jsonl` e `source/source_heartbeat.json`;
  `source/source_summary.json`, se produzido — sua ausência é esperada quando
  a contenção encerra a fonte com SIGKILL, inclusive na finalização normal.
  A confirmação R1 obrigatória pertence ao observer;
- `adapter/adapter_events.jsonl` e heartbeat: comandos aceitos/rejeitados,
  alvos, GIDs, limites, saturações/falhas e estados;
- `observer/telemetry_raw.jsonl`, `telemetry_synchronized.jsonl`,
  `telemetry_summary.json` e heartbeat: velocidade longitudinal/lateral,
  yaw solicitado/observado, juntas, curvatura quando definida, trajetória,
  distância, frescor e parada;
- `session_summary.json`, `commissioning_report.json`,
  `guard_heartbeat.json`, eventuais `guard_fault.json` e cancelamento;
- `runtime_status.json`, evidências das janelas, `display_access.json`,
  `display_cleanup.json`, `display_guardian.log`, `containment.json` e logs.

`TRIAL_COLLECTED` indica integridade/coleta normal, não aprovação automática da
resposta dinâmica. Revisar distância e tempo de parada usando as amostras antes
da contenção; não inferir frenagem do container morto. Não chamar ausência de
saturação ou warning removido de melhoria de desempenho.

Após as sessões terminarem, criar inventário e arquivo novos. O bloco não inclui
o checkout, sockets, arquivos Xauthority nem o diretório privado de credenciais;
não segue links para segredos. É permitido arquivar preparações incompletas.

```bash
read -r -p 'Pasta completa nav2-first-dynamic a consolidar: ' trial_root
(
  set -euo pipefail
  cd "$trial_root"
  test -f checkout_commit.txt
  /usr/bin/python3 -I - <<'PY'
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import tarfile

files = []
for folder in ('display-diagnostic', 'corridor', 'build', 'probe', 'xvfb', 'desktop'):
    for path in sorted(Path(folder).rglob('*')):
        if path.is_file() and not path.is_symlink():
            files.append(path)
files += sorted(Path('.').glob('*.log'))
files += sorted(Path('.').glob('readiness_review_*.json'))
files += [Path('checkout_commit.txt')]
files = sorted(set(files))
assert all(path.name != 'Xauthority' for path in files)
stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
inventory = Path('first_dynamic_inventory_' + stamp + '.json')
records = []
for path in files:
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''):
            digest.update(block)
    records.append({'path': str(path), 'bytes': path.stat().st_size, 'sha256': digest.hexdigest()})
with inventory.open('x') as stream:
    json.dump(records, stream, indent=2)
    stream.write('\n')
archive = Path('first_dynamic_readiness_' + stamp + '.tar.gz')
with tarfile.open(archive, 'x:gz') as bundle:
    for path in files + [inventory]:
        bundle.add(path, recursive=False)
digest = hashlib.sha256()
with archive.open('rb') as stream:
    for block in iter(lambda: stream.read(1048576), b''):
        digest.update(block)
print('Arquivo:', archive.resolve())
print('SHA-256:', digest.hexdigest())
PY
)
```

Nesta entrega, o arquivo contém somente as preparações. Após a decisão futura,
o ensaio ficará em `desktop/trial-straight-*` e será incluído em uma nova
consolidação, com seus nomes e run ID próprios. Não renomear resultados read-only
como resultados de movimento. Preservar as imagens e evidências anteriores
para rastreabilidade.
