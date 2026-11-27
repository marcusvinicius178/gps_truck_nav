# Diagnóstico pontual — identidade dos endpoints no desktop

Base remota conferida antes da alteração:
`9c9f3c41b9668c6ac1c20371dd9c5f46839f820b`, PR #2 DRAFT, aberta e sem merge.
Esta coleta não autoriza movimento e não usa `commissioning.py execute`.

## Evidência disponível e conclusão causal

O operador informou build/probe aprovados e `R1_READ_ONLY_VALIDATED` no trio
Xvfb da imagem
`sha256:fa5c0c70eae69f6e8dcc6d1730ca03469e1af6e77ef59e1c8746421eedb9847b`.
As evidências estão em `/home/marcus/nav2-first-dynamic.VlgspLY8/`.
Desktop normal falhou antes de readiness com
`ADAPTER_FAULT: UNEXPECTED_OR_MULTIPLE_COMMAND_ENDPOINTS`; zero publicadores
de atuação, container encerrado e credencial X11 revogada. A tentativa com
falha e todas as provas anteriores devem permanecer intactas.

Nos dois últimos eventos informados, `input_publishers=0`,
`output_publishers=0` e `output_subscribers=1`. No modo `prepare`, com esses
contadores e esse motivo terminal, o código anterior restringe a rejeição ao
nome qualificado e/ou tipo ROS do único subscriber de
`/actuation/steering_command`. O esperado é `/ackermann_drive` e
`geometry_msgs/msg/Twist`. Um GID diferente entre sessões não prova erro;
um GID vazio, isoladamente, também não explica aquele ramo terminal em
`prepare`. O pinning de GID dentro da sessão continua independente.

**A identidade/tipo efetivamente vistos no snapshot da falha ainda não foram
comprovados.** O log `Subscribed to [/actuation/steering_command]` confirma
que o plugin criou a assinatura, mas não mostra os metadados devolvidos ao
adaptador pela consulta do grafo. Não se atribui a falha ao RViz, ao gzclient
ou a uma condição transitória DDS sem essa observação.

As consultas de publishers/subscribers são sequenciais e não constituem uma
transação atômica entre tópicos. O evento registra essa limitação, em vez de
interpretar snapshots de processos diferentes como se fossem simultâneos.
Não foi acrescentado prazo de tolerância ou aceitação de endpoint desconhecido.

A implementação oficial do plugin 3.7.0 obtém o nó por `gazebo_ros::Node::Get`;
sem substituições, a biblioteca usa o nome do plugin e namespace `/`. O plugin
cria a subscription tipada como Twist antes de registrar a mensagem de log.
No launch versionado, Xvfb e desktop mantêm o mesmo bringup isolado, `gzclient
--verbose`, RViz e domínio ROS 71/localhost. Desktop muda o acesso ao display
e acrescenta somente MoveCamera à cópia da configuração RViz, sem remap de nó
ou inclusão explícita de subscriber de atuação.

O código Iron de `rmw_dds_common` possui representação de nome/namespace
desconhecidos quando a associação de uma entidade ao nó não está disponível.
Isso demonstra uma possibilidade técnica, **não a ocorrência neste host**;
o RMW efetivo e seus metadados no instante da falha ainda precisam de evidência.
Fontes primárias consultadas:

- [Plugin Ackermann 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.7.0/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp#L363),
  blob `8f536598f837acef619337f4b72b626e7021dfa8`.
- [gazebo_ros::Node 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.7.0/gazebo_ros/src/node.cpp#L44),
  blob `9e9b9188e74b3011db4d4d12155d021c2c7a2249`.
- [GraphCache Iron](https://github.com/ros2/rmw_dds_common/blob/iron/rmw_dds_common/src/graph_cache.cpp#L493),
  blob `52f6b201c33ff88cc6ebaf5e2d0febd004da351f`.

## Instrumentação e contrato preservado

`GRAPH_ENDPOINT_DIAGNOSTIC` é gravado em
`adapter/adapter_events.jsonl` quando o snapshot relevante muda ou quando
há rejeição terminal, antes de acionar a falha. Contém:

- `run_id`, `monotonic_s`, versão e modalidade;
- contagens observadas e esperadas;
- nome, namespace, nome qualificado, tipo ROS, tópico e GID de cada endpoint;
- identidade/tipo esperados e GID do publisher local quando aplicável;
- predicados exatos reprovados, predicados terminais e classificação do grafo;
- `snapshot_scope=LOCAL_GRAPH_QUERIES_NOT_ATOMIC`.

Esses GIDs são identificadores de endpoints, não credenciais. Nenhum cookie
X11 ou outro segredo é lido ou incluído. O evento não altera os valores aceitos
e não permite múltiplos subscribers, nomes/tipos desconhecidos, troca de GID
fixado ou rearme automático. Watchdogs, limites, autorizações, contenção e R1
permanecem aplicáveis. O evento `GRAPH` anterior é preservado para comparação.

Os testes offline verificam classificação/serialização e preservação das
decisões do contrato. A compilação do wrapper ROS 2 Iron completo e a reprodução
da descoberta real dependem do novo build e desta coleta no ipt-sim-01.
Resultados da suíte e da preservação dos arquivos estão em
`evidence/endpoint_graph_unit_tests.log` e
`evidence/endpoint_graph_offline_summary.json`.

## 1. Novo checkout isolado

Executar em terminal da sessão gráfica local do Marcus, sem sudo, sem SSH/X11
forwarding e sem alterar DISPLAY/XAUTHORITY. Informar o SHA completo publicado
com esta correção. Nenhum comando abaixo altera o checkout anterior.

```bash
read -r -p 'SHA completo da correção diagnóstica de endpoints: ' endpoint_commit
(
  set -euo pipefail
  [[ "$endpoint_commit" =~ ^[0-9a-f]{40}$ ]]
  test "$endpoint_commit" != 9c9f3c41b9668c6ac1c20371dd9c5f46839f820b
  previous_repo=/home/marcus/nav2-first-dynamic.VlgspLY8/gps_truck_nav
  test -d "$previous_repo"
  endpoint_root=$(mktemp -d "$HOME/nav2-endpoint-diagnostic.XXXXXXXX")
  printf 'Pasta completa desta tentativa: %s\n' "$endpoint_root"
  printf '%s\n' "$endpoint_commit" > "$endpoint_root/checkout_commit.txt"
  git -C "$previous_repo" fetch origin engineering/2026-10-preflight-gates \
    2>&1 | tee "$endpoint_root/git_fetch.log"
  git -C "$previous_repo" merge-base --is-ancestor "$endpoint_commit" FETCH_HEAD
  git -C "$previous_repo" merge-base --is-ancestor \
    9c9f3c41b9668c6ac1c20371dd9c5f46839f820b "$endpoint_commit"
  GIT_LFS_SKIP_SMUDGE=1 git -C "$previous_repo" worktree add --detach \
    "$endpoint_root/gps_truck_nav" "$endpoint_commit" \
    2>&1 | tee "$endpoint_root/worktree.log"
  cd "$endpoint_root/gps_truck_nav"
  git lfs checkout 2>&1 | tee "$endpoint_root/lfs_checkout.log"
  git lfs fsck 2>&1 | tee "$endpoint_root/lfs_fsck.log"
  test "$(git rev-parse HEAD)" = "$endpoint_commit"
  test -z "$(git status --porcelain)"
)
```

Se faltarem objetos LFS, interromper e preservar os logs; não construir usando
pointers como malhas. O cache de objetos do checkout anterior é compartilhado
pelo worktree. Guardar o caminho completo impresso para os próximos blocos.

## 2. Build com cache e probe correspondente

A alteração do executável exige imagem nova. O probe também precisa pertencer
ao commit/ID de imagem novos porque `prepare` verifica essa correspondência;
não copiar `status.json` ou resultados antigos para satisfazer o contrato.
Não usar `--no-cache`, prune ou remoção de imagens/evidências. O Docker daemon e
os ambientes Humble/CARLA/Autoware do host não são modificados.

```bash
read -r -p 'Pasta completa nav2-endpoint-diagnostic desta tentativa: ' endpoint_root
(
  set -euo pipefail
  cd "$endpoint_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$endpoint_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$endpoint_root/gps_truck_nav" --output-dir "$endpoint_root/build" \
    2>&1 | tee "$endpoint_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$endpoint_root/gps_truck_nav" --build-dir "$endpoint_root/build" \
    --output-dir "$endpoint_root/probe" --navigation-profile candidate20kmh \
    2>&1 | tee "$endpoint_root/probe-console.log"
)
```

Exigir `IMAGE_VALIDATED` e probe concluído com fonte/imagem correspondentes
antes de prosseguir. `OBSERVATIONS_COLLECTED` não aprova Nav2 integralmente.

## 3. Uma preparação desktop, somente leitura

Executar **uma única preparação** `desktop --fault-drill none`, por no máximo
180 s. O próprio início verifica a autenticação X11 da sessão e cria uma
credencial temporária revogável. Não há nova demonstração cosmética ou inspeção
de corredor nesta coleta; usar as câmeras apenas se necessário para observar.
Não editar modelos, física ou sensores e não enviar qualquer comando ROS.

O bloco guarda separadamente os códigos de saída da preparação e do `tee`.
Uma falha continua sendo falha; capturar seu retorno permite extrair/arquivar
a evidência sem iniciar outra preparação ou qualquer ensaio automaticamente.

```bash
read -r -p 'Pasta completa nav2-endpoint-diagnostic desta tentativa: ' endpoint_root
(
  set -euo pipefail
  cd "$endpoint_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$endpoint_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  test ! -e "$endpoint_root/desktop-diagnostic"
  set +e
  /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
    --repo "$endpoint_root/gps_truck_nav" --build-dir "$endpoint_root/build" \
    --probe-dir "$endpoint_root/probe" --output-dir "$endpoint_root/desktop-diagnostic" \
    --gui-mode desktop --fault-drill none --duration 180 \
    2>&1 | tee "$endpoint_root/desktop-diagnostic-console.log"
  endpoint_pipeline=("${PIPESTATUS[@]}")
  set -e
  printf '{"preparation_exit_code":%s,"tee_exit_code":%s}\n' \
    "${endpoint_pipeline[0]}" "${endpoint_pipeline[1]}" \
    > "$endpoint_root/desktop-diagnostic-exit.json"
  cat "$endpoint_root/desktop-diagnostic-exit.json"
  printf 'Coleta encerrada. Próximas ações: extrair e preservar evidências, sem repetir ou mover.\n'
)
```

Não executar os drills nesta rodada diagnóstica. Mesmo se essa preparação
passar, uma única observação não prova que uma divergência transitória deixou
de existir e não aprova movimento na imagem nova.

## 4. Cancelamento independente, se necessário

Ctrl-C no terminal supervisor cancela somente a sessão. Em outro terminal,
o comando abaixo grava o pedido de cancelamento e verifica CID, labels, imagem
e isolamento antes de encerrar o container pertencente à tentativa. Não usar
comandos globais de parada do Docker ou curingas.

```bash
read -r -p 'Pasta completa nav2-endpoint-diagnostic desta tentativa: ' endpoint_root
(
  set -euo pipefail
  session_dir="$endpoint_root/desktop-diagnostic"
  test -f "$session_dir/manifest.json"
  /usr/bin/python3 -I "$endpoint_root/gps_truck_nav/tools/auto_tuning/commissioning.py" stop \
    --session-dir "$session_dir"
  /usr/bin/python3 -I "$endpoint_root/gps_truck_nav/tools/auto_tuning/commissioning.py" status \
    --session-dir "$session_dir"
)
```

Exigir `OWNED_SIMULATOR_TERMINATED`, `Running=false`, `Pid=0` e revogação/remoção
X11 confirmadas no relatório. Cancelamento não equivale a encerramento normal
aprovado. Se a tentativa já terminou, usar somente `status` ou ler os arquivos;
não é necessário enviar outro cancelamento.

## 5. Extrair o snapshot que explica a rejeição

Após o término, executar este bloco mesmo se a preparação falhou. A extração
preserva os registros completos com os números das linhas do JSONL original.
Seu status descreve apenas a presença/integridade do diagnóstico, não saúde
do Nav2 nem autorização. Não apagar ou editar os logs originais.

```bash
read -r -p 'Pasta completa nav2-endpoint-diagnostic desta tentativa: ' endpoint_root
(
  set -euo pipefail
  /usr/bin/python3 -I - "$endpoint_root" <<'PY'
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import sys

root = Path(sys.argv[1])
session = root / 'desktop-diagnostic'
manifest_path = session / 'manifest.json'
manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
report_path = session / 'commissioning_report.json'
report = json.loads(report_path.read_text()) if report_path.is_file() else {}
events_path = session / 'adapter/adapter_events.jsonl'
selected, malformed, identity_errors = [], [], []
if not isinstance(manifest.get('run_id'), str) or not re.fullmatch('[0-9a-f]{32}', manifest['run_id']):
    identity_errors.append({'error': 'MANIFEST_RUN_ID_MISSING_OR_INVALID'})
def invalid_constant(value):
    raise ValueError('Non-finite JSON constant')
if events_path.is_file():
    with events_path.open() as stream:
        for line_number, line in enumerate(stream, 1):
            try:
                record = json.loads(line, parse_constant=invalid_constant)
            except (ValueError, TypeError) as error:
                malformed.append({'line': line_number, 'error': type(error).__name__})
                continue
            if not isinstance(record, dict):
                malformed.append({'line': line_number, 'error': 'JSON_RECORD_NOT_OBJECT'})
                continue
            if record.get('event') in ('GRAPH_ENDPOINT_DIAGNOSTIC', 'GRAPH', 'STATE'):
                selected.append({'line': line_number, 'record': record})
            if record.get('event') == 'GRAPH_ENDPOINT_DIAGNOSTIC':
                if record.get('run_id') != manifest.get('run_id'):
                    identity_errors.append({'line': line_number, 'error': 'RUN_ID_MISMATCH'})
                stamp = record.get('monotonic_s')
                if (type(record.get('schema_version')) is not int or record['schema_version'] != 1
                        or not isinstance(stamp, (int, float)) or isinstance(stamp, bool)
                        or not math.isfinite(stamp) or stamp < 0):
                    identity_errors.append({'line': line_number, 'error': 'DIAGNOSTIC_SCHEMA_OR_TIME_INVALID'})
diagnostics = [item for item in selected if item['record']['event'] == 'GRAPH_ENDPOINT_DIAGNOSTIC']
terminal = [item for item in diagnostics if item['record'].get('graph', {}).get('terminal_fault') is True]
status = ('GRAPH_ENDPOINT_DIAGNOSTIC_EXTRACTED' if diagnostics and not malformed and not identity_errors
          else 'GRAPH_ENDPOINT_DIAGNOSTIC_MISSING_OR_INVALID')
result = {
    'status': status, 'run_id': manifest.get('run_id'),
    'source': manifest.get('source'), 'image_id': manifest.get('image_id'),
    'mode': manifest.get('mode'), 'gui_mode': manifest.get('gui_mode'),
    'preparation_status': report.get('status'), 'preparation_reason': report.get('reason'),
    'preparation_error': report.get('error'),
    'actuator_publishers_created': report.get('actuator_publishers_created'),
    'containment': report.get('containment'), 'display_cleanup': report.get('display_cleanup'),
    'diagnostic_count': len(diagnostics), 'terminal_diagnostic_count': len(terminal),
    'malformed_jsonl': malformed, 'identity_errors': identity_errors,
    'events_with_source_line': selected,
    'motion_authorized': False, 'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED',
}
stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
destination = root / ('endpoint_graph_review_' + stamp + '.json')
with destination.open('x') as stream:
    json.dump(result, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({key: value for key, value in result.items() if key != 'events_with_source_line'}, indent=2))
for item in terminal or diagnostics[-1:]:
    print(json.dumps(item, indent=2, allow_nan=False))
print('Extração completa:', destination)
PY
)
```

Interpretar `graph.endpoints.output_subscribers` junto de
`graph.failed_predicates` e `graph.terminal_predicates`, no mesmo `run_id` e
timestamp. Comparar nome/namespace/tipo observados com `graph.expected`.
Para o caso `0/0/1`, procurar `OUTPUT_SUBSCRIBER_NODE` e/ou
`OUTPUT_SUBSCRIBER_TYPE`, com o predicado terminal
`SINGLE_OUTPUT_SUBSCRIBER_IDENTITY_OR_TYPE_INVALID`. Um
`OUTPUT_SUBSCRIBER_GID_PRESENT` isolado reprova `valid`, mas não seleciona
esse ramo terminal em `prepare`.
Um registro de identidade desconhecida não é autorização para aceitá-la.
Se a tentativa passar, conservar também os snapshots iniciais e registrar
explicitamente que a falha não foi reproduzida nessa tentativa.

## 6. Preservar e encaminhar a evidência

O pacote novo contém build, probe, única preparação, extração e logs. Não inclui
o checkout, a autoridade GDM original nem credenciais X11 temporárias; não segue
symlinks. As evidências antigas em `nav2-first-dynamic.VlgspLY8` não são movidas,
renomeadas ou sobrescritas.

```bash
read -r -p 'Pasta completa nav2-endpoint-diagnostic a consolidar: ' endpoint_root
(
  set -euo pipefail
  cd "$endpoint_root"
  /usr/bin/python3 -I - <<'PY'
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import tarfile

files = []
for folder in ('build', 'probe', 'desktop-diagnostic'):
    files.extend(path for path in Path(folder).rglob('*') if path.is_file() and not path.is_symlink())
files += [path for pattern in ('*.log', 'endpoint_graph_review_*.json', 'desktop-diagnostic-exit.json',
                              'checkout_commit.txt') for path in Path('.').glob(pattern)
          if path.is_file() and not path.is_symlink()]
files = sorted(set(files))
assert all(path.name != 'Xauthority' for path in files)
stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
inventory = Path('endpoint_inventory_' + stamp + '.json')
records = []
for path in files:
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1048576), b''):
            digest.update(chunk)
    records.append({'path': str(path), 'bytes': path.stat().st_size, 'sha256': digest.hexdigest()})
with inventory.open('x') as stream:
    json.dump(records, stream, indent=2)
    stream.write('\n')
archive = Path('arocs_endpoint_diagnostic_' + stamp + '.tar.gz')
with tarfile.open(archive, 'x:gz') as bundle:
    for path in files + [inventory]:
        bundle.add(path, recursive=False)
digest = hashlib.sha256()
with archive.open('rb') as stream:
    for chunk in iter(lambda: stream.read(1048576), b''):
        digest.update(chunk)
print('Arquivo:', archive.resolve())
print('SHA-256:', digest.hexdigest())
PY
)
```

Encaminhar o pacote e o SHA-256 para revisão. O resultado esperado desta rodada
é identificar exatamente o predicado e os metadados envolvidos, preservando a
rejeição terminal quando o endpoint não satisfaz o contrato. Não declarar
`R1_READ_ONLY_VALIDATED` para a imagem nova a partir desta coleta única.

Antes de qualquer futura autorização, a imagem/implementação escolhida deverá
ter novamente as provas correspondentes, incluindo R1 normal e as duas
contenções na modalidade requerida. As provas da imagem anterior não aprovam
esta imagem. Nenhum goal, Twist, missão, Optuna, autorização operacional ou
movimento faz parte desta entrega; Gates 0/1 permanecem `NOT_YET_VERIFIED`.
