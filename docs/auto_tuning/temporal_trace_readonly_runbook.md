# Trace temporal — requalificação exclusivamente read-only

Este roteiro documenta trabalho futuro. **Nenhum build, probe, ROS, Gazebo,
container ou movimento foi executado para escrevê-lo.** A flag
--temporal-trace existe somente em prepare, é desligada por padrão e não
autoriza atuação. A falha temporal continua sem correção operacional de clock.
O relatório de implementação acompanha a entrega; este documento substitui
apenas a parte de instrumentação ainda proposta no runbook anterior.

Preservar a PR #2 DRAFT, aberta e sem merge; preservar ZIP, extração,
imagem antiga, Run ID consumido e todas as evidências. Não transferir
aprovações da imagem antiga. Cada bloco grava em local novo; não apagar
resultados para repetir uma prova. As etapas 2–5 exigem autorização futura
específica de validação read-only, incluindo os observadores indicados.
Não há comando execute, criação de autorização ou quarta tentativa aqui.

## 1. Testes e análise offline

Usar o SHA publicado e checkout limpo. Este bloco não inicia ROS ou Docker.
Os testes com substitutos de ROS não validam DDS, descoberta ou latência.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Checkout absoluto da entrega: ' trace_repo
  read -r -p 'SHA completo publicado da entrega: ' trace_commit
  [[ "$trace_repo" = /* && "$trace_commit" =~ ^[0-9a-f]{40}$ ]]
  cd "$trace_repo"
  test "$(git rev-parse HEAD)" = "$trace_commit"
  test -z "$(git status --porcelain)"
  git merge-base --is-ancestor 094b6b4e8ddf197a9e4035e94af28d44228901b0 HEAD
  trace_offline=$(mktemp -d "$HOME/nav2-temporal-offline.XXXXXXXX")
  printf 'Resultados: %s\n' "$trace_offline"
  git rev-parse HEAD > "$trace_offline/commit.txt"
  /usr/bin/python3 -m unittest discover -s tests -v \
    2>&1 | tee "$trace_offline/tests.log"
  git diff --check 094b6b4e8ddf197a9e4035e94af28d44228901b0 HEAD \
    2>&1 | tee "$trace_offline/diff-check.log"
  git diff --binary 094b6b4e8ddf197a9e4035e94af28d44228901b0 HEAD \
    > "$trace_offline/full-diff.patch"
  sha256sum "$trace_offline/full-diff.patch" > "$trace_offline/full-diff.sha256"
  test -z "$(git status --porcelain)"
)
~~~

Se já existir trace desta implementação, analisar uma cópia preservada com
o bloco abaixo. O ZIP da terceira tentativa não contém este novo formato:
não fabricar trace retroativo. Código 2 significa captura incompleta/corrompida
com relatório produzido; código 3 é erro de análise. Nenhum deles é aprovação.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Checkout absoluto com o decoder: ' trace_repo
  read -r -p 'Arquivo absoluto temporal_trace.bin preservado: ' trace_input
  read -r -p 'Run ID esperado do manifest (32 hex): ' trace_run
  [[ "$trace_repo" = /* && "$trace_input" = /* && "$trace_run" =~ ^[0-9a-f]{32}$ ]]
  trace_decode=$(mktemp -d "$HOME/nav2-temporal-decode.XXXXXXXX")
  printf 'Análise nova: %s\n' "$trace_decode"
  set +e
  /usr/bin/python3 -I "$trace_repo/tools/auto_tuning/analyze_temporal_trace.py" \
    --trace "$trace_input" --run-id "$trace_run" \
    --output "$trace_decode/analysis.json" \
    --decoded-jsonl "$trace_decode/decoded.jsonl" \
    > "$trace_decode/console.log" 2>&1
  trace_decode_rc=$?
  set -e
  printf '%s\n' "$trace_decode_rc" > "$trace_decode/exit-code.txt"
  cat "$trace_decode/console.log"
  exit "$trace_decode_rc"
)
~~~

## 2. Uma imagem nova, um source, build e probe

Executar somente após autorização específica para a imagem nova. No
`ipt-sim-01`, abrir dois terminais Bash na sessão gráfica do operador
(`DISPLAY=:1`). Usar o terminal A para cada bloco desta seção. O primeiro
bloco já roda a suíte offline no checkout real. A etapa 1 é opcional em outro
workspace. Guardar a raiz criada e pausar entre os blocos para revisar as
saídas. Um SHA remoto novo exige revisão antes do checkout.

~~~bash
(
  set -Ceuo pipefail
  umask 077
  test "$(hostname -s)" = ipt-sim-01
  test "${DISPLAY:-}" = :1
  read -r -p 'Checkout Git existente (caminho absoluto): ' trace_previous
  read -r -p 'SHA de 40 caracteres revisado e autorizado: ' trace_commit
  [[ "$trace_previous" = /* && "$trace_commit" =~ ^[0-9a-f]{40}$ ]]
  trace_root=$(mktemp -d "$HOME/nav2-temporal-readonly.XXXXXXXX")
  printf 'GUARDE ESTA RAIZ: %s\n' "$trace_root"
  git -C "$trace_previous" fetch origin refs/heads/engineering/2026-10-preflight-gates \
    2>&1 | tee "$trace_root/fetch.log"
  test "$(git -C "$trace_previous" rev-parse FETCH_HEAD)" = "$trace_commit"
  git -C "$trace_previous" merge-base --is-ancestor \
    72f28749c7c61ed5f7ff8818d76ce6530c3ffa78 "$trace_commit"
  GIT_LFS_SKIP_SMUDGE=1 git -C "$trace_previous" worktree add --detach \
    "$trace_root/gps_truck_nav" "$trace_commit" 2>&1 | tee "$trace_root/checkout.log"
  cd "$trace_root/gps_truck_nav"
  git rev-parse HEAD > "$trace_root/checkout_commit.txt"
  test "$(cat "$trace_root/checkout_commit.txt")" = "$trace_commit"
  git lfs fetch origin "$trace_commit" 2>&1 | tee "$trace_root/lfs-fetch.log"
  git lfs checkout 2>&1 | tee "$trace_root/lfs-checkout.log"
  git lfs fsck 2>&1 | tee "$trace_root/lfs-fsck.log"
  git lfs ls-files --long > "$trace_root/lfs-files.txt"
  awk '$2 == "-" { missing++ } END { exit (NR == 0 || missing != 0) }' "$trace_root/lfs-files.txt"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -m unittest discover -s tests -v \
    2>&1 | tee "$trace_root/offline-tests.log"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -I tools/auto_tuning/desktop_display.py diagnose \
    --output-dir "$trace_root/display-diagnostic" \
    2>&1 | tee "$trace_root/display-console.log"
)
~~~

**Pausa antes do build.** Conferir SHA, suíte offline, hidratação LFS e
`DISPLAY_DIAGNOSTIC_PASS` com credencial temporária revogada e removida.
Falha interrompe a sequência e preserva a raiz para investigação.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Raiz absoluta da etapa de checkout: ' trace_root
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/checkout_commit.txt")"
  test ! -e "$trace_root/build"
  exec 3> "$trace_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$PWD" --output-dir "$trace_root/build" \
    2>&1 | tee /dev/fd/3
)
~~~

**Pausa antes do probe.** Conferir `IMAGE_VALIDATED`, SHA do source, digest
imutável, validação da imagem e encerramento do container de build em
`build/status.json`.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Raiz absoluta contendo o build revisado: ' trace_root
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/checkout_commit.txt")"
  test ! -e "$trace_root/probe"
  exec 3> "$trace_root/probe-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$PWD" --build-dir "$trace_root/build" \
    --output-dir "$trace_root/probe" --navigation-profile candidate20kmh \
    2>&1 | tee /dev/fd/3
)
~~~

**Pausa antes da baseline.** Exigir `OBSERVATIONS_COLLECTED`, revisar
`probe/status.json`, `probe/runtime_probe/readiness.json`, o encerramento e o vínculo
source/imagem/perfil. As quatro preparações e a coleta separada de metadados
usam este mesmo build/probe. Manter cada saída original, inclusive em falha.

## 3. Baseline OFF, normal ON e duas contenções ON

Antes de iniciar, registrar os critérios abaixo. São critérios conservadores
de triagem da instrumentação; não são relaxamento de segurança, WCET ou prova
de equivalência estatística. Uma única comparação não estabelece causalidade.

| Medida | Critério declarado antes da coleta |
|---|---|
| CPU média do container na janela pareada | ON − OFF ≤ 5 pontos percentuais; 100% equivale a um core |
| Pico de soma RSS gzserver + adaptador na janela | ON − OFF ≤ 32 MiB; qualquer PID/RSS não identificado deixa o critério inconclusivo |
| Maior intervalo entre heartbeats consecutivos do adaptador | ON − OFF ≤ 10 ms, todos os watchdogs existentes continuam exigidos; salto de sequência impede certificação |
| Spans de callback retidos no trace ON | p99 ≤ 1 ms e máximo ≤ 10 ms; incluem trabalho do callback/guard, não apenas custo do recorder |
| Completude normal | Nenhuma perda declarada/observada para análise completa; footer ausente deixa perdas totais desconhecidas |
| Contenção e prazo absoluto | Nenhum limite existente ampliado; confirmar encerramento e revogação X11 em todas as provas |

Falha ou medida inconclusiva bloqueia a qualificação da instrumentação.
Não ajustar limiares depois de observar resultados. A janela externa de 100 s
abaixo mede uma parte estável, não startup nem contenção; usar os registros
existentes do supervisor para avaliar essas fases separadamente.

No terminal A, executar o bloco completo uma vez para cada caso, nesta ordem:
baseline-normal, prepare-normal, prepare-adapter, prepare-session.
Para cada caso normal, iniciar o bloco do terminal B logo após lançar o
comando no A, deixando-o aguardar READY. A resolução de identidades ocorre
antes da janela. Somente o sampler externo deve observar o par de overhead.
Após cada caso, revisar o relatório, a telemetria normal quando exigida,
encerramento, revogação X11 e dados do sampler antes de avançar ao seguinte.
Se uma prova falhar, preservar os arquivos e passar à análise offline.
Não repetir a coleta para buscar PASS.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Raiz absoluta criada na etapa 2: ' trace_root
  read -r -p 'Caso (baseline-normal/prepare-normal/prepare-adapter/prepare-session): ' trace_case
  [[ "$trace_root" = /* ]]
  case "$trace_case" in
    baseline-normal) trace_flag=; trace_drill=none ;;
    prepare-normal) trace_flag=--temporal-trace; trace_drill=none ;;
    prepare-adapter) trace_flag=--temporal-trace; trace_drill=adapter ;;
    prepare-session) trace_flag=--temporal-trace; trace_drill=session ;;
    *) exit 2 ;;
  esac
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  test ! -e "$trace_root/$trace_case"
  exec 3> "$trace_root/$trace_case-console.log"
  /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
    --repo "$trace_root/gps_truck_nav" --build-dir "$trace_root/build" \
    --probe-dir "$trace_root/probe" --output-dir "$trace_root/$trace_case" \
    --gui-mode desktop --fault-drill "$trace_drill" --duration 180 $trace_flag \
    2>&1 | tee /dev/fd/3
)
~~~

Terminal B, na mesma sessão gráfica do `ipt-sim-01`, durante cada caso
normal. O sampler lê `docker inspect/top/stats`, `/proc` e os arquivos de
evidência. Ele associa o PID de namespace informado pelo guard ao PID do
host listado no container e verifica o início do processo durante a medida.
O nome curto do processo vem do kernel. As mesmas leituras são usadas OFF/ON.
A janela é fixa entre 55 s e 155 s desde o início do orçamento de 180 s.
Os horários das linhas de CPU medem a leitura no host. Uma lacuna de mais de
3 s na série de médias Docker, um heartbeat pulado ou uma identidade ausente
torna a comparação inconclusiva. O RSS é máximo **amostrado** a cada 10 ms.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Raiz absoluta da etapa 2: ' trace_root
  read -r -p 'Caso normal em execução (baseline-normal/prepare-normal): ' trace_case
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/checkout_commit.txt")"
  /usr/bin/python3 -I tools/auto_tuning/sample_temporal_overhead.py \
    --root "$trace_root" --case "$trace_case"
)
~~~

Exigir `SAMPLING_COMPLETE` em `CASO-metrics/sampling.json`. O caso segue
até o prazo previsto no terminal A. Registrar qualquer diferença de carga,
sessão gráfica ou configuração entre as duas janelas, junto com a limitação
para interpretar uma única comparação.

## 4. Fechar R1 e analisar o trace depois do encerramento

As sessões mantêm duration 180 s, finalização planejada aos 175 s e o
deadline original. Não aguardar exportação/flush para conter o container.
A preparação normal ON solicita o fechamento da captura ao primeiro
limite de ciclo a partir de `planned_completion_monotonic_s − 2 s`. O evento
`PLANNED_CAPTURE_END` registra o instante observado. O guard e a telemetria
ordinária continuam até contenção, inclusive na cauda após esse marcador.
A captura normal deve cobrir toda a janela de comparação, com marcador e
footer íntegros e perda zero. Em um drill a morte/trava pode impedir o
footer. Um prefixo íntegro permite descrever apenas as amostras retidas.
A análise offline de evidência disponível pode ser feita também após NO-GO.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Raiz absoluta das quatro provas read-only: ' trace_root
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/checkout_commit.txt")"
  test ! -e "$trace_root/r1-evidence-review.json"
  exec 3> "$trace_root/r1-review-console.log"
  /usr/bin/python3 -I tools/auto_tuning/check_r1_evidence.py \
    --root "$trace_root" --output "$trace_root/r1-evidence-review.json" \
    2>&1 | tee /dev/fd/3
)
~~~

O check R1 usa o SHA de `checkout_commit.txt` e as três preparações ON.
Revisar seu resultado. A qualificação temporal confere também a baseline e
decodifica diretamente os três binários preservados. O verificador cria um
diretório novo contendo análises e eventos em JSON/JSONL.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Raiz absoluta das provas: ' trace_root
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/checkout_commit.txt")"
  test ! -e "$trace_root/trace-analysis"
  test ! -e "$trace_root/temporal-qualification.json"
  /usr/bin/python3 -I tools/auto_tuning/check_temporal_qualification.py \
    --root "$trace_root" --analysis-dir "$trace_root/trace-analysis" \
    --output "$trace_root/temporal-qualification.json"
)
~~~

Se faltarem pré-requisitos da comparação, decodificar qualquer captura
disponível isoladamente pelo bloco offline da seção 1 e preservar o NO-GO
da qualificação.

Código 0 confirma os critérios de triagem. Código 2 bloqueia a
qualificação. Ambos exigem revisão da interferência da observação externa e
das limitações de atribuição temporal.

Exigir zero publishers de atuação, contenção confirmada, Running=false,
Pid=0 e X11 revogado. Os drills esperados não tornam trace truncado
completo. TRACE_COMPLETE significa integridade/completude do formato dentro
do escopo declarado, não aprovação operacional. Avaliar também o slot de
primeiro fault, perdas, sequências, domínios dos relógios e tempos dos wrappers.
Stamp do produtor, monotônico do callback e metadado RMW continuam distintos;
não chamar callback de chegada DDS nem subtrair domínios não comprovados.

## 5. Identidade e readbacks em sessão separada

Esta etapa acrescenta carga: não utilizá-la no par de overhead OFF/ON.
Somente sob a autorização futura read-only, iniciar no terminal A uma
preparação adicional de metadados da mesma imagem, sem fonte de comandos.
Ela também conserva o prazo original; se faltar tempo, registrar ausente,
sem extensão, retry para passar ou reutilização de Run ID.

~~~bash
(
  set -Ceuo pipefail
  read -r -p 'Raiz absoluta da etapa 2: ' trace_root
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  test ! -e "$trace_root/metadata-normal"
  exec 3> "$trace_root/metadata-normal-console.log"
  /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
    --repo "$trace_root/gps_truck_nav" --build-dir "$trace_root/build" \
    --probe-dir "$trace_root/probe" --output-dir "$trace_root/metadata-normal" \
    --gui-mode desktop --fault-drill none --duration 180 --temporal-trace \
    2>&1 | tee /dev/fd/3
)
~~~

No terminal B, após READY e ainda durante essa preparação, executar o bloco
inteiro. O container vem do manifest/CID, nunca de busca pelo nome. Dentro
dele, a descoberta cruza o executável com o PID do adaptador no guard,
exige um único gzserver e registra o início dos dois processos em ticks.
O relatório do coletor precisa corresponder a essas identidades. O coletor abre /proc/PID/root no namespace apropriado,
compara device/inode e PID/mapas antes/depois. O JSON novo herda uid/gid do
diretório /evidence e permanece 0600; falha de ownership impede escrita.
O timeout externo limita a espera pelo cliente Docker; não garante matar uma
syscall de filesystem bloqueada dentro do container. O coletor permanece
fora do caminho de controle e a contenção independente conserva seu deadline.
Truncamento/timeout do relatório é ausência de evidência, nunca prova concluída.

~~~bash
(
  set -Ceuo pipefail
  umask 077
  read -r -p 'Raiz absoluta da etapa 2, metadata-normal ainda ativo: ' trace_root
  [[ "$trace_root" = /* ]]
  trace_meta="$trace_root/runtime-readbacks"
  mkdir -m 700 "$trace_meta"
  trace_cid=$(/usr/bin/python3 -I - "$trace_root" <<'PY'
import json, pathlib, subprocess, sys, time
root = pathlib.Path(sys.argv[1])
sys.path.insert(0, str(root / 'gps_truck_nav/tools/auto_tuning'))
import commissioning_supervision as safety
session = root / 'metadata-normal'
manifest = json.loads((session / 'manifest.json').read_text())
cid = (session / 'container.id').read_text().strip()
assert manifest['mode'] == 'prepare' and manifest['fault_drill'] == 'none'
assert manifest['temporal_trace_enabled'] is True and manifest['container_id'] == cid
fmt = '{"Id":{{json .Id}},"Image":{{json .Image}},"State":{{json .State}},"Config":{"Labels":{{json .Config.Labels}}},"HostConfig":{"NetworkMode":{{json .HostConfig.NetworkMode}}}}'
info = json.loads(subprocess.check_output(['/usr/bin/docker', '--host', 'unix:///var/run/docker.sock',
    'inspect', '--format', fmt, cid], timeout=10))
safety.verify_container(info, manifest)
assert info['State']['Running'] is True
latest = manifest['deadline_plan']['planned_completion_monotonic_s'] - 100
while time.monotonic() < latest:
    try:
        guard = json.loads((session / 'guard_heartbeat.json').read_text())
    except FileNotFoundError:
        guard = {}
    if (guard.get('ready') is True and guard.get('run_id') == manifest['run_id']
            and 0 <= time.monotonic() - guard['monotonic_s'] < 1):
        break
    time.sleep(.05)
else:
    raise SystemExit('READY não observado a tempo para os readbacks')
print(cid)
PY
  )
  timeout --signal=TERM --kill-after=2s 10s \
    /usr/bin/docker --host unix:///var/run/docker.sock exec -i "$trace_cid" \
    python3 -I - > "$trace_meta/processes.json" <<'PY'
import json, os, pathlib
def identity(pid):
    root = pathlib.Path('/proc') / str(pid)
    def start():
        with (root / 'stat').open('rb') as stream:
            data = stream.read(8193)
        assert len(data) <= 8192
        return int(data.rpartition(b')')[2].split()[19])
    ticks = start()
    exe = pathlib.PurePosixPath(os.readlink(root / 'exe')).name
    assert start() == ticks
    return exe, {'pid': pid, 'start_time_ticks': ticks}
guard = json.loads(pathlib.Path('/evidence/guard_heartbeat.json').read_text())
manifest = json.loads(pathlib.Path('/evidence/manifest.json').read_text())
assert manifest['mode'] == 'prepare' and guard['run_id'] == manifest['run_id']
adapter_pid = guard['adapter_pid']
assert type(adapter_pid) is int and adapter_pid > 0
exe, adapter = identity(adapter_pid)
assert exe == 'commissioning_adapter'
entries = [entry.name for entry in os.scandir('/proc') if entry.name.isdecimal()]
assert len(entries) <= 2048
servers = []
for entry in entries:
    try:
        exe, process = identity(int(entry))
        if exe == 'gzserver':
            servers.append(process)
    except FileNotFoundError:
        continue
assert len(servers) == 1 and servers[0]['pid'] != adapter_pid
print(json.dumps({'run_id': manifest['run_id'], 'gzserver': servers[0], 'adapter': adapter}))
PY
  read -r trace_gz_pid trace_adapter_pid < <(/usr/bin/python3 -I -c \
    'import json,sys; p=json.load(open(sys.argv[1])); print(p["gzserver"]["pid"],p["adapter"]["pid"])' \
    "$trace_meta/processes.json")
  set +e
  timeout --signal=TERM --kill-after=2s 30s \
    /usr/bin/docker --host unix:///var/run/docker.sock exec "$trace_cid" \
    python3 -I /opt/auto_tuning/tools/collect_temporal_runtime_identity.py \
    --pid "$trace_gz_pid" --pid "$trace_adapter_pid" \
    --output /evidence/runtime_identity_readback.json \
    > "$trace_meta/identity-console.log" 2>&1
  trace_identity_rc=$?
  set -e
  printf '%s\n' "$trace_identity_rc" > "$trace_meta/identity-exit-code.txt"
  case "$trace_identity_rc" in 0|2) ;; *) exit "$trace_identity_rc" ;; esac
  /usr/bin/python3 -I - "$trace_root/metadata-normal" "$trace_meta/processes.json" <<'PY'
import json, os, pathlib, stat, sys
parent = pathlib.Path(sys.argv[1])
report = parent / 'runtime_identity_readback.json'
assert not report.is_symlink()
info, owner = report.stat(), parent.stat()
assert stat.S_IMODE(info.st_mode) == 0o600 and (info.st_uid, info.st_gid) == (owner.st_uid, owner.st_gid)
assert os.access(report, os.R_OK)
roles = json.loads(pathlib.Path(sys.argv[2]).read_text())
assert roles['run_id'] == json.loads((parent / 'manifest.json').read_text())['run_id']
identity = json.loads(report.read_text())
observed = {row['pid']: row for row in identity['processes']}
for role in ('gzserver', 'adapter'):
    expected = roles[role]
    row = observed[expected['pid']]
    assert row.get('kernel_identity_before') == row.get('kernel_identity_after') == expected, role
print(identity['status'])
PY
  for trace_topic in clock odom joint_states; do
    timeout --signal=TERM --kill-after=2s 10s \
      /usr/bin/docker --host unix:///var/run/docker.sock exec "$trace_cid" \
      bash -lc 'source /opt/ros/iron/setup.bash; exec timeout --signal=TERM --kill-after=1s 7s ros2 topic info --no-daemon --spin-time 2 --verbose "$1"' \
      bash "/$trace_topic" > "$trace_meta/topic-$trace_topic.txt" 2>&1
  done
  timeout --signal=TERM --kill-after=2s 10s \
    /usr/bin/docker --host unix:///var/run/docker.sock exec "$trace_cid" \
    bash -lc 'source /opt/ros/iron/setup.bash; exec timeout --signal=TERM --kill-after=1s 7s ros2 node list --no-daemon --spin-time 2' \
    > "$trace_meta/node-list.txt" 2>&1
  cat "$trace_meta/topic-clock.txt"
  cat "$trace_meta/node-list.txt"
  printf 'Revisar endpoints e lista de nodes: %s\n' "$trace_meta"
)
~~~

**Pausa no terminal B.** No relatório de `/clock`, conferir que há
exatamente um endpoint publicador. Combinar o nome e o namespace desse
endpoint e exigir uma única ocorrência do nome completo na lista de nodes.
Consultar apenas esse node no bloco seguinte, durante a mesma preparação.
Se o tempo restante for insuficiente, registrar o readback como ausente.

~~~bash
(
  set -Ceuo pipefail
  umask 077
  read -r -p 'Raiz absoluta da mesma preparação metadata-normal: ' trace_root
  [[ "$trace_root" = /* ]]
  trace_meta="$trace_root/runtime-readbacks"
  test ! -e "$trace_meta/clock-node-info.txt"
  test ! -e "$trace_meta/publish-rate-readback.txt"
  trace_cid=$(/usr/bin/python3 -I - "$trace_root" <<'PY'
import json, pathlib, sys, time
root = pathlib.Path(sys.argv[1])
session = root / 'metadata-normal'
discovery = json.loads((root / 'runtime-readbacks/processes.json').read_text())
manifest = json.loads((session / 'manifest.json').read_text())
guard = json.loads((session / 'guard_heartbeat.json').read_text())
cid = (session / 'container.id').read_text().strip()
assert manifest['mode'] == 'prepare' and manifest['temporal_trace_enabled'] is True
assert manifest['container_id'] == cid and manifest['run_id'] == discovery['run_id'] == guard['run_id']
assert guard['ready'] is True and 0 <= time.monotonic() - guard['monotonic_s'] < 1
assert manifest['deadline_plan']['planned_completion_monotonic_s'] - time.monotonic() > 20
print(cid)
PY
  )
  read -r -p 'Nome absoluto do único publisher de /clock observado acima: ' trace_clock_node
  [[ "$trace_clock_node" =~ ^/[A-Za-z0-9_/]+$ ]]
  test "$(grep -Fxc -- "$trace_clock_node" "$trace_meta/node-list.txt")" -eq 1
  timeout --signal=TERM --kill-after=2s 10s \
    /usr/bin/docker --host unix:///var/run/docker.sock exec "$trace_cid" \
    bash -lc 'source /opt/ros/iron/setup.bash; exec timeout --signal=TERM --kill-after=1s 7s ros2 node info --no-daemon --spin-time 2 "$1"' \
    bash "$trace_clock_node" > "$trace_meta/clock-node-info.txt" 2>&1
  timeout --signal=TERM --kill-after=2s 10s \
    /usr/bin/docker --host unix:///var/run/docker.sock exec "$trace_cid" \
    bash -lc 'source /opt/ros/iron/setup.bash; exec timeout --signal=TERM --kill-after=1s 7s ros2 param get --no-daemon --spin-time 2 --timeout 1 "$1" publish_rate' \
    bash "$trace_clock_node" > "$trace_meta/publish-rate-readback.txt" 2>&1
  printf 'Readbacks: %s\n' "$trace_meta"
)
~~~

Após a saída do terminal A, revisar o relatório da quinta preparação,
`runtime_identity_readback.json` e os arquivos de `runtime-readbacks/`.
Exigir Run ID próprio, o mesmo SHA/imagem/modelo/protocolo, zero publishers de
atuação, telemetria normal verificada, container encerrado e X11 revogado.
Usar somente entradas com mapeamento verificado ao atribuir uma biblioteca
ao processo. Documentar campos ausentes ou parciais por tópico e por PID.

Os comandos de graph/readback são compatíveis com as interfaces oficiais
[topic info Iron](https://github.com/ros2/ros2cli/blob/iron/ros2topic/ros2topic/verb/info.py),
[param get Iron](https://github.com/ros2/ros2cli/blob/iron/ros2param/ros2param/verb/get.py)
e [NodeStrategy](https://github.com/ros2/ros2cli/blob/iron/ros2cli/ros2cli/node/strategy.py).
Eles criam observadores adicionais temporários, por isso ficam fora do par de
overhead. --no-daemon evita iniciar/manter daemon; não remove o custo do cliente.
Não executar param set. Nome duplicado, múltiplos publishers de /clock,
parâmetro ausente, endpoint omitido ou timeout deixam a conclusão desconhecida.

O valor lido de publish_rate é o valor corrente do serviço de parâmetros,
não prova sozinho o valor utilizado em Load. Para estabelecer a taxa efetiva
de inicialização, associar fonte/configuração/logs iniciais da mesma imagem
e processo, evidenciar ausência de mudança posterior e observar publicação
no produtor. O throttler upstream consultado lê a configuração em Load;
não presumir que o readback atual reconfigure ou descreva esse objeto.
QoS por endpoint/GID refere-se ao grafo observado, não à entrega efetiva de
cada amostra. O RMW selecionado retornado pelo próprio adaptador no header
do trace identifica esse processo; não transferi-lo automaticamente para
gzserver. Environment hint e bibliotecas mapeadas do coletor continuam fatos
distintos; backend do gzserver ainda requer observação dentro desse processo.

Extração estática opcional usa --installed-root somente numa imagem já extraída
e nunca comprova carregamento vivo. SHA/build ID/pacote/caminho associados a
/proc/PID/maps estabelecem identidade do arquivo mapeado dentro das limitações
do snapshot, não equivalência automática ao source upstream nem execução de
um método específico.

## Ponto de parada

R1, ausência de publishers e boa instrumentação não exercitam referência ativa
da fonte nem demonstram deslocamento controlado. Gate 0 e Gate 1 permanecem
NOT_YET_VERIFIED. A reavaliação de CORRIDOR_CLEAR na imagem/modelo/posição
pertinentes continua necessária antes de qualquer futura decisão dinâmica.

Os registros de callback não completam a cadeia publicação → envio → take →
callback. Faltam, quando não observados, timestamps do produtor/send/take,
correlação de amostras, configuração inicial efetiva e RMW do produtor.
Usar os dados para escolher depois uma única alteração: taxa de clock, OU
backport realTime→simTime, OU executor, com justificativa e nova revisão.
Não aumentar 100 ms, não esperar catch-up após motion_committed, não atualizar
stamps artificialmente, não publicar alvo não nulo na incerteza, nem reduzir
watchdog, lease, GID, limites de deslocamento ou contenção. Esta entrega para
antes de qualquer nova atuação ou autorização operacional.
