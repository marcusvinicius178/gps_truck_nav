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
  set -euo pipefail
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
  set -euo pipefail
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
  test "$trace_decode_rc" -le 2
)
~~~

## 2. Uma imagem nova, um source, build e probe

Somente na etapa futura autorizada. Build executa validação em container;
probe inicia ROS/Gazebo. O bloco cria um worktree novo e mantém todos os
artefatos anteriores. Não substituir taxa, plugin, executor, QoS ou limites.

~~~bash
(
  set -euo pipefail
  read -r -p 'Checkout existente absoluto no host: ' trace_previous
  read -r -p 'SHA completo futuro revisado: ' trace_commit
  [[ "$trace_previous" = /* && "$trace_commit" =~ ^[0-9a-f]{40}$ ]]
  trace_root=$(mktemp -d "$HOME/nav2-temporal-readonly.XXXXXXXX")
  printf 'GUARDE ESTA RAIZ: %s\n' "$trace_root"
  printf '%s\n' "$trace_commit" > "$trace_root/commit.txt"
  git -C "$trace_previous" fetch origin engineering/2026-10-preflight-gates \
    2>&1 | tee "$trace_root/fetch.log"
  git -C "$trace_previous" merge-base --is-ancestor "$trace_commit" FETCH_HEAD
  git -C "$trace_previous" merge-base --is-ancestor \
    094b6b4e8ddf197a9e4035e94af28d44228901b0 "$trace_commit"
  GIT_LFS_SKIP_SMUDGE=1 git -C "$trace_previous" worktree add --detach \
    "$trace_root/gps_truck_nav" "$trace_commit" \
    2>&1 | tee "$trace_root/checkout.log"
  cd "$trace_root/gps_truck_nav"
  git lfs checkout 2>&1 | tee "$trace_root/lfs-checkout.log"
  git lfs fsck 2>&1 | tee "$trace_root/lfs-fsck.log"
  test "$(git rev-parse HEAD)" = "$trace_commit"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -m unittest discover -s tests -v \
    2>&1 | tee "$trace_root/offline-tests.log"
  /usr/bin/python3 -I tools/auto_tuning/desktop_display.py diagnose \
    --output-dir "$trace_root/display-diagnostic" \
    2>&1 | tee "$trace_root/display-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$trace_root/gps_truck_nav" --output-dir "$trace_root/build" \
    2>&1 | tee "$trace_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$trace_root/gps_truck_nav" --build-dir "$trace_root/build" \
    --output-dir "$trace_root/probe" --navigation-profile candidate20kmh \
    2>&1 | tee "$trace_root/probe-console.log"
)
~~~

Exigir DISPLAY_DIAGNOSTIC_PASS, IMAGE_VALIDATED e OBSERVATIONS_COLLECTED.
Qualquer falha interrompe a sequência, sem retry automático. Registrar digest
imutável, source manifest, inventário de pacotes e logs. Não reconstruir entre
baseline e trace: os quatro prepares seguintes usam a mesma imagem.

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
Durante os dois casos normais, executar o bloco do terminal B após READY,
enquanto restarem pelo menos 125 s antes da finalização planejada. Não abrir
ROS CLI, coletar hashes nem executar readbacks adicionais nessa comparação.

~~~bash
(
  set -euo pipefail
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
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/commit.txt")"
  test -z "$(git status --porcelain)"
  test ! -e "$trace_root/$trace_case"
  test ! -e "$trace_root/$trace_case-console.log"
  /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
    --repo "$trace_root/gps_truck_nav" --build-dir "$trace_root/build" \
    --probe-dir "$trace_root/probe" --output-dir "$trace_root/$trace_case" \
    --gui-mode desktop --fault-drill "$trace_drill" --duration 180 $trace_flag \
    2>&1 | tee "$trace_root/$trace_case-console.log"
)
~~~

Terminal B: a captura abaixo usa somente Docker stats/top e leitura de /proc
e arquivos de evidência. Não inicia contexto ROS. Identifica o container por
manifest/CID/labels/imagem/isolation, e os PIDs do host pelo executável,
recusando ambiguidades. Não exporta argv ou ambiente. A amostragem fixa de
10 ms é somente medição externa; não introduz espera nos guards nem tenta
recuperar uma falha. O mesmo sampler deve ser usado OFF e ON.
Permissões insuficientes, PID alterado, sessão encerrada ou salto de heartbeat
ficam como dados ausentes/inconclusivos; não completar por interpolação.

~~~bash
(
  set -euo pipefail
  umask 077
  read -r -p 'Raiz absoluta da etapa 2: ' trace_root
  read -r -p 'Caso normal em execução (baseline-normal/prepare-normal): ' trace_case
  [[ "$trace_root" = /* ]]
  case "$trace_case" in baseline-normal|prepare-normal) ;; *) exit 2 ;; esac
  trace_metrics=$(mktemp -d "$trace_root/$trace_case-metrics.XXXXXXXX")
  /usr/bin/python3 -I - "$trace_root" "$trace_case" "$trace_metrics" <<'PY'
import hashlib, json, math, os, pathlib, subprocess, sys, time
root, case, out = pathlib.Path(sys.argv[1]), sys.argv[2], pathlib.Path(sys.argv[3])
repo, session = root / 'gps_truck_nav', root / case
sys.path.insert(0, str(repo / 'tools/auto_tuning'))
import commissioning_supervision as safety
manifest = json.loads((session / 'manifest.json').read_text())
assert manifest['mode'] == 'prepare' and manifest['fault_drill'] == 'none'
assert manifest.get('temporal_trace_enabled', False) == (case == 'prepare-normal')
cid = (session / 'container.id').read_text().strip()
assert cid == manifest['container_id']
docker = ['/usr/bin/docker', '--host', 'unix:///var/run/docker.sock']
fmt = '{"Id":{{json .Id}},"Image":{{json .Image}},"State":{{json .State}},"Config":{"Labels":{{json .Config.Labels}}},"HostConfig":{"NetworkMode":{{json .HostConfig.NetworkMode}}}}'
info = json.loads(subprocess.check_output(docker + ['inspect', '--format', fmt, cid], timeout=10))
safety.verify_container(info, manifest)
assert info['State']['Running'] is True
guard = json.loads((session / 'guard_heartbeat.json').read_text())
assert guard['run_id'] == manifest['run_id'] and guard['ready'] is True
assert 0 <= time.monotonic() - guard['monotonic_s'] < 1
assert manifest['deadline_plan']['planned_completion_monotonic_s'] - time.monotonic() >= 125
top = subprocess.check_output(docker + ['top', cid, '-eo', 'pid'], timeout=10).decode().splitlines()[1:]
assert 0 < len(top) <= 2048
roles = {'gzserver': [], 'commissioning_adapter': []}
for line in top:
    pid = int(line.strip())
    try:
        name = pathlib.Path(os.readlink('/proc/%d/exe' % pid)).name
        if name in roles:
            roles[name].append(pid)
    except OSError:
        continue
assert all(len(pids) == 1 for pids in roles.values()), 'Ambiguous/unavailable mapped process identity'
def process_stat(pid):
    with open('/proc/%d/stat' % pid, 'rb') as stream:
        raw = stream.read(8193)
    assert len(raw) <= 8192
    fields = raw.rpartition(b')')[2].split()
    return int(fields[19]), int(fields[21]) * os.sysconf('SC_PAGE_SIZE')
pids = {role: values[0] for role, values in roles.items()}
starts = {role: process_stat(pid)[0] for role, pid in pids.items()}
stats_path = out / 'docker-stats.jsonl'
events, seen, errors, rss_peak = [], None, [], 0
start = time.monotonic()
with stats_path.open('x') as stats:
    worker = subprocess.Popen(['timeout', '--signal=TERM', '--kill-after=2s', '100s']
        + docker + ['stats', '--format', '{{json .}}', cid], stdout=stats, stderr=subprocess.STDOUT)
    try:
        for sample in range(10000):
            now = time.monotonic()
            if now - start >= 100:
                break
            try:
                fd = os.open(session / 'adapter/adapter_heartbeat.json', os.O_RDONLY | os.O_NOFOLLOW)
                try:
                    raw = os.read(fd, 65537)
                finally:
                    os.close(fd)
                assert len(raw) <= 65536
                hb = json.loads(raw)
                assert hb['run_id'] == manifest['run_id']
                seq, stamp = hb['seq'], hb['monotonic_s']
                assert type(seq) is int and isinstance(stamp, (int, float)) and math.isfinite(stamp)
                if seq != seen:
                    events.append({'seq': seq, 'producer_monotonic_s': stamp,
                        'sample_begin_monotonic_s': now, 'sample_end_monotonic_s': time.monotonic()})
                    seen = seq
                rss = 0
                for role, pid in pids.items():
                    ticks, resident = process_stat(pid)
                    assert ticks == starts[role] and resident >= 0
                    rss += resident
                rss_peak = max(rss_peak, rss)
            except (OSError, ValueError, KeyError, AssertionError) as error:
                errors.append({'sample': sample, 'type': type(error).__name__})
                break
            target = start + (sample + 1) * 0.01
            time.sleep(max(0.0, target - time.monotonic()))
    finally:
        end = time.monotonic()
        code = worker.wait(timeout=5) if end - start >= 100 else None
        if code is None:
            worker.terminate()
            try:
                code = worker.wait(timeout=3)
            except subprocess.TimeoutExpired:
                worker.kill()
                code = worker.wait(timeout=3)
skips = [(a['seq'], b['seq']) for a, b in zip(events, events[1:]) if b['seq'] != a['seq'] + 1]
gaps = [b['producer_monotonic_s'] - a['producer_monotonic_s'] for a, b in zip(events, events[1:])]
coverage = bool(events and events[0]['sample_begin_monotonic_s'] - start <= 0.1
    and end - events[-1]['sample_end_monotonic_s'] <= 0.1)
complete = not errors and not skips and len(events) >= 2 and end - start >= 99 and coverage
report = {'run_id': manifest['run_id'], 'case': case, 'image_id': manifest['image_id'],
    'source': manifest['source'], 'model_sha256': manifest['model_sha256'],
    'protocol_sha256': manifest['protocol_sha256'], 'trace_enabled': manifest.get('temporal_trace_enabled', False),
    'started_monotonic_s': start, 'finished_monotonic_s': end, 'processes': pids,
    'process_start_ticks': starts, 'sample_period_s': 0.01, 'events': events,
    'errors': errors, 'sequence_gaps': skips, 'window_edges_covered': coverage,
    'heartbeat_sequence_complete_in_observed_window': complete,
    'max_heartbeat_gap_s': max(gaps) if complete and all(x > 0 for x in gaps) else None,
    'peak_summed_rss_bytes': rss_peak if not errors else None, 'docker_stats_exit': code,
    'limitations': ['Polling can miss overwritten beats; no skipped sequence is certified.',
        'RSS is sampled, not a continuous maximum; CPU and RSS are screening metrics.',
        'The external observer perturbs scheduling equally by protocol, not provably equally in effect.',
        'This window excludes startup and containment and cannot establish worst-case latency.']}
with (out / 'sampling.json').open('x') as stream:
    json.dump(report, stream, indent=2)
print(out)
assert complete and report['max_heartbeat_gap_s'] is not None and code in (0, 124)
PY
)
~~~

Após terminar as quatro sessões, revisar comparativamente os manifests,
protocol/model/source/imagem e ambiente de execução. O sampler registra os
fingerprints para essa comparação. CPU é a média dos valores CPUPerc válidos
do docker-stats; linha de erro ou janela vazia é resultado inconclusivo.
RSS e heartbeat vêm de sampling.json. Não usar apenas o heartbeat terminal
para alegar histórico de gaps. Não introduzir uma quarta prova dinâmica
para preencher lacunas.

## 4. Fechar R1 e analisar o trace depois do encerramento

As sessões mantêm duration 180 s, finalização planejada aos 175 s e o
deadline original. Não aguardar exportação/flush para conter o container.
O writer não é uma condição para finalizar a supervisão. Footer pode faltar
após término normal forçado do processo ou nos drills; não aumentar o prazo
para produzi-lo. Prefixo válido é útil, porém não demonstra perdas totais zero,
ausência de fault ou atendimento a todos os critérios.

~~~bash
(
  set -euo pipefail
  read -r -p 'Raiz absoluta das quatro provas read-only: ' trace_root
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/commit.txt")"
  test ! -e "$trace_root/r1-evidence-review.json"
  /usr/bin/python3 -I tools/auto_tuning/check_r1_evidence.py \
    --root "$trace_root" --output "$trace_root/r1-evidence-review.json" \
    2>&1 | tee "$trace_root/r1-review-console.log"
  trace_analysis=$(mktemp -d "$trace_root/trace-analysis.XXXXXXXX")
  for trace_case in prepare-normal prepare-adapter prepare-session; do
    trace_run=$(/usr/bin/python3 -I -c \
      'import json,sys; print(json.load(open(sys.argv[1]))["run_id"])' \
      "$trace_root/$trace_case/manifest.json")
    set +e
    /usr/bin/python3 -I tools/auto_tuning/analyze_temporal_trace.py \
      --trace "$trace_root/$trace_case/adapter/temporal_trace.bin" \
      --run-id "$trace_run" --output "$trace_analysis/$trace_case.json" \
      --decoded-jsonl "$trace_analysis/$trace_case.jsonl" \
      > "$trace_analysis/$trace_case-console.log" 2>&1
    trace_rc=$?
    set -e
    printf '%s\n' "$trace_rc" > "$trace_analysis/$trace_case-exit-code.txt"
    test "$trace_rc" -le 2
  done
  printf 'Revisar R1 e análises: %s\n' "$trace_analysis"
)
~~~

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
  set -euo pipefail
  read -r -p 'Raiz absoluta da etapa 2: ' trace_root
  [[ "$trace_root" = /* ]]
  cd "$trace_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$trace_root/commit.txt")"
  test -z "$(git status --porcelain)"
  test ! -e "$trace_root/metadata-normal"
  /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
    --repo "$trace_root/gps_truck_nav" --build-dir "$trace_root/build" \
    --probe-dir "$trace_root/probe" --output-dir "$trace_root/metadata-normal" \
    --gui-mode desktop --fault-drill none --duration 180 --temporal-trace \
    2>&1 | tee "$trace_root/metadata-normal-console.log"
)
~~~

No terminal B, após READY e ainda durante essa preparação, executar o bloco
inteiro. O container vem do manifest/CID, nunca de busca pelo nome. Dentro
dele, a descoberta lê apenas argv[0] limitado para selecionar gzserver e
confere o PID do adaptador registrado pelo supervisor; não escolhe o primeiro
resultado ambíguo. O coletor abre /proc/PID/root no namespace apropriado,
compara device/inode e PID/mapas antes/depois. O JSON novo herda uid/gid do
diretório /evidence e permanece 0600; falha de ownership impede escrita.
O timeout externo limita a espera pelo cliente Docker; não garante matar uma
syscall de filesystem bloqueada dentro do container. O coletor permanece
fora do caminho de controle e a contenção independente conserva seu deadline.
Truncamento/timeout do relatório é ausência de evidência, nunca prova concluída.

~~~bash
(
  set -euo pipefail
  umask 077
  read -r -p 'Raiz absoluta da etapa 2, metadata-normal ainda ativo: ' trace_root
  [[ "$trace_root" = /* ]]
  trace_meta=$(mktemp -d "$trace_root/runtime-readbacks.XXXXXXXX")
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
guard = json.loads((session / 'guard_heartbeat.json').read_text())
assert info['State']['Running'] is True and guard['ready'] is True
assert guard['run_id'] == manifest['run_id'] and 0 <= time.monotonic() - guard['monotonic_s'] < 1
assert manifest['deadline_plan']['planned_completion_monotonic_s'] - time.monotonic() > 100
print(cid)
PY
  )
  timeout --signal=TERM --kill-after=2s 10s \
    /usr/bin/docker --host unix:///var/run/docker.sock exec -i "$trace_cid" \
    python3 -I - > "$trace_meta/processes.json" <<'PY'
import json, os, pathlib
def basename(pid):
    fd = os.open('/proc/%d/cmdline' % pid, os.O_RDONLY | os.O_NOFOLLOW)
    try:
        raw = os.read(fd, 4097)
    finally:
        os.close(fd)
    assert len(raw) <= 4096 and b'\0' in raw
    return pathlib.PurePosixPath(os.fsdecode(raw.split(b'\0', 1)[0])).name
guard = json.loads(pathlib.Path('/evidence/guard_heartbeat.json').read_text())
manifest = json.loads(pathlib.Path('/evidence/manifest.json').read_text())
assert manifest['mode'] == 'prepare' and guard['run_id'] == manifest['run_id']
adapter = guard['adapter_pid']
assert type(adapter) is int and adapter > 0 and basename(adapter) == 'commissioning_adapter'
entries = [entry.name for entry in os.scandir('/proc') if entry.name.isdecimal()]
assert len(entries) <= 2048
servers = []
for entry in entries:
    try:
        if basename(int(entry)) == 'gzserver':
            servers.append(int(entry))
    except (OSError, AssertionError):
        continue
assert len(servers) == 1 and servers[0] != adapter, 'No unique gzserver identity'
print(json.dumps({'run_id': manifest['run_id'], 'gzserver': servers[0], 'adapter': adapter}))
PY
  read -r trace_gz_pid trace_adapter_pid < <(/usr/bin/python3 -I -c \
    'import json,sys; p=json.load(open(sys.argv[1])); print(p["gzserver"],p["adapter"])' \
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
  test "$trace_identity_rc" -le 2
  /usr/bin/python3 -I - "$trace_root/metadata-normal" <<'PY'
import os, pathlib, stat, sys
parent = pathlib.Path(sys.argv[1])
report = parent / 'runtime_identity_readback.json'
assert not report.is_symlink()
info, owner = report.stat(), parent.stat()
assert stat.S_IMODE(info.st_mode) == 0o600 and (info.st_uid, info.st_gid) == (owner.st_uid, owner.st_gid)
assert os.access(report, os.R_OK)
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
  read -r -p 'Nome absoluto do único publisher de /clock observado acima: ' trace_clock_node
  [[ "$trace_clock_node" =~ ^/[A-Za-z0-9_/]+$ ]]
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
