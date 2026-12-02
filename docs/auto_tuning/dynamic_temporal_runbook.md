# Runbook — evidências da terceira tentativa e próxima qualificação

> Runbook histórico da entrega `d57844f`. O ZIP solicitado abaixo já foi
> recebido e analisado. Para o estado atual, usar
> [Requalificação de clock e referências](clock_reference_requalification.md).

Este documento acompanha [a investigação](dynamic_temporal_investigation.md).
A entrega atual não corrige o runtime: a prioridade é discriminar a causa
sem alterar a regra fail-safe de 100 ms. Não executar uma quarta tentativa.
Não apagar ou reutilizar autorização, Run ID, container ou pasta antiga.

## 1. Arquivos existentes necessários — nenhuma simulação nova

Diretório informado no host:
`/home/marcus/nav2-normal-deadline.jZa13YIm/trial-straight-4422fae0/`.
Fornecer os arquivos abaixo preservando seus bytes e nomes relativos. Ausência
também é informação: indicar o nome ausente, sem criar um substituto.

| Caminhos relativos exatos | Uso |
| --- | --- |
| `adapter/adapter_events.jsonl`, `adapter/adapter_heartbeat.json`, `adapter.log` | Comandos aceitos/recusados, snapshots, episódios de sync e falha terminal |
| `source/source_commands.jsonl`, `source/source_heartbeat.json`, `source/source_summary.json`, `source.log` | Rampa solicitada, clock local da fonte, estado e encerramento |
| `observer/telemetry_raw.jsonl`, `observer/telemetry_synchronized.jsonl`, `observer/telemetry_summary.json`, `observer/observer_heartbeat.json`, `observer.log` | Resposta observada e limitações do casamento temporal em processo separado |
| `manifest.json`, `protocol.json`, `adapter_parameters.json`, `session_commands.jsonl` | Identidade, configuração consumida e processos lançados |
| `guard_fault.json`, `guard_heartbeat.json`, `session_summary.json`, `runtime_status.json` | Sequência de supervisão e finalização |
| `commissioning_report.json`, `containment.json`, `display_cleanup.json` | Resultado, parada do container e revogação X11 |
| `bringup.log`, `observation_world.world`, `presentation_manifest.json` | Mensagens de produtor e mundo realmente preparado |

Na pasta de build usada pela tentativa, solicitar `status.json`,
`source_manifest.json`, `image_id.txt`, `image_inspect.json` e
`installed-packages.tsv`. No layout do runbook anterior, essa pasta é
`/home/marcus/nav2-normal-deadline.jZa13YIm/build/`; confirmar a referência
registrada no manifest, sem presumir que os arquivos existam. Se já houver
registros de QoS, parâmetros `/gazebo`, `publish_rate`, versões/hash dos plugins,
RMW ou inspeção do container, fornecer também os registros existentes e seus
nomes. Não iniciar um container para preencher lacunas nesta etapa.

Não são necessários cookies X11, tokens, senhas ou conteúdo de arquivos de
credenciais. Não encaminhar um `.Xauthority`. A autorização consumida deve
continuar preservada no host; esta análise não a valida nem a reutiliza.

### Análise offline do arquivo existente

Após obter o checkout desta entrega, executar o bloco completo abaixo em um
terminal normal. Ele lê os arquivos existentes e escreve somente em uma pasta
nova fora da evidência. Não inicia ROS, Docker, Gazebo ou fonte de comando.
Se algum arquivo requerido para análise estiver ausente ou inválido, preservar
a mensagem; não corrigir manualmente os logs de origem.

```bash
(
  set -euo pipefail
  read -r -p 'Caminho absoluto do checkout com o analisador publicado: ' temporal_repo
  test -f "$temporal_repo/tools/auto_tuning/analyze_commissioning_temporal.py"
  temporal_archive=/home/marcus/nav2-normal-deadline.jZa13YIm/trial-straight-4422fae0
  test -d "$temporal_archive"
  temporal_report_root=$(mktemp -d "$HOME/nav2-temporal-offline.XXXXXXXX")
  printf 'Relatório novo: %s\n' "$temporal_report_root"
  /usr/bin/python3 -I "$temporal_repo/tools/auto_tuning/analyze_commissioning_temporal.py" \
    --evidence-dir "$temporal_archive" \
    --run-id 4422fae0d51647a99db1d330fc44b576 \
    --output "$temporal_report_root/temporal_analysis.json"
)
```

O Run ID acima é usado somente como filtro de identidade de arquivos já
arquivados. Isso não cria uma sessão ou reutiliza autorização. O relatório
nunca declara validação dinâmica. O sucesso do analisador significa apenas
que produziu uma análise dos registros disponíveis.

## 2. Critério para selecionar uma correção futura

Ler as evidências antes de implementar política de sincronização. Se ainda
insuficientes, implementar e revisar a instrumentação read-only especificada
na investigação. Ela deve identificar primeiro latch e ordem dos callbacks,
sem influenciar o guard ou criar publishers de comando. A mudança deve ser
outro commit explícito, com análise de perturbação e limites do buffer.

| Resultado discriminado | Próxima investigação possível | Critério de segurança |
| --- | --- | --- |
| Cadência real de `/clock` insuficiente | Avaliar configuração do produtor e frequência, sem modificar a planta física | Medir progresso/stamps; manter janela 100 ms, todos os watchdogs e falha terminal após movimento |
| Clock publicado/recebido em tempo, callback processado tarde | Medir executor persistente e remover custo administrativo demonstrado | Não deslocar verificação para depois de um lote que oculta amostra ofensora; provar latência de detecção e publicação |
| Perda/atraso DDS | Caracterizar RMW, QoS efetivo e filas | Não eliminar evidência selecionando apenas samples convenientes; nenhum alvo não nulo quando integridade indeterminada |
| Produtor com stamp inconsistente | Corrigir o produtor com prova independente | Não fabricar stamp no consumidor nem usar extrapolação para passar na janela |
| Causas ainda indistintas | Ampliar somente instrumentação limitada | Nenhum avanço para movimento |

Uma mudança de taxa ou executor pode melhorar disponibilidade sem garantir
determinismo. Nenhuma delas será declarada correção apenas porque um teste
nominal deixou de falhar.

## 3. Nova imagem — plano condicional, não executar nesta entrega

**Somente depois da instrumentação/correção revisada e de autorização explícita
para a validação read-only.** O código atual de diagnóstico não basta para
resolver as lacunas. `probe` e `prepare` iniciam ROS/Gazebo: continuam fora do
escopo autorizado desta sessão. Build executa o validador da imagem em container;
também não foi realizado nesta entrega.

O bloco abaixo é um procedimento futuro completo. Exige SHA revisado informado
explicitamente, checkout isolado e diretórios novos; não faz reset do checkout
antigo. Não usar prune, `--no-cache`, reset/force-push ou remoção de imagens.

```bash
(
  set -euo pipefail
  read -r -p 'SHA completo futuro da instrumentação/correção revisada: ' temporal_commit
  [[ "$temporal_commit" =~ ^[0-9a-f]{40}$ ]]
  test "$temporal_commit" != b687d18587f7382eb7f4fdf77f254f371f6144a4
  read -r -p 'Checkout existente do repositório no host: ' temporal_previous_repo
  test -d "$temporal_previous_repo"
  temporal_validation_root=$(mktemp -d "$HOME/nav2-temporal-readonly.XXXXXXXX")
  printf 'GUARDE ESTA PASTA: %s\n' "$temporal_validation_root"
  printf '%s\n' "$temporal_commit" > "$temporal_validation_root/checkout_commit.txt"
  git -C "$temporal_previous_repo" fetch origin engineering/2026-10-preflight-gates \
    2>&1 | tee "$temporal_validation_root/fetch.log"
  git -C "$temporal_previous_repo" merge-base --is-ancestor "$temporal_commit" FETCH_HEAD
  git -C "$temporal_previous_repo" merge-base --is-ancestor \
    b687d18587f7382eb7f4fdf77f254f371f6144a4 "$temporal_commit"
  GIT_LFS_SKIP_SMUDGE=1 git -C "$temporal_previous_repo" worktree add --detach \
    "$temporal_validation_root/gps_truck_nav" "$temporal_commit" \
    2>&1 | tee "$temporal_validation_root/checkout.log"
  cd "$temporal_validation_root/gps_truck_nav"
  git lfs checkout 2>&1 | tee "$temporal_validation_root/lfs_checkout.log"
  git lfs fsck 2>&1 | tee "$temporal_validation_root/lfs_fsck.log"
  test "$(git rev-parse HEAD)" = "$temporal_commit"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -m unittest discover -s tests -v \
    2>&1 | tee "$temporal_validation_root/offline_tests.log"
  /usr/bin/python3 -I tools/auto_tuning/desktop_display.py diagnose \
    --output-dir "$temporal_validation_root/display-diagnostic" \
    2>&1 | tee "$temporal_validation_root/display-diagnostic-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$temporal_validation_root/gps_truck_nav" \
    --output-dir "$temporal_validation_root/build" \
    2>&1 | tee "$temporal_validation_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$temporal_validation_root/gps_truck_nav" \
    --build-dir "$temporal_validation_root/build" \
    --output-dir "$temporal_validation_root/probe" \
    --navigation-profile candidate20kmh \
    2>&1 | tee "$temporal_validation_root/probe-console.log"
)
```

Interromper no primeiro erro. Exigir `DISPLAY_DIAGNOSTIC_PASS`,
`IMAGE_VALIDATED`, inventário/hashes preservados e `OBSERVATIONS_COLLECTED`.
Esses resultados não autorizam movimento nem aprovam Gate 0. Antes de preparar,
confirmar que a imagem contém a instrumentação revisada de fato; o bloco não
instala instrumentação inexistente nem habilita flags que ainda não foram definidas.

## 4. Requalificação read-only na mesma nova imagem

Após revisão do probe e dentro da autorização read-only específica, repetir
as três provas necessárias. Cada execução deve criar Run ID próprio, sem
fonte dinâmica nem publishers de comando/atuação. Sem `START`, execute ou
geração de autorização operacional. Nenhuma prova antiga aprova a nova imagem.

```bash
(
  set -euo pipefail
  read -r -p 'Pasta absoluta nav2-temporal-readonly criada na etapa anterior: ' temporal_validation_root
  cd "$temporal_validation_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$temporal_validation_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  for temporal_drill in none adapter session; do
    case "$temporal_drill" in none) temporal_name=normal ;; *) temporal_name="$temporal_drill" ;; esac
    test ! -e "$temporal_validation_root/prepare-$temporal_name"
    /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
      --repo "$temporal_validation_root/gps_truck_nav" \
      --build-dir "$temporal_validation_root/build" \
      --probe-dir "$temporal_validation_root/probe" \
      --output-dir "$temporal_validation_root/prepare-$temporal_name" \
      --gui-mode desktop --fault-drill "$temporal_drill" --duration 180 \
      2>&1 | tee "$temporal_validation_root/prepare-$temporal_name-console.log"
  done
  /usr/bin/python3 -I tools/auto_tuning/check_r1_evidence.py \
    --root "$temporal_validation_root" \
    --output "$temporal_validation_root/r1_evidence_review.json" \
    2>&1 | tee "$temporal_validation_root/r1-review-console.log"
)
```

Critérios cumulativos, sem promoção automática:

1. Preparação normal: `PREPARATION_COLLECTED`, motivo terminal normal esperado,
   telemetria `VERIFIED`, sem FAULT, zero publishers; finalização planejada aos
   175 s dentro do limite absoluto de 180 s.
2. Drills do adaptador e supervisor: perda detectada e contenção comprovada
   pelos validadores existentes, sem ampliar orçamento de segurança.
3. Toda sessão: container encerrado (`Running=false`, `Pid=0`), credenciais X11
   revogadas, arquivos íntegros e identidades de imagem/modelo/SHA compatíveis.
4. Instrumentação: completude ou perdas explicitadas, callback causador e
   cadência identificados; ausência de movimento inesperado; análise de
   perturbação e de backlog. Um R1 aprovado sozinho não resolve a causa temporal.
5. Consolidar R1 somente após avaliar as três provas; reavaliar corredor
   `CORRIDOR_CLEAR` na imagem/modelo/posição pertinentes usando o procedimento
   existente. Aprovação do corredor anterior não se transfere automaticamente.

**Ponto de parada obrigatório:** entregar os artefatos, revisar a causa e a
correção. Uma futura tentativa de deslocamento requer decisão/autorização nova
e um Run ID novo. Não há autorização ou comando para essa tentativa neste
runbook. Gates 0 e 1 permanecem `NOT_YET_VERIFIED`; Nav2 e auto-tuning aguardam
o primeiro deslocamento controlado reproduzível e medido.

## 5. Reprodução offline e diff completo desta entrega

No checkout do commit publicado desta investigação:

```bash
(
  set -euo pipefail
  python3 -m unittest discover -s tests -v
  git diff --check b687d18587f7382eb7f4fdf77f254f371f6144a4 HEAD
  git diff --stat b687d18587f7382eb7f4fdf77f254f371f6144a4 HEAD
  git diff --binary b687d18587f7382eb7f4fdf77f254f371f6144a4 HEAD
)
```

Este último bloco não inicia a planta. Os testes usam relógios sintéticos e
substitutos locais; validam código e contratos, não timing do `ipt-sim-01`.
