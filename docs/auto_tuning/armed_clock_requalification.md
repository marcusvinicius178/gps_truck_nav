# Coerência temporal antes do primeiro movimento — revisão de 30/11/2026

Base remota conferida: `dbc275f4b337f3147544eafc3b4da5a25c49cd91`.
PR #2 continua DRAFT, aberta e sem merge. Esta entrega usa apenas código,
testes sintéticos e leitura das evidências existentes. Não cria terceira
autorização e não executa o modo operacional.

## Diagnóstico causal e limite da evidência

Foram lidos integralmente os registros preservados
`Eingefügter Text(20261127-231517).txt` (338 linhas) e
`Eingefügter Text(20261130-124150).txt` (400 linhas), além do código da base.
São transcrições do host, não uma captura direta do estado atual do ipt-sim-01.

Na segunda tentativa, Run ID `d24fb09ab6eb47d2ba2cddd290a32a09`:

- Imagem `sha256:af3be2f9c131a62b0536fb5584dc9ba25a37fda3ddedf95f1c43522bae446d80`.
- START válido em monotonic `40371.941952881`; grafo 1/1/1 válido, sem predicado reprovado.
- ARMED em `40372.218005859`; oito comandos zero recebidos e sete publicados.
- Falha `SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW` em aproximadamente `40372.54636435`.
- Último clock do adaptador `26.254041`; odometria/juntas `26.360697`:
  sensores 106,656 ms adiantados em relação ao último clock processado.
- No observer independente, o próximo clock `26.367363` foi recebido em
  `40372.549618235`, aproximadamente 3,254 ms depois do evento de falha.
- Antes de ARMED ocorreram seis episódios de reconciliação, todos recuperados.
- Contenção confirmada, `Running=false`, `Pid=0`, X11 revogado. Nenhum comando
  não nulo foi registrado; isso não equivale a validação dinâmica da planta.

**Defeito comprovado no código:** `poll()` só admitia reconciliação quando
`state != ARMED`. O callback de comando, já em ARMED, também chamava `health()`
diretamente e transformava o snapshot desencontrado em falha terminal.
Assim, o mesmo padrão recuperável durante a preparação era terminal logo após
o primeiro zero de arming, antes de qualquer comando de movimento.

**Ainda não comprovado:** a latência exata DDS versus o escalonamento no processo
do adaptador. A observação do outro processo não prova quando seu callback de
clock teria ocorrido. A documentação oficial de
[executores ROS 2 Iron](https://github.com/ros2/ros2_documentation/blob/iron/source/Concepts/Intermediate/About-Executors.rst#L151)
(blob `ec15e588dec00989a23c8e53e67b089137e785c4`) não garante ordenação FIFO
global entre tópicos. `spin_some` não é uma barreira de coerência entre clock,
odometria, juntas e comandos. Não foi trocado o executor, QoS, sensor ou taxa.

## Alterações e contrato

| Arquivo / ponto | Alteração e justificativa |
| --- | --- |
| `commissioning_adapter/guard.hpp`: `observe_*`, `capture_clock_mismatch`, `poll`, `command` | Registrar o primeiro descompasso no callback; prazo não renovável; usar a mesma avaliação no comando e no laço. ARMED ainda exclusivamente zero pode perder a qualificação e voltar a ARMING sem publicar. |
| Mesmo guard: `motion_committed`, `armed_once_` | Após a primeira saída não nula, qualquer descompasso continua terminal. Ao requalificar, perdas de grafo e watchdog de comandos mantêm a rigorosidade de uma sessão já armada. |
| `commissioning_adapter/adapter.cpp`: `temporal_snapshot` e COMMAND | Evidenciar snapshot inicial do episódio, estado inicial, prazo absoluto de ARMING, bloqueio após movimento e Run ID dos comandos, além dos campos temporais existentes. |
| `commissioning_source.py`: `SourceTimeline.tick` | Antes de solicitar qualquer valor não nulo, uma perda de qualificação descarta o início provisório e mantém zero. Após nova qualificação, a rampa começa do zero. Após qualquer solicitação não nula, perda de ARMED continua terminal, sem reinício automático. |
| `commissioning.py`: `StartPrompt` e `run` | Remover a thread daemon bloqueada em `input()`. Leitura limitada via `select`/`os.read`, sem thread de stdin, EOF ou resposta inválida sem START; cancelamento encerra a espera. |
| `commissioning_adapter/self_test.hpp` | Smoke da imagem exercita também ARMED zero, inibição, recuperação e timeout usando exclusivamente valores em memória, sem inicializar ROS. |

Requalificação permitida somente antes de saída não nula e com velocidade/yaw
observados na banda de parada. Durante o descompasso não sai **nenhuma**
publicação do adaptador, nem zero. A última saída elegível neste caminho era
zero. Não há repetição de comando armazenado. Comando não nulo recebido enquanto
o estado está desqualificado causa falha terminal, inclusive se a fonte ainda
viu um heartbeat ARMED antigo. A fonte e o adaptador não presumem sincronismo
entre processos; uma corrida desse tipo falha de modo seguro.

Recuperação dentro do prazo apenas permite iniciar nova qualificação: exige
parada fresca por 1 s de parede, avanço de pelo menos 0,5 s dos stamps de odometria
e zero autorizado fresco. O crédito anterior de parada/zero é descartado.
Repetições, novos callbacks e zeros não prorrogam a janela pendente.

| Proteção | Valor e referência |
| --- | --- |
| Janela futura permitida do sensor | 0,100 s de simulação, inalterada |
| Reconciliação de callback | menos de 0,100 s monotônico desde o primeiro sensor desencontrado; inalterado |
| Comando / lease do guard | 0,250 / 0,500 s, inalterados; continuam ativos durante requalificação |
| Frescor de observações / clock parado | 0,500 / 1,000 s, inalterados |
| ARMING | 45 s monotônicos desde a construção do adaptador; agora explícito em todos os caminhos ARMING, sem reinício após START/recuperação |
| Fonte | limite total de 45 s de parede, inalterado; requalificar não reinicia esse limite |

Os 45 s já existiam como corte de startup em caminhos de erro, mas não cobriam
todos os caminhos de espera por parada/zero. Agora a expiração produz
`ARMING_DEADLINE_EXPIRED`. O heartbeat registra `arming_deadline_monotonic_s`;
o prompt informa o tempo restante. O prazo inclui bringup, descoberta, espera
humana e qualificação, **não começa quando o operador vê o prompt**. Não foi
aumentado para acomodar espera humana. Se expirar, preservar a tentativa e
revisar separadamente; nunca apagar `authorization.used` ou reutilizar o Run ID.

Regressões de stamps, NaN, timestamps negativos, envelhecimento real, clock
congelado, perda de lease/grafo/GID, movimento inesperado e persistência continuam
falhas. FAULT é terminal; clock posterior, zero, START tardio ou cancelamento
não rearmam uma tentativa encerrada. Limites físicos, conversão, geometria,
roteamento Nav2, supervisão independente, X11 e finalização R1 foram preservados.

## Validação offline

**779 testes passaram, sem falhas, erros ou testes ignorados; 37 regressões novas.**
`evidence/armed_clock_unit_tests.log` contém a suíte completa e
`evidence/armed_clock_offline_summary.json` registra os resultados, arquivos
preservados e limites da validação. Os testes novos compilam o guard C++ real
com `-Werror`, reproduzem oito entradas zero/sete saídas zero e os timestamps
informados, permutam clock/odom/juntas com comandos intercalados e verificam
recuperação, timeout, comandos não nulos proibidos, cancelamento e não retomada.
Os instantes de parede dos testes são sintéticos; não se afirma replay DDS.

Os testes Python verificam a espera de START com pipe real parcialmente preenchido,
processo terminando com stdin ainda aberto, EOF, resposta longa, cancelamento,
requalificação da fonte e manutenção dos limites. As regressões anteriores de
contenção, identidade e finalização normal continuam obrigatórias. Não foi
construído um simulador nem usado um publisher ROS neste Work. A compilação do
wrapper ROS completo e o comportamento real dependem da imagem nova no host.

## Nova validação no ipt-sim-01 — exclusivamente read-only

Preservar integralmente `/home/marcus/nav2-endpoint-diagnostic.Oot8FwYf/`,
inclusive ambas as tentativas falhas, autorizações consumidas, seus marcadores,
imagens e logs. A segunda está em `trial-straight-d24fb09a`. A identificação
da primeira não foi inventada: manter a pasta original completa.

### 1. Checkout novo e build com cache

Executar na sessão gráfica local do operador, sem sudo, sem substituir
DISPLAY/XAUTHORITY e sem instalar ROS no host. Inserir o SHA completo publicado
com esta correção. Nenhum diretório existente recebe novos resultados.

```bash
read -r -p 'SHA completo da correção de coerência temporal: ' sync_commit
(
  set -euo pipefail
  [[ "$sync_commit" =~ ^[0-9a-f]{40}$ ]]
  test "$sync_commit" != dbc275f4b337f3147544eafc3b4da5a25c49cd91
  previous_repo=/home/marcus/nav2-endpoint-diagnostic.Oot8FwYf/gps_truck_nav
  test -d "$previous_repo"
  sync_root=$(mktemp -d "$HOME/nav2-armed-sync.XXXXXXXX")
  printf 'GUARDE ESTA PASTA: %s\n' "$sync_root"
  printf '%s\n' "$sync_commit" > "$sync_root/checkout_commit.txt"
  git -C "$previous_repo" fetch origin engineering/2026-10-preflight-gates \
    2>&1 | tee "$sync_root/fetch.log"
  git -C "$previous_repo" merge-base --is-ancestor "$sync_commit" FETCH_HEAD
  git -C "$previous_repo" merge-base --is-ancestor \
    dbc275f4b337f3147544eafc3b4da5a25c49cd91 "$sync_commit"
  GIT_LFS_SKIP_SMUDGE=1 git -C "$previous_repo" worktree add --detach \
    "$sync_root/gps_truck_nav" "$sync_commit" 2>&1 | tee "$sync_root/checkout.log"
  cd "$sync_root/gps_truck_nav"
  git lfs checkout 2>&1 | tee "$sync_root/lfs_checkout.log"
  git lfs fsck 2>&1 | tee "$sync_root/lfs_fsck.log"
  test "$(git rev-parse HEAD)" = "$sync_commit"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$sync_root/gps_truck_nav" --output-dir "$sync_root/build" \
    2>&1 | tee "$sync_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$sync_root/gps_truck_nav" --build-dir "$sync_root/build" \
    --output-dir "$sync_root/probe" --navigation-profile candidate20kmh \
    2>&1 | tee "$sync_root/probe-console.log"
)
```

Não usar `--no-cache`, prune ou remover imagens. Se LFS/build/probe falhar,
interromper nesse estágio e conservar a pasta. O build executa o smoke do core
sem ROS/publicação. O probe usa a planta isolada, sem fonte operacional.

### 2. Três preparações desktop e consolidação R1

Uma normal, uma falha do adaptador e uma do supervisor. Todos os comandos abaixo
são `prepare`; nenhum contém START ou autorização. Falha interrompe a sequência.

```bash
read -r -p 'Pasta completa nav2-armed-sync desta tentativa: ' sync_root
(
  set -euo pipefail
  cd "$sync_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$sync_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  for drill in none adapter session; do
    case "$drill" in none) name=normal ;; *) name="$drill" ;; esac
    test ! -e "$sync_root/prepare-$name"
    /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
      --repo "$sync_root/gps_truck_nav" --build-dir "$sync_root/build" \
      --probe-dir "$sync_root/probe" --output-dir "$sync_root/prepare-$name" \
      --gui-mode desktop --fault-drill "$drill" --duration 180 \
      2>&1 | tee "$sync_root/prepare-$name-console.log"
  done
  /usr/bin/python3 -I tools/auto_tuning/check_r1_evidence.py \
    --root "$sync_root" --output "$sync_root/r1_evidence_review.json" \
    2>&1 | tee "$sync_root/r1-review-console.log"
)
```

O fallback Xvfb permanece testado offline. Se for escolhido para execução futura,
deverá receber suas próprias provas na imagem nova; provas desktop não o aprovam.

### 3. Cancelamento independente e critérios

Em outro terminal, informar **a pasta exata da preparação ativa**, por exemplo
`.../prepare-normal`. O comando contém apenas o container identificado nessa pasta.

```bash
read -r -p 'Pasta completa da preparação ativa a encerrar: ' sync_session
(
  set -euo pipefail
  test -f "$sync_session/manifest.json"
  sync_root=$(dirname "$sync_session")
  /usr/bin/python3 -I "$sync_root/gps_truck_nav/tools/auto_tuning/commissioning.py" stop \
    --session-dir "$sync_session"
  /usr/bin/python3 -I "$sync_root/gps_truck_nav/tools/auto_tuning/commissioning.py" status \
    --session-dir "$sync_session"
)
```

Exigir antes de nova revisão:

- `IMAGE_VALIDATED`, probe correspondente ao novo commit/ID de imagem.
- `R1_READ_ONLY_VALIDATED` com zero publishers de atuação em cada preparação.
- Normal: `TELEMETRY_COLLECTED`, `error=null`, confirmação R1 e identidades corretas.
- Drills: contenção menor que 3 s, `Running=false`, `Pid=0`; X11 revogado/removido
  nas três preparações; nenhuma autorização ou fonte operacional criada.
- Episódios temporais: recuperação dentro dos mesmos 100 ms, seguida de nova
  qualificação; persistência e dados inválidos devem continuar falhando.

Preservar a pasta nova inteira: build/probe, console logs, três manifests e
reports, adapter events/heartbeats, telemetry summaries/JSONL, guard/session
summaries, `containment.json`, `display_cleanup.json`, revisão R1 e SHA do checkout.
Não apagar as falhas se a sequência parar. Não inserir credenciais X11 em pacotes.

**Limite da conclusão:** preparações sem publisher não exercitam o fluxo ROS
ARMED/zero real. Esse caminho está coberto pelo core sintético e smoke; testes
com fonte/atuação real continuam pendentes de decisão posterior. Nenhuma terceira
tentativa está autorizada por este documento. As duas autorizações antigas estão
consumidas; não as reutilizar ou remover seus marcadores. Gate 0 e Gate 1 seguem
`NOT_YET_VERIFIED`, e a imagem antiga não aprova a nova.
