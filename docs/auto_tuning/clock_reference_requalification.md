# Runbook — referências corrigidas, clock ainda em investigação

Este procedimento acompanha o
[relatório de cadência e referências](clock_cadence_reference_followup.md).
A única mudança operacional desta entrega é a cadência de referências na
fonte: uma publicação de `TwistStamped` por stamp serializado novo, mantendo
os comandos `Twist` periódicos e todas as proteções existentes. **A falha de
clock permanece sem correção. A instrumentação interna proposta não foi
integrada nem ativada.**

As etapas 1 e 2 são offline e não iniciam ROS, Docker ou Gazebo. As etapas
4 e 5 são planos condicionais para uma autorização futura de validação
read-only: não foram executadas nesta entrega. Nenhum bloco cria autorização
operacional, inicia a fonte de comandos ou executa uma quarta tentativa.

Preservar integralmente o ZIP original, a extração recebida e
`/home/marcus/nav2-normal-deadline.jZa13YIm/`, incluindo a terceira tentativa,
imagem, Run ID e autorização consumida. Todos os resultados abaixo usam
diretórios novos. Não aplicar reset, limpeza de evidências, prune ou remoção
de imagens.

## 1. Reprodução offline e diff completo

Executar o bloco completo em terminal normal, usando o checkout limpo do SHA
publicado desta entrega. O SHA solicitado é a revisão a conferir, não o
commit operacional da tentativa antiga. Os testes compilam/exercitam os cores
e usam substitutos locais para ROS; eles não executam a planta.

```bash
(
  set -euo pipefail
  read -r -p 'Caminho absoluto do checkout da entrega publicada: ' clock_reference_repo
  read -r -p 'SHA completo publicado desta entrega: ' clock_reference_commit
  [[ "$clock_reference_repo" = /* ]]
  [[ "$clock_reference_commit" =~ ^[0-9a-f]{40}$ ]]
  cd "$clock_reference_repo"
  test "$(git rev-parse HEAD)" = "$clock_reference_commit"
  test -z "$(git status --porcelain)"
  git merge-base --is-ancestor \
    d57844febbcc0456e257f44a1e347a00e4722e2f HEAD
  clock_reference_results=$(mktemp -d "$HOME/nav2-clock-reference-offline.XXXXXXXX")
  printf 'Resultados novos: %s\n' "$clock_reference_results"
  git rev-parse HEAD > "$clock_reference_results/checkout_commit.txt"
  /usr/bin/python3 -m unittest discover -s tests -v \
    2>&1 | tee "$clock_reference_results/unit_tests.log"
  git diff --check d57844febbcc0456e257f44a1e347a00e4722e2f HEAD \
    2>&1 | tee "$clock_reference_results/diff_check.log"
  git diff --stat d57844febbcc0456e257f44a1e347a00e4722e2f HEAD \
    > "$clock_reference_results/diff_stat.txt"
  git diff --binary d57844febbcc0456e257f44a1e347a00e4722e2f HEAD \
    > "$clock_reference_results/full_diff.patch"
  sha256sum "$clock_reference_results/full_diff.patch" \
    > "$clock_reference_results/full_diff.sha256"
  test -z "$(git status --porcelain)"
)
```

Interromper no primeiro erro. A aprovação dos testes demonstra os contratos
offline: preservação dos comandos periódicos, referências estritamente novas,
falha em conflitos/regressões e manutenção das demais proteções. Os substitutos
de ROS não demonstram descoberta, entrega DDS, QoS efetivo ou latência do host.

## 2. Auditar novamente o ZIP já extraído

Usar a raiz da extração existente, contendo `build/` e `trial/`, sem alterar
seus arquivos. Nesta sessão ela está em
`/workspace/scratch/e9fc6c5e3286/third_trial_evidence/extracted`; em outra máquina,
informar o caminho da mesma extração preservada. O auditor grava inventário,
hashes, cadências, pareamentos, duplicatas e limitações em um arquivo novo.

```bash
(
  set -euo pipefail
  read -r -p 'Caminho absoluto do checkout com o auditor publicado: ' clock_audit_repo
  read -r -p 'Raiz absoluta da extração existente, contendo build/ e trial/: ' clock_audit_archive
  [[ "$clock_audit_repo" = /* ]]
  [[ "$clock_audit_archive" = /* ]]
  test -f "$clock_audit_repo/tools/auto_tuning/audit_commissioning_cadence.py"
  test -f "$clock_audit_archive/build/status.json"
  test -f "$clock_audit_archive/build/installed-packages.tsv"
  test -f "$clock_audit_archive/trial/manifest.json"
  clock_audit_results=$(mktemp -d "$HOME/nav2-clock-archive-audit.XXXXXXXX")
  printf 'Auditoria nova: %s\n' "$clock_audit_results"
  git -C "$clock_audit_repo" rev-parse HEAD > "$clock_audit_results/auditor_commit.txt"
  /usr/bin/python3 -I "$clock_audit_repo/tools/auto_tuning/audit_commissioning_cadence.py" \
    --archive-dir "$clock_audit_archive" \
    --run-id 4422fae0d51647a99db1d330fc44b576 \
    --output "$clock_audit_results/third_trial_cadence_analysis.json" \
    2>&1 | tee "$clock_audit_results/auditor_console.log"
  sha256sum "$clock_audit_results/third_trial_cadence_analysis.json" \
    > "$clock_audit_results/analysis.sha256"
)
```

O Run ID é apenas filtro de identidade dos registros antigos. O auditor não
abre uma sessão, não reaproveita autorização e não transforma a tentativa
FAILED em sucesso. Ausências de `session_summary.json` e
`source/source_summary.json` devem continuar explícitas; não gerar substitutos.

## 3. Medir antes de escolher uma mudança de clock

A [auditoria upstream](clock_cadence_upstream_audit.md) identifica o source
Iron 3.7.0-3 baseado em `realTime` e a correção upstream para `simTime`.
O [plano de instrumentação](read_only_temporal_instrumentation_plan.md)
especifica a captura interna ainda não implementada. Nenhum dos blocos deste
runbook instala ou habilita esse trace. Primeiro implementar e revisar a
instrumentação em commit separado, com procedimento de ativação explícito,
armazenamento limitado, tratamento de perdas e medição da sua perturbação.

| Evidência ainda necessária | Condição de obtenção e interpretação |
|---|---|
| Caminho resolvido, SHA-256, build ID e pacote proprietário de `libgazebo_ros_init.so`, joints, Ackermann, `libgazebo_ros_node.so`, `librclcpp.so` e backend RMW | A extração estática da imagem identifica arquivos disponíveis; não comprova que eram os arquivos mapeados pelo `gzserver`. Na futura preparação autorizada, associar os hashes aos caminhos de `/proc/<pid>/maps`, identidade do processo e imagem. O mapa vivo do processo antigo encerrado não é recuperável. |
| `publish_rate` efetivo na inicialização do node proprietário de `/clock`, com nome/namespace/GID | Ler a configuração sem alterá-la; reter argv e arquivos de parâmetros. A implementação consultada constrói o throttler em `Load`; não presumir efeito de alteração posterior do parâmetro. |
| RMW efetivamente selecionado, bibliotecas mapeadas, configurações DDS e QoS oferecido/solicitado dos três tópicos | Pacotes Fast RTPS instalados, defaults de código ou `librmw_implementation.so` no `ldd` não identificam o backend utilizado nem o QoS de cada endpoint. |
| Publicação no produtor, envio, take no middleware e entrada/saída dos callbacks, com identificadores de amostra | Preservar metadados brutos e domínios dos relógios. Não chamar o monotônico amostrado no callback de chegada DDS; não converter timestamp desconhecido em latência. |
| Lotes do executor, chamadas ao guard e primeira falha observada no wrapper | Captura deve preservar a ordem e as decisões atuais; registrar intervalo da chamada causadora, sem inventar o instante interno exato do latch. |
| Cadência efetiva, relação entre avanço simulado e tempo real, backlog, perdas e custo do trace | Diferenciar produtor de transporte/processamento; uma coleta incompleta não refuta a existência da falha. |

Sequência de decisão:

1. Validar offline a correção independente das referências e preservar esta
   revisão identificada.
2. Integrar somente instrumentação read-only, revisar segurança e obter
   autorização específica antes de executar ROS/Gazebo. Medir baseline com
   taxa, plugin, QoS, executor e guard originais.
3. Usar os resultados para escolher **uma** alteração de clock por etapa:
   taxa configurada na inicialização, **ou** backport mínimo do throttler para
   `simTime`, **ou** mudança justificada do executor. Não misturar as três
   enquanto se tenta atribuir causalidade.
4. Revisar a alteração escolhida, gerar imagem nova e repetir build/probe e
   todas as provas read-only. Medir também o efeito sobre detecção e contenção.

Uma mudança de clock não pode aumentar os 100 ms, esperar catch-up depois
de movimento comprometido, filtrar a amostra ofensiva, fabricar timestamps,
usar retry/sleep para passar no gate ou publicar alvo não nulo com integridade
indeterminada. Se os dados ainda não discriminarem a causa, manter somente
a instrumentação e parar antes da mudança operacional de clock.

## 4. Build e probe de imagem nova — somente em etapa futura autorizada

**Não executar nesta entrega.** O build roda o validador em container;
`probe` inicia ROS/Gazebo. O SHA deve ter sido revisado para a etapa específica
e a autorização read-only deve cobrir explicitamente sua execução.
Não usar a aprovação da imagem antiga como aprovação desta imagem.

O bloco usa as CLIs existentes. Para uma coleta instrumentada, o commit e seu
procedimento de ativação ainda precisam ser implementados/revisados antes
deste passo; não há flag de trace disponível para acrescentar agora.

```bash
(
  set -euo pipefail
  read -r -p 'SHA completo futuro revisado para esta etapa read-only: ' clock_validation_commit
  read -r -p 'Checkout existente do repositório no host: ' clock_previous_repo
  [[ "$clock_validation_commit" =~ ^[0-9a-f]{40}$ ]]
  [[ "$clock_previous_repo" = /* ]]
  test -d "$clock_previous_repo"
  test "$clock_validation_commit" != d57844febbcc0456e257f44a1e347a00e4722e2f
  clock_validation_root=$(mktemp -d "$HOME/nav2-clock-reference-readonly.XXXXXXXX")
  printf 'GUARDE ESTA PASTA: %s\n' "$clock_validation_root"
  printf '%s\n' "$clock_validation_commit" > "$clock_validation_root/checkout_commit.txt"
  git -C "$clock_previous_repo" fetch origin engineering/2026-10-preflight-gates \
    2>&1 | tee "$clock_validation_root/fetch.log"
  git -C "$clock_previous_repo" merge-base --is-ancestor "$clock_validation_commit" FETCH_HEAD
  git -C "$clock_previous_repo" merge-base --is-ancestor \
    d57844febbcc0456e257f44a1e347a00e4722e2f "$clock_validation_commit"
  GIT_LFS_SKIP_SMUDGE=1 git -C "$clock_previous_repo" worktree add --detach \
    "$clock_validation_root/gps_truck_nav" "$clock_validation_commit" \
    2>&1 | tee "$clock_validation_root/checkout.log"
  cd "$clock_validation_root/gps_truck_nav"
  git lfs checkout 2>&1 | tee "$clock_validation_root/lfs_checkout.log"
  git lfs fsck 2>&1 | tee "$clock_validation_root/lfs_fsck.log"
  test "$(git rev-parse HEAD)" = "$clock_validation_commit"
  test -z "$(git status --porcelain)"
  /usr/bin/python3 -m unittest discover -s tests -v \
    2>&1 | tee "$clock_validation_root/offline_tests.log"
  /usr/bin/python3 -I tools/auto_tuning/desktop_display.py diagnose \
    --output-dir "$clock_validation_root/display-diagnostic" \
    2>&1 | tee "$clock_validation_root/display-diagnostic-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py build \
    --repo "$clock_validation_root/gps_truck_nav" \
    --output-dir "$clock_validation_root/build" \
    2>&1 | tee "$clock_validation_root/build-console.log"
  /usr/bin/python3 -I tools/auto_tuning/local_phase_a.py probe \
    --repo "$clock_validation_root/gps_truck_nav" \
    --build-dir "$clock_validation_root/build" \
    --output-dir "$clock_validation_root/probe" \
    --navigation-profile candidate20kmh \
    2>&1 | tee "$clock_validation_root/probe-console.log"
)
```

Exigir `DISPLAY_DIAGNOSTIC_PASS`, `IMAGE_VALIDATED` e
`OBSERVATIONS_COLLECTED`; preservar digest, inventário, logs e manifest de
source. Falha de LFS, build, diagnóstico ou probe interrompe a sequência.
Não repetir automaticamente para obter um resultado favorável. Esses estados
não aprovam Gate 0 nem medem a cadência da referência em execução ativa.

## 5. Três provas desktop na mesma imagem nova

Somente depois de revisar o probe e dentro da autorização read-only específica.
Os três procedimentos devem usar a mesma imagem e o mesmo source, com
diretórios e Run IDs novos. O modo desktop mantém Gazebo e RViz interativos;
`prepare` não inicia a fonte nem cria publisher de atuação.

```bash
(
  set -euo pipefail
  read -r -p 'Pasta absoluta nav2-clock-reference-readonly criada na etapa anterior: ' clock_validation_root
  [[ "$clock_validation_root" = /* ]]
  cd "$clock_validation_root/gps_truck_nav"
  test "$(git rev-parse HEAD)" = "$(cat "$clock_validation_root/checkout_commit.txt")"
  test -z "$(git status --porcelain)"
  test -f "$clock_validation_root/build/status.json"
  test -f "$clock_validation_root/probe/status.json"
  for clock_drill in none adapter session; do
    case "$clock_drill" in
      none) clock_prepare_name=normal ;;
      adapter) clock_prepare_name=adapter ;;
      session) clock_prepare_name=session ;;
    esac
    test ! -e "$clock_validation_root/prepare-$clock_prepare_name"
    /usr/bin/python3 -I tools/auto_tuning/commissioning.py prepare \
      --repo "$clock_validation_root/gps_truck_nav" \
      --build-dir "$clock_validation_root/build" \
      --probe-dir "$clock_validation_root/probe" \
      --output-dir "$clock_validation_root/prepare-$clock_prepare_name" \
      --gui-mode desktop --fault-drill "$clock_drill" --duration 180 \
      2>&1 | tee "$clock_validation_root/prepare-$clock_prepare_name-console.log"
  done
  test ! -e "$clock_validation_root/r1_evidence_review.json"
  /usr/bin/python3 -I tools/auto_tuning/check_r1_evidence.py \
    --root "$clock_validation_root" \
    --output "$clock_validation_root/r1_evidence_review.json" \
    2>&1 | tee "$clock_validation_root/r1-review-console.log"
)
```

O validador exige a preparação normal e as duas injeções de falha, zero
publishers de atuação, identidades compatíveis, encerramento do container
(`Running=false`, `Pid=0`) e revogação X11. A sessão normal deve concluir
telemetria e resumo dentro do prazo absoluto original de 180 s, com início
planejado da finalização aos 175 s. As provas de contenção não podem ampliar
os limites existentes. Não fornecer nem gerar autorização de movimento.

## 6. Limites da aprovação e ponto de parada

`R1_READ_ONLY_VALIDATED` é necessário para a nova imagem, mas não suficiente
para declarar resolvida a falha temporal. Uma preparação sem publishers de
atuação também **não exercita a cadência de referências da fonte ativa no
transporte ROS/DDS**: a fonte nem é iniciada. Testes offline com stubs validam
a lógica implementada; não substituem essa medição operacional futura.
Não iniciar a fonte em `prepare` para tentar preencher essa lacuna.

Depois das provas, revisar completude do trace, hashes de bibliotecas
efetivamente mapeadas, configuração de inicialização, RMW/QoS, limites de
atraso, perdas e perturbação da instrumentação. Atualizar a conclusão causal
apenas até onde essas evidências permitirem. Reavaliar `CORRIDOR_CLEAR` na
imagem/modelo/posição pertinentes pelo procedimento já existente; a aprovação
da imagem antiga não se transfere automaticamente.

**Parar após a revisão read-only.** A terceira tentativa continua FAILED;
0,666 mm não é demonstração de movimento controlado. Uma eventual execução
dinâmica precisará de outra decisão explícita, autorização de uso único e
Run ID novos, fora deste runbook. Não há comando para a quarta tentativa
aqui. Gates 0 e 1 permanecem `NOT_YET_VERIFIED`; Nav2 e auto-tuning continuam
dependentes do primeiro deslocamento reproduzível e medido.
