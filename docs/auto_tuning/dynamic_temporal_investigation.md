# Falha temporal após atuação — investigação offline de 30/11/2026

> Registro histórico da entrega `d57844f`. O ZIP completo e o relatório
> independente foram recebidos posteriormente. A análise atual e a correção
> separada das referências estão em
> [Cadência de clock e referências](clock_cadence_reference_followup.md).
> As limitações de acesso abaixo descrevem o momento daquela investigação.

## Decisão e escopo

**Diagnóstico causal parcial; correção operacional não selecionada.** A evidência
disponível demonstra que o guard deve rejeitar o snapshot informado, mas não
permite atribuir o desalinhamento ao produtor, DDS ou executor. Remover o latch,
esperar outro `/clock` após atuação ou escolher uma amostra antiga que passe no
teste alteraria a proteção sem demonstrar integridade temporal. O caminho desta
entrega é análise offline, regressão e proposta de instrumentação read-only.

A PR #2 foi consultada antes de qualquer alteração: aberta, DRAFT, sem merge,
HEAD `b687d18587f7382eb7f4fdf77f254f371f6144a4`, branch
`engineering/2026-10-preflight-gates`. Não havia commits posteriores nem
comentários publicados. Os cinco checkouts Arocs preexistentes encontrados neste
workspace estavam limpos; criou-se outro worktree a partir do HEAD confirmado.
Isso não prova ausência de modificações em uma sessão remota inacessível.

O diretório `/home/marcus/nav2-normal-deadline.jZa13YIm/trial-straight-4422fae0/`
**não está acessível neste workspace**. Os números abaixo foram fornecidos pelo
operador, não extraídos ou confirmados por leitura dos arquivos do `ipt-sim-01`.
Não houve acesso SSH, Docker operacional, ROS/Gazebo, movimento, autorização,
reutilização de Run ID ou sobrescrita de evidências. R1, provas de contenção e
corredor na imagem anterior são aprovações informadas pelo operador; não foram
revalidados nesta entrega.

## A — Evidência e sequência reconstruível

Identidade informada:

- Imagem: `sha256:e00005d06d746bbc9ca0c3b355cf3877fbe1edc6a7d4a175abcbd8790051b359`.
- Run ID consumido: `4422fae0d51647a99db1d330fc44b576`.
- 32 comandos recebidos, 17 publicados, 11 saídas efetivas não nulas.
- 13 episódios de dessincronização e 13 recuperações antes da atuação.
- `motion_committed=true`; encerramento por `SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW`.
- Contenção informada: `Running=false`, `Pid=0`, credenciais X11 revogadas.
- Nenhuma validação dinâmica concluída.

| Evento informado | CLOCK_MONOTONIC (s) | Tempo simulado / valor | Interpretação permitida |
| --- | ---: | --- | --- |
| Primeira saída efetiva | 27521.560517339 | 0,0273306 m/s | Evento do caminho de comando; não prova a velocidade realizada. |
| Último callback `/clock` no snapshot | 27522.087154093 | 22,617738 s | Último valor processado localmente, não instante de publicação DDS. |
| Última saída efetiva | 27522.148661527 | 0,0769923 m/s | Último alvo não nulo informado; não confirmação de aplicação física. |
| Último callback `/odom` no snapshot | 27522.169120482 | stamp 22,731060 s | Observação simulada com timestamp do produtor. |
| Último callback `/joint_states` | 27522.169151042 | stamp 22,731060 s | Pode ter sido processado após o primeiro latch de falha. |
| Registro de falha informado | 27522.169166742 | `SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW` | Não há prova de que seja o instante exato do primeiro latch. |

Valores calculados exclusivamente a partir desses números:

- Primeira atuação → registro de falha: **0,608649403 s**.
- Última atuação → registro de falha: **0,020505215 s**.
- Callback `/clock` → callback `/odom`: **0,081966389 s**.
- Callback `/odom` → callback `/joint_states`: **0,000030560 s**.
- Callback `/odom` → registro de falha: **0,000046260 s**.
- `clock − odom = clock − joints = −0,113322 s`, excedendo a janela futura
  de 0,100 s em **0,013322 s**.

O guard aceita, no teste de idade simulada, `−0,100 ≤ clock − stamp < 0,500 s`,
além de todos os testes independentes de recebimento/progresso monotônico,
lease, identidade, movimento e watchdog. Os 100 ms são **tempo simulado**;
o orçamento de reconciliação anterior ao movimento é separadamente 100 ms de
**tempo monotônico**. Não são limites intercambiáveis.

O deslocamento informado de **0,000666 m** e pico observado de **0,002618 m/s**
não comprovam deslocamento controlado, seguimento de rampa ou frenagem. Podem
descrever uma resposta mínima da planta; sua origem exige os registros brutos.
`motion_committed` é um latch conservador de intenção efetiva do adaptador,
ativado antes da publicação, não uma medição de deslocamento do caminhão.

### Caminho causal demonstrado no código base

1. A fonte (`commissioning_source.py`, `SourceTimeline.tick` e `execute`) usa seu
   próprio último `/clock` para a rampa e um heartbeat recente ARMED; publica
   `Twist` sem header, com QoS reliable/volatile/depth 1. A referência
   `TwistStamped` usa o último clock da **fonte**, não uma transação com o adaptador.
2. O callback de comando do adaptador verifica lease lida antes do relógio
   monotônico, GID, `poll`, saúde e conversão. `Guard.command` ativa
   `motion_committed` antes de devolver permissão para publicar uma saída não nula.
3. `/clock`, `/odom` e `/joint_states` atualizam três objetos `Timed`
   independentes. As assinaturas do adaptador usam SensorDataQoS, depth 10.
4. `observe_odom`, `observe_joints` e `observe_clock` chamam
   `capture_clock_mismatch`. Com `motion_committed=true`, o primeiro callback
   que encontre uma inconsistência futura elegível provoca FAULT imediatamente.
   O snapshot informado é compatível com esse caminho. O `poll` também rejeita
   inconsistências e verifica as proteções independentes.
5. `fault` preserva a primeira razão e zera `last`. Novos comandos retornam
   false. O laço externo registra estado/snapshot após `spin_some`, publica
   zero como melhor esforço e encerra; supervisor e host fazem a contenção
   independente. Zero publicado isoladamente nunca é prova de parada.

Os métodos `observe_*` ainda podem atualizar dados quando o estado já é FAULT.
Logo, o snapshot terminal não é uma cópia congelada da amostra ofensora. É
possível que `/odom` tenha disparado a falha e `/joint_states` tenha atualizado
o snapshot 30,56 µs depois. Isso é uma hipótese compatível, **não uma observação
confirmada**. Outras amostras do mesmo lote não aparecem no resumo fornecido.

### Três domínios de tempo distintos

| Campo / origem | Significado | Não permite concluir |
| --- | --- | --- |
| `/clock.clock`, `header.stamp` dos sensores | Tempo simulado representado pelo produtor | Tempo de chegada ou duração de processamento |
| `Timed.received` do adaptador | Instante monotônico amostrado no processamento do callback; odom/juntas já fizeram validações antes dessa amostragem | Chegada ao DDS ou entrada exata do callback |
| `source_timestamp_raw` em COMMAND | Metadado RMW/DDS do comando, sem verificação de domínio no wrapper | Timestamp simulado, idade do sensor ou latência por subtração de CLOCK_MONOTONIC |
| Fonte: `monotonic_s` | Relógio local amostrado antes de publicar o comando | Confirmação de publicação/aplicação no plugin |
| Observer: `received_at` | Processamento em outro processo/assinante | Ordem dos callbacks do adaptador |

O observer limita a gravação de `/clock` bruto a uma amostra por 50 ms
(`Telemetry.observe_clock`). Seus arquivos não constituem uma captura completa
do clock do adaptador. `telemetry_synchronized.jsonl` é um produto de casamento
posterior com histórico; não é evidência de que o adaptador tinha aquele
conjunto disponível antes de publicar. Nem a razão 0,113322/0,081966389 nem
diferenças entre metadados DDS e monotonic medem diretamente o fator de tempo
real ou a latência DDS.

### Hipóteses confrontadas

| Hipótese | Evidência / teste | Resultado e limite |
| --- | --- | --- |
| A falha atual é a mesma de pré-movimento | Latch `motion_committed`, 11 alvos efetivos informados; regressões pré/pós-latch | **Refutada como equivalência de estado.** A antiga correção só reconcilia antes de qualquer saída não nula; não autoriza recuperação agora. |
| Snapshots independentes dependem da ordem dos callbacks | Replays do core C++ em permutações; sequência sensor futuro antes/depois do clock | **Demonstrável offline.** Mesmo conjunto final pode passar ou provocar latch conforme os estados intermediários. Não identifica a ordem real completa. |
| Um clock correto publicado com menor frequência contribui | Modelo: sensores 30 Hz; upstream Gazebo ROS 3.7.0: `/clock` nominal 10 Hz, throttling por `realTime`, conteúdo `simTime` | **Plausível.** Não há readback do `publish_rate` nem identidade dos binários da imagem acessíveis. |
| Timestamp do produtor inconsistente | Dois sensores têm o mesmo stamp futuro; upstream usa tempo do mundo | **Não provada nem excluída.** Igualdade de stamps não garante consistência com cada publicação de clock. |
| DDS atrasou/perdeu `/clock` | Assinaturas best effort e snapshots defasados | **Não identificável** sem metadados e rastreio de publicação/recepção; callback tardio não prova transporte tardio. |
| Executor/CPU/I/O atrasou o processamento | Free `rclcpp::spin_some` cria executor a cada chamada; grafo, evidência e sleep de 10 ms no laço | **Mecanismo plausível no código**, duração não medida. Sem trace, não há parcela causal atribuível. |
| A tolerância de 100 ms é insuficiente e deve subir | Delta excede limite; causas a montante ainda indistintas | **Não é correção admissível.** Limite preservado; investigar cadência/observação antes. |
| Basta escolher amostras antigas ou esperar catch-up após atuação | Testes de mismatch seguido de clock coerente no mesmo lote | **Rejeitada como correção nesta evidência.** Apaga a descontinuidade observada ou adia a contenção. |
| Milímetros validaram o protocolo | 0,666 mm e 0,002618 m/s informados | **Refutada.** Não houve conclusão dinâmica ou validação de rampa/platô/parada. |

Detalhes verificáveis de produtores, QoS e fontes primárias estão em
[dynamic_temporal_upstream.md](dynamic_temporal_upstream.md). A correspondência
entre código upstream e os binários da imagem é uma pendência explícita.

## B — Por que não alterar o executor ou a aceitação agora

A função livre `rclcpp::spin_some(node)` da versão Iron consultada instancia
um SingleThreadedExecutor, adiciona o nó, processa trabalho pronto e remove o
nó. Repetir isso gera trabalho administrativo evitável. Um executor persistente
é uma hipótese de melhoria a medir, não uma prova de correção temporal:

- Não cria uma transação entre os três tópicos nem garante ordem global DDS.
- Não garante que `/clock` mais recente exista ou esteja disponível.
- A função não interrompe automaticamente o lote porque o nosso guard entrou
  em FAULT; `spin_some` desconhece esse estado de aplicação.
- Grafos, evidência síncrona, agendamento do sistema e o sleep existente também
  podem contribuir. Nenhum orçamento de pior caso foi medido.
- MultiThreadedExecutor exigiria sincronização da máquina de estados, da
  conversão e da publicação; introduzi-lo aqui criaria uma nova obrigação de prova.

É possível desenhar uma observação coerente com associação explícita por stamp,
proveniência e idade monotônica, mantendo a avaliação de **cada** amostra recém
recebida e dos limites independentes. Mas esperar uma associação completa não
pode prolongar um comando anterior nem permitir outro alvo não nulo quando a
integridade ficou indeterminada. Drenar filas, usar `max(clock, sensor_stamp)`,
descartar uma amostra ofensora ou elevar tolerância não fornece essa propriedade.

O desenho atual fica intacto: após o primeiro alvo efetivo, inconsistência
conhecida continua FAULT terminal e contenção. Antes dele, a reconciliação
existente continua limitada a 100 ms monotônicos, reinicia a qualificação de
repouso e não renova os prazos absolutos nem os watchdogs.

### Instrumentação read-only proposta, ainda não implementada nem executada

Primeiro ler os logs existentes listados no runbook. Se insuficientes, preparar
uma mudança separada e revisável, habilitada exclusivamente em `mode=prepare`,
com zero publishers de comando/atuação e sem fonte dinâmica:

| Local exato no código base | Registro necessário |
| --- | --- |
| `adapter.cpp`, entrada e saída das três lambdas de sensores | Sequência global e por tópico, tipo, stamp original sec/nanosec, início/fim monotônico, GID e metadados RMW brutos disponíveis |
| `Guard::fault`, primeira transição para FAULT | Razão, callback/seq causador, tripla de stamps/receipts, estado e `motion_committed` congelados; eventos seguintes separados |
| Laço em torno de `rclcpp::spin_some(node)` | Sequência do ciclo, início/fim do spin, número/ordem dos callbacks, início/fim da consulta de grafo, poll, heartbeat e gravação |
| Identificação da sessão/imagem | Versões de Gazebo/gazebo_ros/rclcpp/RMW, hashes dos binários, QoS oferecido/solicitado e readback de `publish_rate` |
| Produtores / middleware, somente se ainda necessário | Correlação por GID, sequência e stamp; publicação e recepção em domínios identificados para separar produção, DDS e executor |

Usar buffer pré-alocado e limitado; registrar estouro/perda/efeito da coleta,
sem I/O síncrona nem alocação ilimitada dentro dos callbacks. Nenhum timestamp
observado pelo guard pode ser substituído. A instrumentação não pode alimentar
decisões de saúde. Exportação não pode atrasar contenção; perder trace é
preferível a segurar a planta. Sessão com trace incompleto não prova causalidade.
Não mudar executor, QoS e taxa ao mesmo tempo: medir baseline e variar um fator
depois de revisão. Um assinante passivo separado ajuda comparar fluxos, mas não
substitui o trace do executor que toma a decisão.

## C/D — Regressão e validação offline

A suíte original em `b687d18` passou: **801 testes**, zero falhas, erros ou skips.
A suíte final passou com **850 testes**, incluindo **49 testes novos**, sem
falhas, erros ou skips: 23 de regressão temporal/evidência terminal e 26 do
analisador. Três grupos percorrem 24 ordens de callbacks/comando cada, totalizando
72 permutações. No cenário futuro de 120 ms, 16 de 24 ordens geram FAULT após
commit de movimento, embora terminem com stamps iguais; antes do commit,
essas mesmas ordens exigem reconciliação/requalificação, sem aceitar movimento.
Isso caracteriza a política atual; não reproduz a cronologia real do host.

As novas regressões compilam o `guard.hpp` real sem ROS e exercitam ordem de
callbacks, snapshots coerentes/incoerentes, clock atrasado, latch pós-movimento,
requalificação pré-movimento, perda/congelamento de tópicos, timestamps inválidos,
lease, watchdog e limites independentes. Os testes existentes de supervisor,
contenção, finalização e identidade permanecem obrigatórios.

O analisador [analyze_commissioning_temporal.py](../../tools/auto_tuning/analyze_commissioning_temporal.py)
lê somente arquivos arquivados, registra proveniência e limitações, e escreve
um novo resultado fora da pasta de evidência. Não importa ROS, não inicia
processos, não fornece autorização e nunca emite validação dinâmica positiva.
Fixtures e replays são **sintéticos**; não são logs do terceiro ensaio.

O log final, comando reproduzível, contagens, hashes e lista completa de arquivos
alterados constam de
[dynamic_temporal_offline_summary.json](evidence/dynamic_temporal_offline_summary.json)
e [dynamic_temporal_unit_tests.log](evidence/dynamic_temporal_unit_tests.log).
O registro da execução base está em
[dynamic_temporal_baseline_tests.log](evidence/dynamic_temporal_baseline_tests.log).
Não houve compilação do wrapper ROS Iron ou ensaio de latência na imagem nesta
entrega: ele não foi modificado. Compilação e testes do core não provam timing
de DDS, do sistema operacional, da planta ou contenção em tempo real no host.

### Proteções independentes

O diff desta entrega adiciona documentação, ferramenta de análise de arquivos e
testes. Nenhum arquivo operacional preexistente muda. Em particular, permanecem
byte a byte idênticos ao HEAD base: `guard.hpp`, `adapter.cpp`,
`commissioning_source.py`, `commissioning_session.py`, `commissioning.py`,
`commissioning_supervision.py`, observer, validadores de R1, configuração Nav2,
Dockerfile, geometria e planta. O resumo registra hashes para verificar isso.

Assim, não há alteração de tolerância, watchdog, lease, GID, deslocamento,
contenção, autorização de uso único, comportamento de publicação ou recuperação
pós-movimento. A falha de disponibilidade também **continua possível**: esta
entrega não pretende fazer uma quarta tentativa passar sem conhecer a causa.

## E — Próxima validação e riscos residuais

O [runbook](dynamic_temporal_runbook.md) lista os arquivos exatos a fornecer,
comandos de análise sem ROS e etapas condicionais para uma futura imagem,
build/probe e requalificação. Probe e preparação **iniciam ROS/Gazebo**, mesmo
sem comandos de movimento, e não estão autorizados por esta entrega. Nenhuma
autorização operacional é criada. Não há comando de quarta tentativa.

Riscos pendentes: origem exata do desalinhamento; identidade de pacote/binário;
cadência real de `/clock`; perdas/filas DDS; carga de CPU/I/O; atraso do executor;
primeiro callback ofensivo; distorção causada pela própria instrumentação;
ausência de orçamento temporal de pior caso; comportamento dinâmico ainda não
validado. O resultado científico permanece **primeiro deslocamento retilíneo
reproduzível e medido pendente**; Gates 0/1, Nav2 e auto-tuning não avançam.
