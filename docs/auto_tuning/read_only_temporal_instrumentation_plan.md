# Especificação de instrumentação temporal read-only

> Contrato original publicado em `094b6b4`. A implementação posterior, sua
> validação offline e os limites restantes estão em
> [Instrumentação temporal: implementação](temporal_trace_implementation.md).
> A ativação operacional continua pendente; este contrato não autoriza ROS/Gazebo.

## Estado e separação das mudanças

Na entrega original, este documento especificava uma instrumentação futura.
Nenhum ponto de captura, buffer, writer, opção de ativação ou trace interno do
adaptador havia sido implementado naquela entrega. A análise então disponível
era offline, limitada aos arquivos arquivados da terceira tentativa. O restante
deste documento preserva os requisitos originais; o relatório de implementação
acima registra o que foi entregue posteriormente e os limites de validação.

A única mudança operacional selecionada nesta entrega é independente: a fonte
publica a referência `TwistStamped` uma vez por avanço do stamp genuíno de
`/clock`, preservando a publicação periódica de `Twist`. Esse ajuste corrige a
duplicação comprovada de referências; não corrige a falha temporal do adaptador.
Não alterar taxa de `/clock`, QoS, executor ou guard junto com esse ajuste.

A instrumentação abaixo exige outro commit revisado, testes offline e autorização
read-only específica antes de qualquer execução. Não executar ROS/Gazebo, criar
autorização operacional nem realizar uma quarta tentativa como parte deste plano.
Preservar a tentativa `4422fae0d51647a99db1d330fc44b576`, sua autorização consumida,
os arquivos originais e a imagem usada. Qualquer coleta futura terá identidade e
diretório novos.

## Perguntas que a coleta deve responder

1. Qual callback ou chamada de supervisão observou primeiro a transição do guard
   para FAULT, e quais snapshots estavam presentes imediatamente após essa chamada?
2. Quando cada amostra foi publicada, entregue ao middleware e processada, nos
   domínios em que essas medições estiverem efetivamente disponíveis?
3. Quanto tempo o adaptador gastou em callbacks, spin, grafo, lease e evidências?
4. O avanço simulado de um sensor em relação ao último clock já existia antes
   de sua entrega, ou foi introduzido pela disponibilidade/processamento local?

Um assinante passivo separado só observa seu próprio recebimento. Não identifica
ordem interna, lote de `spin_some` ou primeiro latch do adaptador. O observer atual
já oferece uma comparação entre processos, com `/clock` bruto limitado a uma
gravação por 50 ms. A coleta interna proposta não pode ser substituída por chamar
esse stream externo de trace do adaptador.

## Restrições de integração

- Ativação explícita e padrão desligado, somente em `mode=prepare`. A combinação
  com `mode=execute` deve ser rejeitada antes da criação de qualquer publisher de
  comando/atuação. Não adicionar um modo implícito de execução.
- Zero publishers de comando ou atuação e nenhuma fonte dinâmica. As subscriptions
  existentes continuam detectando comandos inesperados; não eliminar essa proteção.
- `guard.hpp`, condições de `poll`/`health`/`command`, tolerâncias, dwell, leases,
  watchdogs, GIDs, contenção e prazos permanecem inalterados. O trace não fornece
  nenhum valor usado em decisões. Não mudar a ordem das chamadas do guard.
- Guardar o stamp recebido, sem extrapolação, arredondamento compensatório,
  substituição por `max(clock, sensor)` ou reaproveitamento de amostra antiga.
- Nenhum retry, espera por clock, drain adicional do executor ou publicação
  baseado em trace. A política pós-movimento continua terminal, embora esta
  coleta seja restrita à preparação sem movimento.
- Captura com armazenamento pré-alocado e trabalho limitado por registro; não
  serializar JSON, alocar de forma ilimitada ou realizar I/O de arquivo dentro
  dos callbacks. Medir a perturbação introduzida; instrumentação não é custo zero.

## Locais de captura e significado da primeira falha

Integração proposta em `tools/auto_tuning/commissioning_adapter/adapter.cpp`,
referenciada pelos blocos existentes, sem depender de numeração de linhas futura:

| Bloco existente | Captura proposta | Limite da interpretação |
| --- | --- | --- |
| Três lambdas de `/clock`, `/odom` e `/joint_states` | Entrada, chamada ao guard, saída, metadados da mensagem e snapshot resultante | O instante atualmente chamado `received` é amostrado durante processamento, não chegada DDS |
| Callback de `/commissioning/cmd_vel` | Entrada/saída e transição resultante, inclusive comando inesperado em prepare | Não adicionar publisher nem gerar comandos para testar em coleta nominal |
| Callbacks de quarentena | Identificar origem de uma transição terminal | Preservar detecção de comando inesperado |
| Avaliação e observação de grafo | Intervalo das consultas, assessment existente e resultado da chamada ao guard | Não fazer segunda consulta para tentar obter resultado mais conveniente |
| `guard->poll(...)` no laço | Intervalo da chamada e snapshot resultante | Não atrasar poll para esperar completar um conjunto de sensores |
| Laço em torno de `rclcpp::spin_some(node)` | Início/fim e número de callbacks | Limites do lote local, não transação DDS |
| Lease, heartbeat e escrita de evidência existentes | Intervalos de custo, sem alterar payload ou frequência | Custos observados no processo, sem atribuição automática ao SO ou disco |
| Caminhos de exceção/finalização | Registro terminal quando possível, após preservar as ações de segurança existentes | Ausência do registro em interrupção abrupta é perda explícita, nunca sucesso |

Um escopo de captura no wrapper deve cobrir retornos antecipados de validação.
Após cada chamada que possa modificar o guard, a primeira transição observada
para FAULT congela um registro dedicado, antes de permitir o próximo callback.
Esse registro é imutável; eventos subsequentes são separados.

**Com `Guard::fault` intacto, o nome correto é primeira falha observada no
wrapper.** O trace pode delimitar o latch entre o início e o fim da chamada que
produziu a transição. Não pode apresentar o fim do callback como instante exato
do latch, nem alegar que o snapshot é uma cópia obtida de dentro de
`Guard::fault`. O snapshot congelado é o estado imediatamente após a chamada
ao guard. A captura de um instante interno exato exigiria outra mudança
explicitamente revisada e não faz parte deste desenho.

Preparações podem registrar reconciliações pré-movimento sem FAULT. Portanto,
registrar também a primeira observação de `clock_sync_pending` de cada episódio,
com identificador de episódio, sem alterar suas condições ou recuperações. A
ausência de FAULT na preparação não prova que o caminho pós-movimento funcionará.

## Esquema proposto, versão 1

O formato persistido deve manter inteiros de nanosegundos para tempos originais
e metadados, evitando perda de precisão em valores epoch. A representação de
transporte pode ser binária fixa; JSONL pode ser produzido offline depois da
contenção. Qualquer conversão deve preservar os bytes/hash do trace original.

### Cabeçalho da coleta

| Campo | Tipo / domínio | Regra |
| --- | --- | --- |
| `schema_version` | inteiro | `1` |
| `run_id`, `source_commit`, `image_id` | strings | Identidade nova da coleta, commit e digest reais |
| `mode`, `trace_enabled` | string, bool | `prepare`, `true`; incompatível com execute |
| `process_id`, `host_boot_id`, `clock_id` | inteiro, strings | Identificar processo/boot e `CLOCK_MONOTONIC`; não comparar boots distintos |
| `package_versions`, `binary_hashes` | mapas | Gazebo, plugins, rclcpp e RMW; inventário instalado não basta para afirmar seleção do RMW |
| `rmw_implementation` | string ou null | Seleção efetiva, com origem da observação; null quando desconhecida |
| `requested_qos`, `offered_qos` | objetos por endpoint | Valores efetivamente lidos, GID e instante da leitura; ausência explícita |
| `clock_publish_rate_readback` | valor ou null, mais proveniência | Diferenciar default no código, configuração e valor efetivo |
| `capacity_records`, `record_size_bytes`, `max_bytes` | inteiros | Orçamento fixado antes da coleta; falhar na preparação se não alocável |
| `capture_started_monotonic_ns` | inteiro | Origem monotônica do processo |
| `command_publishers_created` | inteiro | Obrigatoriamente zero, verificado também pelo supervisor |

### Registro de evento de tamanho limitado

| Campo | Tipo / domínio | Regra |
| --- | --- | --- |
| `seq`, `cycle_seq`, `callback_seq` | inteiros | Sequência global estritamente crescente, lote local e callback; null para eventos sem callback |
| `kind`, `origin`, `topic` | enums/identificadores limitados | Callback, guard call, spin, graph, lease, evidence ou terminal; sem texto ilimitado |
| `phase` | enum | Entrada, saída ou transição |
| `monotonic_ns` | inteiro | Instante da captura |
| `call_begin_monotonic_ns`, `call_end_monotonic_ns` | inteiros ou null | Limites reais da chamada; fim >= início |
| `guard_observation_monotonic_ns` | inteiro ou null | Instante efetivamente usado pela chamada existente; nunca substituí-lo por entrada do callback |
| `stamp_sec`, `stamp_nanosec`, `stamp_valid` | inteiros, bool | Copiar componentes originais inclusive quando inválidos; a validação do guard continua própria |
| `publisher_gid` | bytes fixos ou null | Identidade da mensagem; registrar não equivale a conceder autoridade |
| `rmw_source_timestamp_ns`, `rmw_received_timestamp_ns` | inteiros ou null | Metadados brutos, somente quando suportados; zero/desconhecido não vira medição válida |
| `rmw_publication_sequence`, `rmw_reception_sequence` | inteiros ou null | Somente quando expostos pela versão/RMW; não inventar campos ausentes |
| `rmw_metadata_support`, `rmw_clock_domain` | enums | Suporte e domínio verificados ou desconhecidos; preservar ressalvas |
| `clock`, `odom`, `joints` | três snapshots fixos | Stamp, receipt, progresso e contador de geração de cada tópico; presença/validade explícitas |
| `state_before`, `state_after`, `motion_committed` | enums, bool | Copiar estado, sem utilizá-lo para novas decisões |
| `fault_reason`, `reason_truncated` | texto limitado, bool | Código/razão preservado até limite conhecido; truncamento sempre sinalizado |
| `clock_sync_pending`, `clock_sync_episode` | bool, inteiro | Identificar reconciliações sem confundi-las com falha pós-movimento |
| `record_committed`, `record_integrity` | marcador/checksum definido | Detectar escrita parcial; checksum detecta corrupção, não autentica origem |

Campos indisponíveis devem ser null acompanhados de indicação de suporte,
nunca estimados. Metadados de mensagem são diferentes de `header.stamp` e de
`/clock.clock`; não converter um domínio no outro sem prova.

### Registro dedicado da primeira falha observada e fechamento

`first_fault_observed` contém `seq`, `origin`, `callback_seq`, `cycle_seq`,
`call_begin_monotonic_ns`, `call_end_monotonic_ns`,
`fault_observed_monotonic_ns`, `fault_reason`, os três snapshots após a chamada
e `motion_committed`. Seu campo `observation_scope` deve declarar
`FIRST_WRAPPER_OBSERVATION_AFTER_GUARD_CALL_NOT_EXACT_INTERNAL_LATCH`.

O fechamento contém `records_attempted`, `records_committed`, `records_dropped`,
`overflow_detected`, `first_retained_seq`, `last_retained_seq`,
`writer_error`, `clean_close` e hashes. Campos sem fechamento não são
presumidos zero. Um manifest do supervisor pode declarar encerramento abrupto,
mas não fabricar contagens que o processo não conseguiu persistir.

## Persistência limitada e interrupção abrupta

O backend ainda não foi escolhido. A escolha é uma pendência técnica explícita,
não um detalhe a resolver durante a primeira execução. Não acrescentar exportação
síncrona ao caminho de contenção para tentar garantir um arquivo completo.

| Opção | Benefício | Limite que impede aprovação automática |
| --- | --- | --- |
| Buffer RAM e exportação no fim | Captura simples e limitada, sem disco nos callbacks | SIGKILL pode perder o trace inteiro; shutdown normal também não é garantido |
| Buffer pré-alocado com writer assíncrono | Pode preservar prefixo antes de uma falha | Exige protocolo de concorrência, perda/overflow e encerramento sem join/flush bloqueante |
| Região compartilhada ou arquivo mapeado | Possibilita leitura por outro processo após morte do adaptador | Necessita consistência de registros, controle de páginas/recursos, identidade e prova de que page faults ou writeback não pioram os limites |
| Escrita JSON síncrona em cada callback | Implementação curta | Rejeitada: acrescenta serialização, alocação e I/O ao caminho medido |

Candidato preferencial para prototipagem: produtor único não bloqueante,
armazenamento fixo e consumer assíncrono. O produtor não espera disco, espaço
livre ou consumer; a saturação incrementa um contador e torna a coleta
incompleta. Não sobrescrever silenciosamente o trecho que contém a primeira
falha. Reservar capacidade específica para esse registro e seus marcadores,
mas não prometer que a reserva em RAM sobreviverá à morte do processo.

Writer bloqueado, disco cheio, falha de exportação ou estouro não podem bloquear
o guard, renovar lease ou prolongar a planta. Não inserir `join` sem limite ou
flush obrigatório na finalização do adaptador/supervisor. A resposta exata à
falha diagnóstica deve ser revisada antes da integração; nenhum caso pode ser
declarado coleta completa. Preservar sempre a autoridade da contenção existente.

Após SIGKILL, qualquer prefixo recuperado deve ter integridade e sequência
checadas. `clean_close` ausente implica encerramento não demonstrado. Se não
for possível saber quantos registros se perderam, registrar perda desconhecida,
não `records_dropped=0`. Ausência de evento ofensivo em trace incompleto não
refuta que a falha tenha ocorrido. A extração não pode modificar o original.

## Como distinguir produtor, DDS e executor

| Medição | Conclusão possível | Evidência adicional necessária |
| --- | --- | --- |
| Stamps e intervalos de callback internos | Cadência processada e snapshots vistos pelo adaptador | Não identifica quando a mensagem foi publicada ou chegou ao middleware |
| Mesmo stamp observado em outro assinante | Desalinhamento também presente em outro processo | Não prova publicação simultânea, chegada DDS ou ordem interna do adaptador |
| Entrada/saída de spin e callbacks | Custo local e intervalos sem processamento | Não atribui toda lacuna ao executor: SO e disponibilidade de dados também influem |
| Trace de publicação do produtor, correlacionado por GID/seq/stamp | Cadência efetiva da produção e valores enviados | Correspondência com binário/plugin executado e domínio de relógio documentado |
| Trace RMW/DDS de recepção/take correlacionado | Separação de transporte/fila e processamento local, quando suportada | Semântica exata do backend e relógios; campo chamado received não basta |

Tempos simulados medem avanço do mundo. `CLOCK_MONOTONIC` mede intervalos no
host/boot. Timestamps RMW podem usar outro domínio. Não subtrair números apenas
porque todos foram expressos em nanossegundos. Se uma comparação entre domínios
for necessária, obter mapeamento observado e incerteza; mudanças de relógio
invalidam um offset fixo. Não inferir latência DDS de diferenças entre callbacks
de tópicos distintos nem RTF instantâneo de uma única diferença de snapshots.

Primeiro obter baseline da instrumentação sem mudar taxa, QoS ou executor.
Depois, se os dados justificarem, propor uma alteração por imagem/ensaio e
requalificar. A instrumentação deve reconhecer limites não identificáveis;
nenhuma coleta nominal isolada demonstra determinismo de pior caso.

## Critérios de aceitação antes de qualquer ativação

1. Testes offline cobrem sequência/gaps, overflow, saturação do consumer, motivo
   truncado, stamp inválido, primeira falha imutável, retornos antecipados e
   eventos posteriores ao FAULT. Captura não altera retorno, estado ou campos
   usados pelo guard em replays idênticos com trace ligado/desligado.
2. Testes de terminação cobrem writer indisponível, erro de disco, arquivo parcial,
   encerramento normal e morte abrupta do produtor/consumer usando processos
   sintéticos sem ROS. Não ocorrer deadlock, bloqueio de finalização ou alegação
   de trace completo sem os marcadores necessários.
3. Revisão confirma tamanho máximo de memória/arquivo e custo limitado por
   captura. Alocação e criação exclusiva de arquivos ocorrem na preparação,
   sem seguir symlinks nem reutilizar diretórios. Trace desabilitado conserva o
   comportamento operacional anterior; execute+trace é rejeitado.
4. Build/probe da imagem nova e inspeção de dependências confirmam compilação
   real do wrapper e suporte dos metadados. Esses procedimentos operacionais
   dependem de autorização read-only; testes do core sozinhos não os substituem.
5. Em preparação autorizada: medir overhead, distribuição de duração de spin,
   callbacks e heartbeat, perdas e backlog. Definir antecipadamente um orçamento
   conservador em relação aos prazos existentes; não inventar uma margem depois
   de observar o resultado. Se o orçamento não puder ser sustentado, não usar a
   coleta para aprovar mudança de runtime.
6. Repetir as provas read-only normal, falha do adaptador e falha do supervisor
   na mesma imagem, conforme runbook existente. Conter antes de exportar; comprovar
   container parado e X11 revogado. Nos drills de morte, aceitar perda diagnóstica
   explicitada; jamais atrasar contenção para preservar trace.
7. Nenhum gate é promovido automaticamente. Read-only não valida comportamento
   dinâmico ou frenagem. Ao fim, entregar traces/proveniência/limitações para
   selecionar a próxima mudança. Uma quarta tentativa continua dependendo de
   revisão e autorização operacional nova, fora deste plano.

## Decisão da entrega original `094b6b4` — histórico

Publicar a auditoria offline e este contrato de instrumentação, com ativação
adiada. Publicar separadamente a correção comprovável da referência temporal.
Não declarar rastreamento interno implementado ou atribuição definitiva da
falha a produtor, DDS ou executor. M0 e Gates 0/1 continuam não validados.
