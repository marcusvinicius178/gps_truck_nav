# Instrumentação temporal read-only — implementação e limites

## Auditoria offline de 2 de dezembro de 2026

O commit auditado foi `72f28749c7c61ed5f7ff8818d76ce6530c3ffa78`. Ele acrescentou a captura prepare-only em 23 arquivos a partir de `094b6b4`. O histórico separa a correção dos stamps das referências, implementada em `2fb1e7c`, da auditoria que a documentou em `094b6b4`. Os resultados de custo, os 1.016 testes e a revisão descritos na entrega original abaixo referem-se ao código daquela entrega.

| Achado no código publicado | Correção e limite da evidência |
| --- | --- |
| O supervisor envia SIGKILL ao grupo da planta também no encerramento normal. Nesse caminho, o adaptador saudável nunca chegava ao pedido de fechamento do writer. | Nos prepares normais ON, o supervisor fornece um corte diagnóstico para dois segundos antes da finalização planejada. Entre ciclos completos, o adaptador registra `PLANNED_CAPTURE_END`, solicita o fechamento assíncrono e continua supervisionado. Aos 180 s de orçamento, o alvo do marcador é 173 s e a parada planejada continua aos 175 s. A análise verifica o instante **real** do marcador. A cauda até a contenção fica fora da cobertura do trace. O footer continua obrigatório na captura normal. |
| Uma falha de escrita ao estender o stream suprimia a tentativa de escrever a primeira FAULT no espaço já reservado. | O writer tenta gravar o slot uma vez mesmo após esse erro. Uma regressão reproduz o caso com o limite de tamanho de arquivo do kernel. A falha do stream permanece registrada. A persistência do slot ainda depende do sistema de arquivos e da sobrevivência do processo. |
| Um footer podia ser aceito apesar de uma FAULT visível omitida do slot. Fronteiras de callback incompatíveis podiam entrar nas estatísticas. | O decoder confere a transição e a cronologia da FAULT, cruza início/fim com tópico, sequência, ciclo e relógio e calcula p99/máximo sobre pares completos. Uma regressão do relógio simulado invalida a taxa agregada através do salto. |
| O roteiro gravava o SHA em um nome que o revisor R1 não lia. A seleção de PIDs e a fase de início das janelas não vinculavam as medidas a processos e janelas equivalentes. | O roteiro usa `checkout_commit.txt`. O sampler vincula os PIDs à sessão e mede no intervalo de 55–155 s. O revisor offline confere também a baseline, as quatro identidades e a contenção. Decodifica os três binários originais e preserva os resultados. Nos drills, uma cauda truncada continua sujeita a perda total desconhecida. |

A captura mantém o produtor único, cópias limitadas e I/O de trace no writer. A medição por replay exercita o mesmo guard com tempos e entradas iguais. A assinatura dos callbacks e os campos do RMW foram conferidos no código do Iron. O build da imagem, a disponibilidade de cada metadado e o custo com writer ativo dependem do host. A medição de microssegundos da entrega anterior é histórica. A fonte do `TwistStamped`, o core do guard, os watchdogs e o limite de coerência de 100 ms conservam o comportamento anterior.

No checkout original, a suíte completa reproduziu **1.016 testes aprovados**. No checkout revisado, **1.049 testes passaram**, com 33 regressões adicionais, zero falhas, erros ou testes ignorados. Comando em ambos os checkouts: `/usr/bin/python3 -m unittest discover -s tests -v`. O ambiente offline usou Python 3.13.5 e g++ 14.2.0. Os builds dos testes C++ usam o core real e interfaces ROS substitutas. O teste integrado OFF/ON usa capturas binárias e evidências R1 sintéticas.

A qualificação operacional usa os blocos e os critérios quantitativos do [runbook revisado](temporal_trace_readonly_runbook.md). Um resultado da triagem OFF/ON refere-se à imagem, à janela e ao par de execuções registrados. A atribuição de atraso a produtor, transporte ou executor requer identidade de amostra e domínios de tempo demonstrados. O operador decide separadamente sobre qualquer ensaio de deslocamento.

## Entrega original de 30 de novembro de 2026

Base consultada antes de alterar: `094b6b4e8ddf197a9e4035e94af28d44228901b0`.
HEAD remoto e checkout limpo concordavam; PR #2 aberta, DRAFT, sem merge.
Esta entrega implementa o [plano revisado](read_only_temporal_instrumentation_plan.md)
sem executar ROS/Gazebo, Docker operacional, fonte dinâmica ou autorização.

## Comportamento selecionado

`commissioning.py prepare --temporal-trace` habilita a captura. Sem a opção,
o manifest e os argumentos anteriores permanecem iguais. A seleção é validada
novamente na sessão; o adaptador também rejeita `execute` com tracing antes
de criar publishers de atuação ou subscriptions da aplicação. Source SHA,
imagem e Run ID novos da
preparação identificam o arquivo. Nenhum Run ID operacional é criado nesta
entrega; identidades dos testes são fixtures sintéticas.

A captura é apenas observação. `guard.hpp`, fonte `TwistStamped`, limites,
watchdogs, lease, GIDs, ordem das decisões, física, QoS e `spin_some(node)`
permanecem preservados. A atualização de referências do commit anterior não
foi modificada. Tracing não disponibiliza valores para decisões do guard.

| Arquivo | Responsabilidade |
| --- | --- |
| `tools/auto_tuning/commissioning_adapter/adapter.cpp` | Integração de callbacks, chamadas ao guard, spin, grafo, lease e evidências |
| `tools/auto_tuning/commissioning_adapter/temporal_trace_guard.hpp` | Escopos sem alocação, snapshots e primeira FAULT observada |
| `tools/auto_tuning/commissioning_adapter/temporal_trace.hpp` | Ring pré-alocado, registro reservado, writer destacado e formato binário limitado |
| `tools/auto_tuning/analyze_temporal_trace.py` | Decodificação e análise offline com integridade, perdas e domínios explícitos |
| `tools/auto_tuning/collect_temporal_runtime_identity.py` | Identificação read-only de arquivos instalados e bibliotecas mapeadas |
| `tools/auto_tuning/commissioning.py`, `commissioning_session.py` | Ativação explícita e rejeição de seleção incompatível |

## Captura e significado dos tempos

Cada callback registra entrada/saída, tópico, sequência global, sequência por
tópico e ciclo do executor. A entrada é amostrada no wrapper antes de copiar
os metadados; ela não é a chegada ao DDS nem o instante de `rmw_take`.
As consultas de grafo continuam ocorrendo uma vez por endpoint consultado,
na mesma ordem. O trace mede cada consulta e a avaliação existente, sem fazer
segunda consulta para obter um resultado mais conveniente.

Todas as chamadas que podem modificar o guard têm limites antes/depois:
observações, comando inesperado, validações com retorno antecipado, quarentena,
grafo, poll, encerramento de contexto e exceção. Após a chamada, o primeiro
estado FAULT observado é copiado para uma reserva imutável antes da próxima
mutação. Os callbacks posteriores continuam separados; não reescrevem essa
primeira observação. Episódios de `clock_sync_pending`, requalificação e
recuperações produzem eventos próprios e contadores.

| Campo/domínio | Interpretação |
| --- | --- |
| `stamp_sec`, `stamp_nanosec` | Componentes recebidos, preservados inclusive quando inválidos; não extrapolados |
| `monotonic_ns`, limites da chamada | `CLOCK_MONOTONIC` observado no processo do adaptador |
| `guard_observation_ns` | Conversão diagnóstica do mesmo double fornecido à chamada existente; não altera esse argumento |
| Snapshots dos três tópicos | Estado do guard imediatamente observado; tempos derivados dos doubles do guard, presença/validade explícitas |
| Geração de cada snapshot | Número de callbacks observados daquele tópico, inclusive mensagens rejeitadas; não número de atualizações aceitas |
| `rmw_source_ns`, `rmw_received_ns` | Metadados originais; domínio declarado desconhecido, não comparáveis automaticamente a monotônico |
| Sequências de publicação/recepção RMW | Valores originais; `UINT64_MAX` conserva o significado de suporte indisponível |
| GID e intra-process | Metadados recebidos; registrar identidade não concede autoridade |
| Primeira FAULT | Intervalo da chamada e estado após a chamada; não instante interno exato de `Guard::fault` |

Campos RMW foram conferidos na
[API primária `rmw` 7.1.0](https://github.com/ros2/rmw/blob/7.1.0/rmw/include/rmw/types.h).
O suporte estrutural ao campo é separado da presença de um valor utilizável.
Zero/desconhecido não vira uma medição válida. O backend efetivamente escolhido
no **adaptador** é lido por `rmw_get_implementation_identifier()` na inicialização
do trace; isso não identifica automaticamente o backend do produtor Gazebo.

Não houve mudança do ponto semântico em que o guard amostra seu tempo:
sensores continuam amostrados após as validações existentes, e lease/poll
continuam recebendo o instante posterior à leitura do lease. `Scope.time(x)`
retorna exatamente `x`. O custo do tracing pode fazer esse instante físico
ocorrer depois; equivalência lógica não equivale a equivalência temporal.

## Memória, arquivo e writer

O produtor é exclusivamente a thread atual do adaptador; o executor permanece
single-thread como antes. Um ring SPSC de **8192 registros** é alocado e tocado
antes das subscriptions. Neste build offline, `sizeof(Record)=488`: 3.997.696
bytes no ring, além de uma reserva de primeira FAULT, estado e recursos da
thread. Isso não é uma previsão exata do RSS no host.

Captura usa cópia de tamanho fixo e atomics lock-free verificados na
inicialização. Não usa mutex, espera pelo consumer, heap, formatação JSON ou
I/O de arquivo. Buffer cheio descarta o novo registro e incrementa perdas;
não sobrescreve silenciosamente dados anteriores. A primeira FAULT tem reserva
independente mesmo quando o ring está cheio.

O writer POSIX destacado possui apenas seu estado compartilhado e descriptors,
sem referências a Guard, Node, Evidence ou variáveis locais do adaptador. Ele
serializa e grava fora dos callbacks. Sua espera ociosa de 1 ms pertence apenas
ao consumer diagnóstico; não é retry de sincronização, espera por clock ou
extensão de prazo operacional. O produtor nunca o aguarda.

`adapter/temporal_trace.bin` é criado exclusivamente, com modo 0600 e owner do
diretório de evidência. A resolução recusa symlinks nos componentes do caminho.
O formato tem header de 512 bytes, reserva de FAULT de 768 bytes e registros de
768 bytes. A serialização usa offsets little-endian explícitos, CRC e marcador
final, sem depender de padding nativo. O teto de arquivo é **256 MiB**,
incluindo espaço para fechamento. Ao atingi-lo, a captura passa a registrar
perdas em vez de aumentar o arquivo indefinidamente.

`request_stop()` e destruição não executam join, flush ou espera pelo disco.
A ordem existente de zero de melhor esforço, heartbeat, shutdown e contenção
permanece. O I/O síncrono **já existente** do log/heartbeat continua medido;
o trace não acrescenta I/O síncrono aos callbacks para substituir esse caminho.

O footer só é escrito pelo consumer após drenar os dados visíveis e conferir
novamente a cabeça do ring após o pedido de parada. Mesmo uma saída nominal
do adaptador pode encerrar o processo antes do footer. Sem fechamento válido,
o prefixo permanece **incompleto**, com perdas totais desconhecidas. Não se
espera pelo writer para conseguir um relatório mais bonito.

Erro retornado por escrita, arquivo cheio e bloqueio do writer não exigem
ação do produtor. Sinais fatais, falta global de recursos e escalonamento do
SO podem afetar o processo inteiro; isolamento diagnóstico não é isolamento
de processo. O limite de tamanho de arquivo herdado é conferido antes de
iniciar o writer. Não se mascaram sinais globalmente. A contenção independente
continua obrigatória para morte/travamento do adaptador.

CRC verifica corrupção, não autenticidade. Gravação concluída significa retorno
de `pwrite`, sem promessa de durabilidade sob falta de energia. `CLEAN_CLOSE`
descreve fechamento do stream diagnóstico pelo footer; não certifica `fsync`
nem resultado de `close(2)`. Após SIGKILL,
o decoder só aceita o prefixo íntegro efetivamente disponível; não reconstrói
o evento perdido, não procura frames posteriores favoráveis e não assume
`records_dropped=0` quando falta fechamento.

## Equivalência e custo introduzido

O replay compara a mesma instância de código do guard sem alterar seu header.
Em cada passo, trace ligado/desligado recebe entradas e tempos idênticos; são
comparados estados, motivos, snapshots, resultados de comandos, contadores e
limites observáveis. A continuação do replay verifica também consequências
posteriores. Cobertura inclui as 72 permutações de callback/comando, coerência,
dessincronização pré/pós-movimento, timestamps inválidos, perda de tópico,
lease, GID, watchdogs, distância e steering. Casos pós-movimento são apenas
testes do core: a integração operacional recusa tracing em execute.

Buffer cheio e writer falho também são usados nesses replays. Testes de
alocação e fornecedor lazy confirmam que o trace desligado não constrói
metadados, não amostra clocks diagnósticos e não captura snapshots. Ligado,
o caminho de captura permanece sem alocações. Isso não elimina custos já
existentes em validação de mensagens ou no guard.

O [benchmark reproduzível](evidence/temporal_trace_cost.json) mede um par de
escopos callback/guard, equivalente a quatro capturas, com o backend real:
desligado, ring aceitando e ring cheio. O writer fica propositalmente pausado
durante a medição e é liberado somente depois. O relatório preserva hashes
do harness e dos headers, medianas, p99 e máximos.

Resultado desta execução offline, em microssegundos por amostra de quatro
capturas (1000 amostras por modo):

| Modo | Mediana (µs) | p99 (µs) | Máximo observado (µs) |
| --- | ---: | ---: | ---: |
| Desligado | 0,030 | 0,060 | 0,400 |
| Ring aceitando registros | 0,391 | 0,551 | 23,986 |
| Ring cheio, descartando registros | 0,321 | 0,621 | 263,210 |

Os máximos incluem preempção/perturbação desta execução. Não são limites
superiores garantidos; o caso cheio ser mais lento no máximo não identifica
uma espera interna do produtor.

Esses números medem o caminho produtor neste workspace. Não incluem CPU/I/O
do writer ativo, interferência de ROS/Gazebo, paginação ou WCET do `ipt-sim-01`.
Durações de scopes incluem a instrumentação de entrada e excluem a gravação
do registro de saída; spans aninhados não devem ser somados como custos
independentes. O runbook exige comparação OFF/ON na mesma imagem, critérios
definidos antes da coleta e provas de contenção preservadas.

Reprodução completa do benchmark produtor, a partir da raiz do checkout desta
entrega, sem ROS. O JSON vai para uma pasta nova; o trace é uma fixture
sintética temporária, removida pelo harness ao terminar:

```bash
(
  set -euo pipefail
  test -f tests/test_temporal_trace_guard.py
  trace_cost_root=$(mktemp -d "$HOME/nav2-trace-cost-offline.XXXXXXXX")
  python3 -I - "$PWD" "$trace_cost_root" <<'PY'
import hashlib, importlib.util, json, pathlib, subprocess, sys, tempfile
repo, output = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
test = repo / 'tests/test_temporal_trace_guard.py'
spec = importlib.util.spec_from_file_location('trace_cost_fixture', test)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
fixture = module.TemporalTraceGuardTests
fixture.setUpClass()
try:
    with tempfile.TemporaryDirectory(prefix='trace-cost-fixture-') as directory:
        result = subprocess.run([str(fixture.binary), 'benchmark_real', directory],
                                capture_output=True, text=True, check=True, timeout=20)
        report = {'scope': 'SYNTHETIC_PRODUCER_ONLY_NOT_HOST_WCET',
                  'measurement': json.loads(result.stdout),
                  'harness_cpp_sha256': hashlib.sha256(module.SOURCE.encode()).hexdigest(),
                  'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED'}
        with (output / 'producer_cost.json').open('x') as stream:
            json.dump(report, stream, indent=2)
            stream.write('\n')
finally:
    fixture.tearDownClass()
print(output / 'producer_cost.json')
PY
)
```

## Identidade do runtime e discriminação causal

O coletor separado lê arquivos e `/proc`, com orçamento de processos,
bibliotecas e bytes. Registra SHA-256, build ID ELF quando disponível,
informação de pacote e correspondência dispositivo/inode dos mapas com
descriptors abertos; confere identidade do processo antes/depois. Bibliotecas
instaladas em uma extração são diferentes de bibliotecas mapeadas num processo.
Arquivo removido, permissão, corrida ou limite de coleta ficam explícitos.
Nem pacote instalado nem mapa de memória provam qual função foi executada.

`publish_rate` e QoS oferecido/solicitado são coletados por operações read-only
em preparação futura, sem `param set`. O runbook identifica primeiro o
publisher real de `/clock`, evita presumir nome do node e separa consultas
adicionais da comparação de overhead. A seleção RMW do Gazebo permanece
desconhecida quando houver somente indício de ambiente ou bibliotecas candidatas.

| Evidência futura | O que permite separar | Limitação mantida |
| --- | --- | --- |
| Stamp original, sequência e callback interno | Dados recebidos versus ordem de processamento/decisão | Não mede publicação nem disponibilidade DDS |
| Ciclos de spin, grafo, lease e evidências | Intervalos/custos locais e adiamento observável de processamento | Não identifica sozinho tempo pronto no executor |
| Metadados RMW válidos e correlacionados | Publicação/recepção conforme semântica do backend, quando suportada | Domínio precisa de comprovação; zero/unsupported continuam desconhecidos |
| Binário mapeado + configuração de inicialização | Implementação e `publish_rate` realmente associados à coleta nova | Não recupera retroativamente o processo encerrado da terceira tentativa |
| Trace adicional de publicação/take do produtor/middleware | Discriminação restante de produção, transporte e fila | Ainda necessário se os metadados não fornecerem pontos/domínios suficientes |

A implementação reduz a lacuna do executor/guard e preserva metadados para
correlação; não promete que toda implementação DDS forneça dados suficientes
para uma decomposição única. Uma cadência observada num callback continua sendo
cadência processada. A mudança upstream de `realTime` para `simTime` e a taxa
de `/clock` permanecem intocadas.

## Validação e próxima etapa

O [resumo offline](evidence/temporal_trace_offline_summary.json) e o
[log completo](evidence/temporal_trace_unit_tests.log) registram testes, hashes
e revisão independente. **1016 testes PASS: os 890 existentes e 126 novos**, sem
falhas, erros ou skips.

| Regressões novas | Testes |
| --- | ---: |
| Backend, buffer, arquivo, writer e encerramento abrupto | 22 |
| Bridge, equivalência do guard e compatibilidade binária | 19 |
| Decoder, perdas, corrupção, ordem e domínios | 30 |
| Proveniência de bibliotecas/processos | 34 |
| Ativação prepare-only e defaults preservados | 15 |
| Wrapper real contra interfaces ROS locais tipadas | 6 |

Há compilação do wrapper real contra interfaces ROS
locais tipadas com warnings tratados como erro; isso não é um build/ABI de ROS
Iron real. O build/probe da imagem e a validação no host continuam pendentes.

O [runbook completo](temporal_trace_readonly_runbook.md) prevê uma única imagem
nova, baseline sem trace, preparação com trace, leitura de identidade/configuração
e drills de contenção na mesma imagem. As aprovações da imagem antiga não se
transferem. Dados incompletos ou overhead excessivo impedem qualificar o trace;
não autorizam ampliar prazos ou esconder perdas.

Nenhuma proteção independente foi relaxada. Não houve movimento, quarto ensaio
dinâmico, autorização operacional ou sobrescrita de evidências antigas.
Gates 0 e 1 permanecem `NOT_YET_VERIFIED`.
