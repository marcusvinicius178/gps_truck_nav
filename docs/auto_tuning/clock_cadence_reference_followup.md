# Cadência de clock e referências — evidência completa da terceira tentativa

> Relatório da entrega `094b6b4`, preservado como histórico. A instrumentação
> proposta aqui foi implementada posteriormente em
> [Instrumentação temporal read-only](temporal_trace_implementation.md), sem
> alteração da correção das referências nem execução operacional.

Base verificada antes das alterações:
`d57844febbcc0456e257f44a1e347a00e4722e2f`, PR #2 aberta, DRAFT, sem merge.
O checkout estava limpo. Este relatório complementa a
[investigação anterior](dynamic_temporal_investigation.md), agora com o arquivo
fornecido pelo operador, sem presumir acesso ao `ipt-sim-01`.

## Resultado e única mudança operacional

Há **dois problemas distintos**:

1. A discrepância de clock é recorrente e aparece também no observer. A cadência
   e a assincronia entre fluxos são hipóteses prioritárias, mas os registros não
   separam publicação Gazebo, DDS e escalonamento. A regra de falha após movimento
   continua intacta; não foi alterado clock, executor, QoS ou limite temporal.
2. A fonte publicava referências repetidas quando nenhum novo tempo simulado
   havia sido observado. As nove repetições recebidas têm comando idêntico e
   são corretamente rejeitadas pelo observer. A única alteração operacional
   desta entrega é publicar a referência uma vez por stamp serializado novo,
   mantendo os `Twist` periódicos, lease, heartbeat e watchdogs existentes.

Instrumentação interna read-only é especificada em detalhe, mas **não foi
integrada ou ativada nesta entrega**. Sua persistência sob SIGKILL e seu efeito
no escalonamento exigem revisão própria; acrescentar I/O ao adaptador junto com
a correção da referência misturaria duas variáveis. O auditor de arquivos foi
implementado e executado; ele não é um trace de execução ROS.

## Proveniência e alcance da leitura

| Item recebido | SHA-256 |
| --- | --- |
| `terceira_tentativa_temporal.zip` — 413216 bytes, 33 arquivos | `fca9ff49999ec7047da5d9f5a7d5a5df197e98972cbc44b0e39fdb89e771da50` |
| `diagnostico_temporal_arocs_terceira_tentativa.md` — 9028 bytes | `2438432b058e0f26f5fc9e32193fccdc6f94c8009d0120cd9a84743dbf902a08` |

O ZIP inteiro foi lido, inventariado e analisado: logs brutos e sincronizados,
comandos, snapshots, manifests, processo de build, inventário de pacotes,
contenção, limpeza X11 e análise anterior. O relatório independente foi lido
integralmente e suas estatísticas principais foram recalculadas. Extração em
diretório novo, sem sobrescrever arquivos; caminhos absolutos, traversal e
symlinks no ZIP foram recusados. Os originais permanecem preservados.

As identidades de build/manifest/report concordam com:

- Run ID arquivado: `4422fae0d51647a99db1d330fc44b576` (consumido).
- Código operacional: `b687d18587f7382eb7f4fdf77f254f371f6144a4`.
- Imagem: `sha256:e00005d06d746bbc9ca0c3b355cf3877fbe1edc6a7d4a175abcbd8790051b359`.
- Planta: `90be9aab8a892d2cc3256d8c74fd81ac8b61c351375e854426ef11feb87e49b0`.

`source/source_summary.json` e `session_summary.json` estão ausentes no arquivo
recebido e no inventário original. Não foram reconstruídos. O relatório
derivado [third_trial_cadence_analysis.json](evidence/third_trial_cadence_analysis.json)
registra proveniência, fórmulas e limitações. O ZIP e os manifests completos
não foram copiados para o repositório público.

## 1. Cadência e comparação temporal recalculadas

A frequência média é `(N − 1)/(último − primeiro)`, com o domínio explicitado.
Não é a média dos inversos de intervalos nem uma medição de publicação DDS.

| Fluxo no observer | Registros | Frequência por segundo simulado | Intervalo simulado mediano |
| --- | ---: | ---: | ---: |
| `/clock` | 224 | 9,837772 Hz | 103,323 ms |
| `/odom` | 620 | 27,275455 Hz | 36,663 ms |
| `/joint_states` | 620 | 27,275455 Hz | 36,663 ms |
| Referências `TwistStamped` | 20 | 11 stamps distintos | 9 stamps repetidos |

O resumo do observer contabiliza **225 callbacks de clock**, dos quais 224 foram
arquivados pelo limitador de gravação de 50 ms monotônicos. Não se afirma que
houve somente 224 publicações. A frequência média dos callbacks arquivados de
clock em tempo monotônico é **9,754675 Hz**; os intervalos simulados vão de
53,328 a 183,315 ms. Intervalos entre recebimentos não isolam a cadência de
publicação no produtor.

Os sensores têm intervalos de stamp constantes de 36,663 ms no trecho recebido.
Isso é compatível com 11 passos de física de 3,333 ms: dez passos dão 33,330 ms,
ainda inferiores a `1/30 s`, e o plugin publica no próximo passo. Portanto,
`update_rate=30` não exige exatamente 30 amostras por segundo neste mundo.
A regularidade de stamps observada não demonstra entrega em tempo real.

Comparando cada odometria com o último clock **já registrado pelo mesmo
observer**, na ordem do JSONL, sem buscar amostras futuras ou antigas favoráveis:

- **25/618** pareamentos excedem 100 ms; maior avanço **156,651 ms**.
- **24/601** antes do primeiro alvo efetivo não nulo do adaptador.
- As duas primeiras odometrias não possuem clock anterior registrado e não
  entram no denominador.
- Esses são resultados sobre o fluxo arquivado. O clock não gravado e possíveis
  perdas anteriores à gravação impedem tratar esse número como contagem completa
  de violações no middleware ou no adaptador.

### Cronologia terminal comprovada pelos arquivos

| Evento | Monotônico (s) | Stamp simulado (s) |
| --- | ---: | ---: |
| Clock no observer | 27522.079202596 | 22,617738 |
| Clock no adaptador, snapshot | 27522.087154093 | 22,617738 |
| Último alvo não nulo no adaptador | 27522.148661527 | alvo 0,0769923 m/s |
| Odom no observer | 27522.165818076 | 22,731060 |
| Odom no adaptador, snapshot | 27522.169120482 | 22,731060 |
| Juntas no adaptador, snapshot | 27522.169151042 | 22,731060 |
| Evento CLOCK_SYNC/FAULT no adaptador | 27522.169166742 | diferença −0,113322 |
| Supervisor registra ADAPTER_FAULT | 27522.181478891 | não aplicável |
| Próximo clock registrado no observer | 27522.182350437 | 22,751058 |

O clock seguinte do observer é posterior ao evento de falha do adaptador em
13,183695 ms. Isso não prova quando foi publicado ou disponibilizado ao DDS.
O intervalo entre callbacks de processos diferentes não mede atraso de rede.
O primeiro latch do guard ainda não foi registrado diretamente: o snapshot
pode incluir callbacks posteriores dentro do mesmo `spin_some`.

A presença do mesmo avanço em outro assinante **enfraquece a hipótese de atraso
exclusivo do executor do adaptador**. Ainda permite atraso compartilhado do
produtor, do DDS, de CPU ou combinações. Não exclui contribuição adicional do
executor do adaptador, nem autoriza aumentar a janela ou esperar catch-up ativo.

O valor informado de aproximadamente 0,666 mm é reproduzível usando a última
pose **anterior** à primeira saída efetiva (callback 27521,532750734) como
baseline e a última pose antes da falha (27522,165818076): distância euclidiana
em `base` de 0,000665791 m. Usando somente as 17 poses recebidas após a primeira
saída, a baseline passa a 27521,563275157 e a distância é 0,000619806 m.
Não há uma pose amostrada exatamente no instante da atuação. O máximo de
`hypot(base.vx_mps, base.vy_mps)` nessas 17 poses é 0,002617797 m/s.
Nenhuma dessas medidas comprova deslocamento controlado ou sustentado.

## 2. Plugin 3.7.0 e mudança upstream 3.8.0

O inventário da imagem registra `ros-iron-gazebo-ros 3.7.0-3jammy.20241114.231041`.
A fonte oficial de release Iron `3.7.0-3` mantém o throttler de clock baseado
em `_info.realTime`, enquanto o conteúdo publicado é `_info.simTime`.
O padrão de `publish_rate` é 10 Hz. A ausência de override no launch versionado
é compatível com esse padrão; **não substitui readback do processo**.

O commit upstream `87c8dd8ca74bbb9a79c1ce2d5966fb706210324e` (PR #1325),
incluído em 3.8.0, troca a base do throttler para `_info.simTime`.
A issue #1324 relata stepping com simulação pausada. É uma correção real,
mas não uma demonstração de que esse seja o defeito causal deste ensaio.
Ela mantém o padrão de 10 Hz; com passo 3,333 ms, um período nominal de 100 ms
pode exigir 31 passos, ou 103,323 ms. Só trocar a versão não prova que todos
os snapshots assíncronos respeitarão a janela de 100 ms.

O plugin lê `publish_rate` ao carregar e constrói o throttler nesse momento.
Não se deve presumir que `ros2 param set` altere a cadência em execução.
Não foi feito upgrade, patch do plugin, override de taxa ou troca de executor.
Fontes imutáveis, hashes de configuração, ressalvas sobre RMW e medições
faltantes estão na [auditoria upstream](clock_cadence_upstream_audit.md).

O warning de fila em `bringup.log` refere-se ao tópico de transporte Gazebo
`/gazebo/default/pose/local/info`; não comprova perda do tópico ROS `/clock`.
Ter Fast RTPS instalado não comprova qual RMW estava selecionado.

| Hipótese examinada | Resultado dos testes de evidência | Limite para atribuir causa |
| --- | --- | --- |
| Produtor limitado a 10 Hz por `realTime` | Compatível com release instalado, ausência de override nos inputs e cadência arquivada | Faltam binário carregado e parâmetro efetivo; callback não mede publicação |
| Atraso exclusivo do executor do adaptador | Enfraquecida: outro assinante também observa o avanço terminal e múltiplos avanços anteriores | CPU/DDS compartilhados e contribuição adicional do executor continuam possíveis |
| Fila, perda ou atraso DDS | Não confirmada nem refutada pelos registros | Faltam correlação de publicação/recepção/take, RMW e QoS efetivos |
| Stamps inconsistentes produzidos pelos sensores | Não demonstrada; os stamps recebidos avançam regularmente em passos de 36,663 ms | Regularidade não prova correspondência com a física nem atomicidade com o clock |
| Referência repetida pela fonte periódica | Confirmada no código e em nove pares stamp/comando repetidos no observer | Correção independente; não resolve a janela do guard nem garante entrega DDS |

## 3. Referências — causa demonstrada e alteração mínima

A fonte mantém envio periódico de `Twist` em tempo monotônico. Seu alvo é
calculado a partir do último clock simulado recebido. Antes desta alteração,
todo envio com clock conhecido também publicava `TwistStamped` usando aquele
mesmo stamp, mesmo quando ele não havia avançado.

No ZIP há 32 registros da fonte, 13 pedidos não nulos e um primeiro registro
sem clock. A frequência média dos registros é 17,786618 Hz monotônicos;
50 ms é o intervalo mínimo planejado, não uma frequência de 20 Hz medida.
Os 31 restantes são compatíveis com as chamadas de referência no
código antigo, mas não são prova de entrega de 31 referências. O observer
arquivou 20 referências, compatíveis com os valores do trecho dos registros de
fonte 13–32; as nove duplicatas têm stamp e comando idênticos. Dezoito das vinte
referências encontram dois registros candidatos da fonte com os mesmos valores:
essa correspondência não identifica unicamente cada mensagem. Não se atribui a
ausência dos primeiros registros a descoberta DDS ou perda sem trace.
Aplicar a nova política offline aos 32 registros preserva os 32 comandos e
seleciona 17 referências entre os 31 stamps conhecidos. É uma análise
contrafactual dos arquivos, não uma execução da fonte no host.

`Telemetry.stamp_valid` exige crescimento estrito e corretamente contabiliza
`reference_nonadvancing_stamp=9` e `reference_invalid=9`. O resumo termina com
`TELEMETRY_INCOMPLETE`. Esse bloqueio é independente do FAULT de clock e
persistiria mesmo que a atuação não tivesse sido interrompida por ele.

A classe `StampedReferenceCadence`, em `commissioning_source.py`, aplica:

| Situação | Comando periódico | Referência |
| --- | --- | --- |
| Nenhum clock ainda e alvo zero | Mantém comportamento anterior | Não publica |
| Stamp serializado estritamente novo | Publica após validações existentes | Publica uma referência com aquele stamp e comando |
| Mesmo stamp e mesmo comando | Mantém publicação periódica | Não cria uma nova amostra temporal |
| Mesmo stamp e comando diferente | Falha antes do novo `Twist` | Não oculta o conflito nem fabrica outro stamp |
| Stamp inválido/regressivo | Falha | Não publica referência inválida |
| Exceção na publicação | Aborta pelo caminho de erro existente | Sem retry; confirmação de publicação local só após retorno de `publish` |

A comparação usa a identidade em nanossegundos realmente serializada pela
conversão já existente `round(sim * 1e9)`. Não há incremento artificial,
interpolação ou substituição de clock. O estado da cadência não é reiniciado
em requalificação ARMED/ARMING. Registros/heartbeats mantêm a contagem de comandos
e passam a incluir `reference_published` e `reference_count` para distinguir
envio periódico de nova amostra. Publicação local não prova entrega DDS.

O observer e a janela de casamento de **50 ms** permanecem intactos. Remover a
publicação redundante mantém o mesmo conjunto de referências válidas, pois o
observer já descartava as duplicatas. **Não aumenta a cobertura temporal.**
As lacunas de casamento continuam visíveis; não se declara `TELEMETRY_VERIFIED`
apenas porque `reference_invalid` deixa de crescer.

## 4. Proteções, testes e limites

Guard C++, adaptador ROS, supervisor/sessão, observer, leases, watchdogs, GIDs,
autorização de uso único, limites de viagem, janela de 100 ms, contenção, planta,
Nav2 e QoS não foram alterados. Apenas `commissioning_source.py` muda no caminho
operacional; os outros acréscimos são auditor offline, testes e documentação.

Os testes exercitam a função real de execução da fonte com substitutos locais
de ROS: comandos periódicos a 50 ms e clock a 10 Hz geram 40 comandos e 20
referências novas, sem duplicatas, além do zero final de melhor esforço.
Cobrem conflitos, regressões, stamps não finitos, colisão de arredondamento,
exceções de publicação sem retry, requalificação e preservação das lacunas de
casamento. A suíte completa anterior, incluindo contenção e 72 permutações de
callbacks do guard, continua obrigatória. Nenhum teste criou contexto ROS real.

Contagens finais, logs e hashes ficam em
[clock_reference_offline_summary.json](evidence/clock_reference_offline_summary.json).
O [runbook](clock_reference_requalification.md) define reprodução e sequência
de futuras medições, uma variável por etapa. Nenhum build/probe operacional,
preparação, movimento ou autorização foi executado nesta entrega.

Contenção e revogação X11 agora são confirmadas **nos arquivos recebidos**;
`fault_to_host_containment_wall_s` está nulo, portanto não se inventa uma latência
medida de contenção. O deslocamento de cerca de 0,666 mm não comprova atuação
controlada. Os riscos residuais são a causa temporal ainda não isolada, a
cobertura esparsa de referências, a identidade do binário carregado e o timing
não validado no host. O ensaio permanece FAILED; Gates 0/1 NOT_YET_VERIFIED.
