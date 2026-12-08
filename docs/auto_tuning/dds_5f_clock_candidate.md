# DDS-5F — cadência candidata de /clock

Estado experimental, validado apenas offline. O HEAD inicial da PR #2 foi
`0233723e7b07bf10ccd34d0cff3243d90fdc46e2`. Nenhum build no host,
ensaio, comando de atuação ou merge está autorizado por esta entrega.

## Hipótese e evidência histórica

As duas preparações informadas usaram a mesma imagem histórica e o mesmo
modelo. Houve 3 e 128 episódios, respectivamente, todos recuperados, sem
falha terminal ou atuação. A segunda reconstrução foi COMPLETE, sem perdas
do trace. Os episódios se distribuíram pela sessão.

| Medida informada na segunda captura | Valor |
|---|---|
| Cadência de /clock em tempo simulado | cerca de 9,91 Hz |
| Intervalos simulados de /clock, p95 e p99 | 119,988 e 127,954 ms |
| /odom e /joint_states em tempo simulado | cerca de 27,275 Hz, passos de 36,663 ms |
| Maior avanço inicial de /odom | 133,320 ms |
| Maior duração de recuperação | 30,939 ms |

Aumentar a frequência solicitada pode reduzir o avanço dos sensores sobre o
último clock processado. A janela continua em 100 ms. O período nominal
passa de 100 para 20 ms na base de tempo **real** do Gazebo. Passos de física,
fator de tempo real, transporte e ordem dos callbacks podem alterar o
intervalo observado em tempo simulado. A dessincronização permanece em aberto.

## Caminho verificado no código

1. A preparação seleciona `candidate20kmh` em `commissioning_session.py`.
   O launch `gps_waypoint_follower.launch.py` conserva a origem do perfil
   antes de `RewrittenYaml` substituir o caminho para os BTs. Ele inclui
   `truck_simulation_launch.py`, que chama diretamente o servidor com um
   único plugin de sistema explícito. O launch genérico de gazebo_ros não
   participa desse caminho.
2. Em Gazebo Classic 11.10.2, [Server::ParseArgs](https://github.com/gazebosim/gazebo-classic/blob/7299152b769720d840e0483b837e856cd36b8535/gazebo/Server.cc#L168-L233)
   copia o argv antes de aceitar opções desconhecidas. O mundo é o primeiro
   argumento posicional. A opção curta `-p` pertence a `--play`.
   [PreLoad](https://github.com/gazebosim/gazebo-classic/blob/7299152b769720d840e0483b837e856cd36b8535/gazebo/Server.cc#L510-L515)
   entrega a cópia a [setupServer](https://github.com/gazebosim/gazebo-classic/blob/7299152b769720d840e0483b837e856cd36b8535/gazebo/gazebo.cc#L61-L75)
   e [setup chama Load com argc e argv](https://github.com/gazebosim/gazebo-classic/blob/7299152b769720d840e0483b837e856cd36b8535/gazebo/gazebo_shared.cc#L56-L74).
3. Na tag Iron `release/iron/gazebo_ros/3.7.0-3`,
   [GazeboRosInit::Load](https://github.com/ros2-gbp/gazebo_ros_pkgs-release/blob/7ad5bf651809327f20fe3d7a7a9daf38f802faba/src/gazebo_ros_init.cpp#L134-L177)
   passa os argumentos a `rclcpp::init` se ROS ainda não estiver inicializado.
   O ramo alternativo emite aviso e reutiliza outro contexto. Esse aviso
   invalida a inferência de encaminhamento na sessão.
   [Node::Get](https://github.com/ros2-gbp/gazebo_ros_pkgs-release/blob/7ad5bf651809327f20fe3d7a7a9daf38f802faba/src/node.cpp#L147-L159)
   cria `gazebo` na raiz com os argumentos globais habilitados por padrão.
4. O [parser rcl do Iron](https://github.com/ros2/rcl/blob/cd6615b49fabc11f9de040471b1b09b4e94e972e/rcl/src/rcl/arguments.c#L332-L355)
   aceita `--param` e [o prefixo do nó](https://github.com/ros2/rcl/blob/cd6615b49fabc11f9de040471b1b09b4e94e972e/rcl/test/rcl/test_arguments.cpp#L1107-L1116).
   O [rclcpp 21.0.8](https://github.com/ros2/rclcpp/blob/33a3545821eae33a35c90e3012306577e75b7d43/rclcpp/src/rclcpp/node_interfaces/node_parameters.cpp#L112-L128)
   resolve os parâmetros globais pelo nome completo. A regra seleciona
   somente `/gazebo`. O literal decimal preserva o tipo double. O plugin
   declara `publish_rate` com padrão 10.0 e constrói o limitador uma vez.
   Alterar o parâmetro depois da inicialização não demonstra reconfiguração.
5. [PublishSimTime](https://github.com/ros2-gbp/gazebo_ros_pkgs-release/blob/7ad5bf651809327f20fe3d7a7a9daf38f802faba/src/gazebo_ros_init.cpp#L271-L279)
   continua consultando `realTime` e publicando `simTime`. A troca do
   limitador para `simTime` fica como hipótese separada, descrita na
   [auditoria anterior](clock_cadence_upstream_audit.md).

## Seleção e rastreabilidade

Somente o subcomando de preparação oferece a opção
`--gazebo-clock-rate-hz 50.0`. Ela é independente de `--temporal-trace`.
O perfil deve ser `candidate20kmh` com roteamento isolado. Sem a opção,
inclusive no próprio candidato, o argv histórico permanece intacto.
O campo numérico `gazebo_clock_rate_hz` no manifesto e no relatório indica
a solicitação. A linha de bringup em `session_commands.jsonl` registra
`gazebo_clock_rate_hz:=50.0`. A expansão esperada acrescenta quatro tokens
ao servidor, depois de `-s libgazebo_ros_init.so`.

```text
--ros-args --param gazebo:publish_rate:=50.0 --
```

O relatório experimental é recusado como prova para execução com o clock
padrão. Essa preparação não gera modelo de autorização. Os mecanismos de
contenção, lease, watchdogs, guard, sensores, atuação e limites permanecem
inalterados.

## Verificação offline

Com Python 3.13.5 e g++ 14.2.0, a suíte
`/usr/bin/python3 -m unittest discover -s tests -v` passou na base (1.080)
e na candidata (os mesmos 1.080 e 11 novos). O teste de costmap agora
localiza a reescrita pelo nome `params_file`, preservando suas asserções.
Os novos testes usam ações inertes e o supervisor com processos substituídos.

Em uma conferência adicional, a expansão usou
[launch Iron](https://github.com/ros2/launch/tree/89cd36f08b7ecc8984dc81a28561cd53f0b30b3e)
e [RewrittenYaml do Nav2 Iron](https://github.com/ros-navigation/navigation2/blob/022e7e18570d75a969b96ccd1c3d5c5c443b3f12/nav2_common/nav2_common/launch/rewritten_yaml.py)
com busca de pacotes e caminhos locais substituídos, Node e ParameterFile
inertes e execução bloqueada. A preparação da descrição do processo gerou
o argv histórico no controle e exatamente o sufixo acima na candidata.
Isso verifica a geração dos argumentos. A biblioteca efetivamente carregada,
o valor recebido e a cadência ainda dependem de medição.

## Condições para uma futura qualificação somente leitura

Qualquer build ou coleta depende de autorização separada. Preservar as
evidências históricas. Em uma eventual comparação, exigir os seguintes dados.

- Identificar revisão, imagem, probe, modelo, mundo, launch instalado e sessão.
  Comparar controle padrão e candidata na mesma imagem qualificada para a
  comparação, com duração, carga, observadores e trace equivalentes.
- Registrar argv real do filho, ausência do aviso de inicialização prévia,
  publisher único de /clock em /gazebo, GID, QoS, RMW e leitura do double
  na inicialização (10.0 no controle esperado, 50.0 na candidata). Confirmar
  PID e identidade da biblioteca mapeada por caminho, dispositivo, inode,
  SHA e build ID. O vínculo histórico permanece PARTIAL devido a mudanças
  em /proc/PID/maps. Uma nova lacuna deve continuar explícita.
- Exigir trace completo, zero perdas e reconstrução COMPLETE. Comparar
  cadência e intervalos p95, p99 e máximo em tempo simulado e monotônico,
  fator de tempo real, avanço de odometria e juntas, episódios por duração,
  recuperação, falhas e prontidão final. Relatar qualquer episódio residual.
  Uma sessão sem episódios limita a conclusão à janela observada.
- Exigir zero publishers de atuação criados pelo adaptador, zero comandos,
  nenhuma fonte de movimento, encerramento e contenção confirmados. Preservar
  todos os [critérios de qualificação](temporal_trace_readonly_runbook.md).
  Separar a comparação de cadência da comparação de custo do trace OFF/ON
  com taxa fixa. O histórico de RSS de **+48,480469 MiB permanece FAIL**
  frente ao limite de +32 MiB, independentemente da cadência.
