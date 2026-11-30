# Origem temporal e QoS — fontes upstream consultadas

Inspeção somente de código em 2026-11-30, para a investigação da terceira
tentativa do Arocs. Base local: `b687d18587f7382eb7f4fdf77f254f371f6144a4`.
Nenhum ROS, Gazebo, publisher ou autorização operacional foi iniciado.

## Escopo probatório

As fontes abaixo foram lidas diretamente pelo conector GitHub, nas tags
`gazebo_ros_pkgs/3.7.0` e `rclcpp/21.0.8`, como referências upstream de
Gazebo ROS e ROS 2 Iron. **A equivalência entre essas fontes e a imagem
`sha256:e00005d06d746bbc9ca0c3b355cf3877fbe1edc6a7d4a175abcbd8790051b359`
não foi demonstrada nesta sessão**. Tags identificam a revisão consultada;
não substituem a identidade dos binários instalados nem um readback de
parâmetros e endpoints no runtime.

O Dockerfile instala pacotes APT sem fixar suas versões
(`docker/auto_tuning/Dockerfile:7–18`) e preserva o inventário em
`/ws/installed-packages.tsv` (linha 29). Um rebuild pode obter pacotes
diferentes. O build local copia esse inventário para o diretório de evidências
(`tools/auto_tuning/local_phase_a.py:334–335`). Não foi presumido acesso a
arquivos do `ipt-sim-01`.

## Produtores e taxas

| Tópico | Fonte upstream verificada | Semântica demonstrada no código consultado |
|---|---|---|
| `/clock` | [`gazebo_ros_init.cpp`, tag 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.7.0/gazebo_ros/src/gazebo_ros_init.cpp), linhas 135, 173–177, 186–187, 271–279 | O parâmetro `publish_rate` tem padrão 10 Hz. O callback conecta-se a `WorldUpdateBegin`. O throttler usa `_info.realTime`; a mensagem contém `_info.simTime`. A taxa de publicação é, portanto, controlada pelo tempo real do Gazebo, enquanto o valor publicado é tempo simulado. |
| `/odom` | [`gazebo_ros_ackermann_drive.cpp`, tag 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.7.0/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp), linhas 355–361, 430–431, 443–478, 643–646 | O intervalo de publicação deriva de `update_rate` e é comparado com a diferença de `_info.simTime`. `PublishOdometryMsg` recebe esse mesmo tempo e o copia para `header.stamp`. Não usa o último `/clock` recebido pelo adaptador. |
| `/joint_states` | [`gazebo_ros_joint_state_publisher.cpp`, tag 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.7.0/gazebo_plugins/src/gazebo_ros_joint_state_publisher.cpp), linhas 127–149, 152–178 | Outro callback de `WorldUpdateBegin` controla sua publicação por tempo simulado; `header.stamp` recebe `info.simTime`. O plugin é independente do produtor de odometria. |
| Throttler de `/clock` | [`utils.cpp`, tag 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.7.0/gazebo_ros/src/utils.cpp), linhas 63–84 | Libera a publicação quando decorreu pelo menos `1/publish_rate` no relógio recebido e atualiza sua referência para o instante corrente. Não garante uma publicação em cada passo de física. |

No modelo candidato versionado,
`config/auto_tuning/plant_candidate/models/arocs_truck_candidate/model.sdf`,
os dois produtores de sensores têm `update_rate=30` (linhas 853 e 881).
O launch de simulação inicia `gzserver` com `libgazebo_ros_init.so`, sem
override explícito de `publish_rate`
(`src/gps_truck_nav/truck_bringup/launch/truck_simulation_launch.py:43–45`).
A sessão seleciona esse bringup e o mundo candidato
(`tools/auto_tuning/commissioning_session.py:271–293`). A ausência do override
no código não comprova o valor efetivo da imagem executada.

Mesmo com timestamps corretos dos produtores, o último `/clock` processado
pode representar um passo anterior ao último sensor processado. A diferença
depende da cadência do produtor, da relação entre avanço simulado e real,
do transporte e do escalonamento dos callbacks. A origem comum em
`WorldUpdateBegin` não cria uma transação atômica entre três tópicos DDS.

## QoS

| Endpoint | Configuração no código consultado | Limite da conclusão |
|---|---|---|
| Publisher `/clock` | `rclcpp::ClockQoS()` em Gazebo 3.7.0, linha 165. Em rclcpp 21.0.8: keep-last, depth 1, best-effort, volatile. | O comentário próximo no Gazebo menciona transient-local, mas a implementação de `ClockQoS` desta versão usa o perfil sensor-data. O código da dependência prevalece sobre esse comentário. |
| Publisher `/odom` | `qos.get_publisher_qos("odom", rclcpp::QoS(1))`, Ackermann, linhas 377–378. Padrão reliable/volatile, depth 1. | `get_publisher_qos` permite overrides; é necessário conferir o endpoint efetivo. |
| Publisher `/joint_states` | `qos.get_publisher_qos("joint_states", rclcpp::QoS(1000))`, linhas 144–145. Padrão reliable/volatile, depth 1000. | Mesma ressalva sobre overrides. |
| Adaptador, três subscriptions | `rclcpp::SensorDataQoS().keep_last(10)`, `adapter.cpp:332–355`: best-effort/volatile, depth 10. | O depth é por subscription; não sincroniza os tópicos nem comprova ausência de backlog. |
| Fonte de comandos, subscription `/clock` | `qos_profile_sensor_data`, `commissioning_source.py:250–262`; padrão depth 5, best-effort/volatile. | É uma subscription em outro processo, com cronologia própria. |
| Observer, subscriptions | `qos_profile_sensor_data`, `commissioning_observer.py:378–387`; padrão depth 5, best-effort/volatile. | A chegada no observer não comprova a chegada no adaptador. |
| Comandos fonte → adaptador → plugin | Fonte e adaptador usam reliable/volatile, depth 1 (`commissioning_source.py:254–257`, `adapter.cpp:300–307`). | A publicação não prova consumo pelo plugin nem resposta física controlada. |

Definições verificadas:
[`rclcpp/qos.hpp`, tag 21.0.8](https://github.com/ros2/rclcpp/blob/21.0.8/rclcpp/include/rclcpp/qos.hpp),
linhas 122–123 e 352–390;
[`rclcpp/qos.cpp`, tag 21.0.8](https://github.com/ros2/rclcpp/blob/21.0.8/rclcpp/src/rclcpp/qos.cpp),
linhas 387–395. Não foi alterado QoS para tentar eliminar a falha.

## Executor e limites da reconstrução

[`executors.cpp`, tag 21.0.8](https://github.com/ros2/rclcpp/blob/21.0.8/rclcpp/src/rclcpp/executors.cpp),
linhas 18–29, mostra que o helper `rclcpp::spin_some(node)` cria um
`SingleThreadedExecutor` temporário em cada chamada.
[`executor.cpp`, mesma tag](https://github.com/ros2/rclcpp/blob/21.0.8/rclcpp/src/rclcpp/executor.cpp),
linhas 416–478, adiciona o node, coleta trabalho disponível, executa os
callbacks coletados e remove o node. `spin_some` usa `exhaustive=false`:
não é uma barreira de sincronização entre tópicos nem uma garantia de
esvaziar dados que chegam durante os callbacks. A
[`documentação de Iron`](https://github.com/ros2/ros2_documentation/blob/iron/source/Concepts/Intermediate/About-Executors.rst),
linhas 53–56 e 154–158, descreve dados mantidos no middleware e um wait-set
com indicação binária por fila; o executor não dispõe de uma ordem global
de produção entre tópicos.

No adaptador original, as subscriptions atualizam snapshots independentes
e comandos podem ser publicados dentro de outro callback do mesmo
`spin_some` (`adapter.cpp:307–371,386`). O instante chamado `received` é
amostrado com `steady_clock` durante o processamento local; não é uma
medida da chegada DDS. As callbacks de sensores não preservam
`rmw_message_info` nessa revisão. O `source_timestamp_raw` existente é
registrado somente para comandos e vem explicitamente acompanhado da
limitação `producer_timestamp_verified=false` (`adapter.cpp:284,319`).
Não se pode subtrair esse valor do monotônico e chamar o resultado de
latência sem verificar origem, unidade e domínio dos relógios.

Uma falha pode ser latched dentro de `observe_odom`, antes da execução de
um callback de joints já pronto. Esses callbacks não retornam cedo apenas
por `state==FAULT`; assim, snapshots posteriores podem conter valores
atualizados depois do primeiro latch. `Guard::command` recusa comandos em
FAULT (`guard.hpp:363`). O instante do evento terminal externo não é
necessariamente o instante exato do primeiro latch.

## Aritmética do snapshot informado pelo operador

| Quantidade | Resultado | Interpretação permitida |
|---|---:|---|
| `22.731060 − 22.617738` | 0,113322 s simulados | Excede a janela original de 100 ms. |
| Passos nominais correspondentes | 34 × 0,003333 s | Compatível com a discretização do mundo candidato; não identifica onde surgiu a defasagem. |
| Índices dos stamps no passo nominal | 6786 e 6820 | Compatibilidade aritmética, não prova de identidade do mundo carregado. |
| Callback odom − callback clock | 0,081966389 s monotônicos | Intervalo entre processamento dos dois callbacks; não mede DDS nem RTF. |
| Callback joints − callback odom | 0,000030560 s monotônicos | Callbacks processados próximos; não prova publicação ou entrega simultânea. |
| Registro de falha − callback joints | 0,000015700 s monotônicos | O latch pode ter ocorrido antes desse registro. |

O mundo candidato define `real_time_update_rate=300` e
`max_step_size=0.003333`, produto nominal 0,9999. Esse alvo não garante
que toda janela curta entre callbacks tenha RTF exatamente 1. O snapshot
isolado não permite atribuir os 113,322 ms ao throttling do produtor, DDS,
backlog, escalonamento do SO ou processamento do executor. Essas causas
permanecem hipóteses discrimináveis por instrumentação read-only.
