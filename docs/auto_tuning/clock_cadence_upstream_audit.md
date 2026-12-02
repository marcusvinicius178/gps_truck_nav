# Auditoria da cadência de `/clock` e da identidade do runtime

Esta análise usa os arquivos fornecidos da terceira tentativa
`4422fae0d51647a99db1d330fc44b576` e a revisão local
`d57844febbcc0456e257f44a1e347a00e4722e2f`. A tentativa foi executada sobre
`b687d18587f7382eb7f4fdf77f254f371f6144a4`; os dois SHAs não representam o
mesmo runtime. Nenhum processo ROS/Gazebo ou container foi iniciado nesta
auditoria. Os arquivos originais foram apenas lidos.

O resultado é mais específico que a investigação anterior: o inventário
fornecido identifica `gazebo_ros` **3.7.0-3**, e o source oficial dessa release
usa **tempo real do Gazebo para limitar a publicação de `/clock`**. Existe
uma correção upstream que troca essa base para tempo simulado. Isso identifica
um mecanismo relevante e uma diferença comprovada entre fontes; ainda não
isola a contribuição exata desse mecanismo nos atrasos da terceira tentativa.

## Correção upstream e relação com o incidente

| Fonte primária consultada | Identidade | Achado verificável |
|---|---|---|
| [Fonte upstream 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/76c9842370b6f2b483ff190cd5bf40d02c8ee57d/gazebo_ros/src/gazebo_ros_init.cpp) | Tag `3.7.0` → commit `76c9842370b6f2b483ff190cd5bf40d02c8ee57d` | Linhas 135 e 173–177: padrão `publish_rate=10`, lido em `Load`. Linhas 271–279: throttler usa `_info.realTime`; mensagem usa `_info.simTime`. |
| [Release oficial para Iron 3.7.0-3](https://github.com/ros2-gbp/gazebo_ros_pkgs-release/blob/7ad5bf651809327f20fe3d7a7a9daf38f802faba/src/gazebo_ros_init.cpp) | Tag `release/iron/gazebo_ros/3.7.0-3` → commit `7ad5bf651809327f20fe3d7a7a9daf38f802faba` | Mesmos pontos: linha 273 ainda usa `realTime`; a correção não está nesse source de release. |
| [Issue #1324](https://github.com/ros-simulation/gazebo_ros_pkgs/issues/1324) | Relato aberto em 2021-10-28 | Descreve `/clock` sem publicação durante avanço manual da simulação pausada, embora o tempo simulado avance. É um incidente diferente da execução contínua do Arocs. |
| [PR #1325](https://github.com/ros-simulation/gazebo_ros_pkgs/pull/1325) e [commit da correção](https://github.com/ros-simulation/gazebo_ros_pkgs/commit/87c8dd8ca74bbb9a79c1ce2d5966fb706210324e) | Merge `87c8dd8ca74bbb9a79c1ce2d5966fb706210324e`, 2023-10-05 | Altera uma linha: entrada do throttler de `realTime` para `simTime`. Não altera o valor publicado, a taxa padrão, o QoS, os sensores ou a física. Blob resultante de `gazebo_ros_init.cpp`: `ba9386d4c3914d77d96ecf7e0e66c6ed97d4ba29`. |
| [Fonte 3.8.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/a1954425c3e0045e8591b6516f31edd77c96e7c8/gazebo_ros/src/gazebo_ros_init.cpp) e [changelog](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/a1954425c3e0045e8591b6516f31edd77c96e7c8/gazebo_ros/CHANGELOG.rst) | Tag `3.8.0` → commit `a1954425c3e0045e8591b6516f31edd77c96e7c8`; changelog de 2024-07-02 | Fonte contém `simTime`. Changelog, linhas 5–9, registra a mudança e a relaciona às issues #1325/#1324. |

O source da release que corresponde à versão empacotada fortalece a hipótese
do throttling por tempo real. A versão do pacote, por si só, não comprova o
conteúdo do `.so` efetivamente mapeado pelo processo, nem exclui modificação
local ou substituição por outra biblioteca no caminho de carga.

A issue #1324 não demonstra que o Arocs reproduziu o mesmo cenário. O que
se transfere tecnicamente é a distinção entre as bases de tempo: limitar a
10 publicações por segundo real não limita automaticamente a diferença entre
dois stamps a 100 ms simulados. Entrega DDS e executor acrescentam outras
fontes de defasagem entre o stamp publicado e o último valor processado.

Mesmo a mudança para `simTime`, sozinha, mantém uma cadência padrão de
10 Hz junto à janela de segurança de 100 ms. A discretização também importa:
com passos constantes de `0.003333 s`, o primeiro múltiplo que alcança
`0.1 s` é `31 × 0.003333 = 0.103323 s`. Esse cálculo descreve o limiar do
throttler no modelo, não uma medição nova do host e tampouco uma garantia
sobre a ordem dos callbacks. Uma mudança de base ou frequência exige medir
o intervalo efetivo e a margem restante para transporte/processamento.

O parâmetro é lido uma vez em `Load`, quando se constrói `Throttler`.
Não foi identificado callback que reconstrua o throttler ao alterar
`publish_rate`. Assim, eventual configuração deve ser aplicada na inicialização
e confirmada no comportamento observado; um `set` posterior não demonstra
mudança da cadência.

## O que os arquivos fornecidos comprovam

Os caminhos abaixo são relativos à raiz do pacote de evidências recebido.

| Evidência | Resultado da leitura/verificação | Limitação |
|---|---|---|
| `build/source_manifest.json`, `build/status.json`, `trial/manifest.json` | Os três objetos `source` são iguais: commit `b687d18587f7382eb7f4fdf77f254f371f6144a4`, tree `6539bcabdc2eb5c35c1999689abbe2233ec7cd16`. | Manifesto de inputs não é um mapa das bibliotecas carregadas. |
| `build/image_id.txt`, `build/status.json`, `build/image_inspect.json`, `trial/manifest.json` | Mesma imagem `sha256:e00005d06d746bbc9ca0c3b355cf3877fbe1edc6a7d4a175abcbd8790051b359`. O status de build é `IMAGE_VALIDATED`. | A imagem não foi executada ou reinspecionada nesta auditoria; foram comparados os registros fornecidos. |
| `build/installed-packages.tsv` | `gazebo=11.10.2+dfsg-1`; `ros-iron-gazebo-ros=3.7.0-3jammy.20241114.231041`; `ros-iron-gazebo-plugins=3.7.0-3jammy.20241114.235922`; `ros-iron-rclcpp=21.0.8-1jammy.20241114.221434`. | A instalação registrada não prova identidade byte a byte do plugin carregado. |
| Mesmo inventário | `ros-iron-rmw=7.1.0-2jammy.20241109.023405`; `ros-iron-rmw-fastrtps-cpp=7.1.4-1jammy.20241114.210518`; `ros-iron-fastrtps=2.10.6-1jammy.20241114.203422`; `ros-iron-rmw-implementation=2.12.1-1jammy.20241114.211127`. | Fast DDS/Fast RTPS instalado não é readback da implementação RMW selecionada pelo processo. |
| `build/status.json`, checks `package_gazebo_ros`, `package_gazebo_plugins`, `gazebo_ackermann_library_present` | Prefixo `/opt/ros/iron`; Ackermann encontrado em `/opt/ros/iron/lib/libgazebo_ros_ackermann_drive.so`. | Não há hash do init/joints/Ackermann carregados no `gzserver` desta tentativa. |
| Mesmo arquivo, checks `*_linked_libraries` | `ldd` resolve `librclcpp.so`, `librmw.so` e `librmw_implementation.so` em `/opt/ros/iron/lib`. | O último é o despachante de RMW; o resultado não identifica o backend selecionado dinamicamente durante a sessão. |
| `build/image_inspect.json`, `Config.Env` | `ROS_DISTRO=iron`, `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=71`; não inclui `RMW_IMPLEMENTATION`. | Ambiente padrão da imagem não substitui o ambiente efetivo dos processos. |
| Hashes em `build/source_manifest.json` | Dockerfile, launch de simulação, session, modelo candidato e mundo candidato conferem com os bytes de `git show b687d18:<arquivo>`. | Sem hash do launch instalado/mapeado, continua sendo prova dos inputs de build. |
| `trial/session_commands.jsonl` | Bringup seleciona `candidate20kmh`, `actuation_routing:=isolated` e `/evidence/observation_world.world`. Não há argumento de `publish_rate`. | Não registra o argv final do filho `gzserver` nem parâmetros efetivos do seu node. |
| `trial/observation_world.world`, `trial/presentation_manifest.json` | Removendo somente a adição GUI registrada, o mundo coincide byte a byte com o candidato versionado: `real_time_update_rate=300`, `max_step_size=0.003333`. | Não fornece um readback de física enquanto o processo estava ativo. |
| `trial/presentation_manifest.json` e `trial/manifest.json` | Modelo base SHA-256 `90be9aab8a892d2cc3256d8c74fd81ac8b61c351375e854426ef11feb87e49b0`; apresentação `683a3ccd1ff8c500b3119fc2b0af25d9f4aa2b2c786ccfe1e12cb71e8fde165e`, com mudanças declaradas somente em visualização de três lidars. | O modelo de apresentação completo não está entre os arquivos recebidos; a igualdade de todos os seus bytes não foi refeita. |
| `trial/bringup.log:49,211,238–247` | Gazebo 11.10.2; carregamento de `/evidence/observation_world.world`; Ackermann anuncia `/odom` e assina `/actuation/steering_command`; plugin joints enumera as seis juntas esperadas. | Mensagens de log confirmam inicialização funcional, mas não hash de código, QoS ou cadência. |

O launch correspondente aos inputs verificados inicia
`gzserver ... -s libgazebo_ros_init.so` sem override de `publish_rate`
(`truck_simulation_launch.py:43–45`). O modelo correspondente configura
odom e joints em 30 Hz simulados (`model.sdf:853,881`). O default de
10 Hz de `/clock` é, portanto, uma inferência sustentada pelo código e pelo
argv disponível, mas **não um valor efetivo lido da sessão**.

O warning em `bringup.log:291` sobre fila de
`/gazebo/default/pose/local/info` pertence ao transporte interno do Gazebo.
Ele não prova perda DDS de `/clock`, `/odom` ou `/joint_states`. Os warnings
sobre tags `cmd_vel_topic`/`odom_topic` sem atributo `type` (linhas 231–235)
são reais; os logs seguintes confirmam os tópicos efetivamente anunciados.
Nenhum desses warnings, isoladamente, identifica a causa temporal.

## Identidade dos arquivos centrais lidos

| Arquivo recebido | SHA-256 |
|---|---|
| `build/installed-packages.tsv` | `a56608773294f53d58acd7e5e3e892e7ef556ca171b79b345be7cb6acd26fc10` |
| `build/source_manifest.json` | `e6f6e9dded80d0976e8420c46827f11eea91e31a4874ecb52bdc5bed26db81f7` |
| `build/status.json` | `e01b9f26caa53554579628fd4737d46bc9264ec5ff3ece86204b1764f1543e88` |
| `build/image_inspect.json` | `14adfa45b3cdfcf69be3e75f9a18c316fd73eefe81ab00cfffc8195201bd57f1` |
| `trial/session_commands.jsonl` | `ad9db188e79e9dd5d3421e64d02d8cbb1652ff69006685a5bec6c0c93a68278c` |
| `trial/bringup.log` | `f29fdc3743ed7d5d7f5c17781d8e7f69f0649344b9c7f34c5df8658674e1e8f7` |
| `trial/observation_world.world` | `cca4d6c8c12aa25590ebe1d52507cb0b4ea469066269e21a6ebf2d0e221943f4` |

## Medições que continuam necessárias

| Medição exata | Finalidade e restrição |
|---|---|
| Caminho resolvido, SHA-256, build ID ELF e pacote proprietário de `libgazebo_ros_init.so`, `libgazebo_ros_joint_state_publisher.so`, `libgazebo_ros_ackermann_drive.so`, `libgazebo_ros_node.so`, `librclcpp.so` e backend RMW | Confirmar os artefatos da imagem preservada sem iniciar a planta. Associar depois, em preparação read-only autorizada, esses arquivos aos caminhos de `/proc/<gzserver_pid>/maps`. O processo antigo encerrado já não permite recuperar seu mapa vivo. |
| Leitura de `publish_rate` no node efetivamente proprietário do publisher `/clock`, com nome/namespace, GID e identidade da imagem | Confirmar a configuração de inicialização; não alterar parâmetros para coletar evidência. Na implementação consultada, apenas o readback após um `set` não garante reconfiguração do throttler. |
| Argv final do `gzserver`, caminho/hash de arquivos de parâmetros e allowlist do ambiente efetivo | Excluir overrides e caminhos de plugin diferentes; não exportar credenciais ou ambiente irrestrito. |
| Identificador retornado pela implementação RMW no produtor e observadores; bibliotecas correspondentes mapeadas | Distinguir backend usado de pacotes instalados; registrar configurações DDS relevantes e seus hashes. |
| Endpoints e QoS efetivos de `/clock`, `/odom`, `/joint_states` | Confirmar publisher único esperado, GIDs, reliability, durability, history/depth; não deduzir apenas dos defaults. |
| Sequência completa de callbacks do adaptador, entrada/saída monotônica, stamp original, sequência local, fase do executor e snapshot antes/depois da decisão | Distinguir callbacks já processados daqueles ainda pendentes; não usar relógio extrapolado, retimestamp ou amostras antigas para liberar atuação. |
| `rmw_message_info` bruto de cada sensor/clock, com validação dos domínios dos timestamps; tracing de publicação/take quando necessário | Separar publicação, transporte e processamento. Campos zero ou de domínio desconhecido permanecem desconhecidos; não subtrair arbitrariamente de `CLOCK_MONOTONIC`. |
| Pares de tempo simulado/tempo real e cadência no produtor, correlacionados ao consumidor | Discriminar throttling por tempo real de backlog/perda/atraso do executor. Intervalos de callbacks de dois tópicos diferentes não são uma estimativa válida do RTF. |

A coleta futura requer uma sessão exclusivamente read-only, sem fonte de
comandos nem publisher de atuação, preservando os gates. As evidências
recebidas não autorizam ampliar a janela de 100 ms, adiar a falha após
`motion_committed=true`, executar retries ou dispensar contenção. A correção
upstream é um candidato tecnicamente delimitado; sua adoção exige build
identificado, testes e requalificação, sem afirmar que ela elimina sozinha
todos os mecanismos de dessincronização.
