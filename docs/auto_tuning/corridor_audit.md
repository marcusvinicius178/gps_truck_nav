# Auditoria física do corredor — primeiro trecho retilíneo

**Resultado desta entrega: `CORRIDOR_UNVERIFIED`.** Não foi encontrado obstáculo
no terreno versionado selecionado. A classificação permanece pendente porque
`ground_plane` e `sun` são resolvidos dentro da imagem e não estão versionados
neste checkout; a pose assentada do caminhão também não foi consultada em um
Gazebo real aqui. O helper fornecido resolve essas pendências durante uma
preparação existente, exclusivamente sem movimento. Nenhuma alteração de spawn,
orientação, terreno, colisão, física ou Nav2 foi feita.

## Geometria comprovada nos arquivos

| Item | Resultado |
|---|---|
| Mundo | `config/auto_tuning/plant_candidate/worlds/ctvi_plant_candidate.world` |
| Includes, em ordem | `ground_plane`, `sun`, `ctvi`, `arocs_truck_candidate` |
| Spawn do modelo/base_footprint | x=8,416977 m; y=9,692661 m; z=0,38 m; roll=pitch=0; yaw=5,176624799 rad |
| Yaw equivalente | −1,106560508 rad; 296,598753° |
| Eixo longitudinal +X no mundo | (0,447739629; −0,894163981): avança para +X e −Y do Gazebo |
| rear_axle_nav no spawn | (6,848992820; 12,824023261) m; deslocamento local −3,502 m em X |
| base_link | translação +0,877 m em Z a partir de base_footprint, sem rotação |
| Footprint em rear_axle_nav | X=[−1,3005;8,3045], Y=[−1,739;1,739] m; 9,605×3,478 m |
| Modelo físico Arocs | 20 colisões: 19 cilindros e 1 caixa; nenhuma malha de colisão |
| AABB das colisões em coordenadas do modelo | X=[−4,038152;4,937500], Y=[−1,739000;1,739000], Z=[−0,001001;3,557522] m |

O yaw acima pertence ao **mundo Gazebo**. O `heading_deg=180` das coordenadas
esféricas não é uma rotação adicional a aplicar ao spawn. O frame `map` da
localização também não deve ser confundido com esse mundo. O plugin Ackermann
3.7.0 usa `model_->WorldPose()` em `UpdateOdometryWorld()` para o `/odom`, mas
essa odometria não é uma verdade terrestre independente. A consulta runtime
preparada lê diretamente a pose do modelo no Gazebo, incluindo Z/roll/pitch.

`ctvi/model.sdf` define apenas um plano visual com a imagem `ctvi_aerial.png`
e um plano de colisão em z=0, normal (0,0,1), tamanho declarado 700×700 m.
Árvores, vegetação, edificações e pavimento contidos nessa imagem **não criam
volumes de colisão nem relevo**. Não existe no mundo selecionado um objeto
separado correspondente às faixas cinzas da captura. É plausível que sejam
textura ou disputa de profundidade entre planos coplanares; a captura isolada
não identifica sua causa de renderização. A auditoria não modifica visuais.

`ctvi_completo/model.sdf` contém heightmap de colisão com escala vertical de
72 m, mas **não é incluído** neste mundo. Seus relevos não podem ser atribuídos
ao cenário atual. `ground_plane` precisa ser inspecionado no arquivo realmente
resolvido pela imagem, sem assumir seu conteúdo pelo nome.

No backend ODE, a colisão de um `<plane>` é infinita: `ODEPlaneShape` passa
normal e altitude a `dCreatePlane`, sem o tamanho XY. Portanto, 700×700 m não
representa uma borda física a partir da qual o caminhão cairia. O plano CTVI
comprovado não contém degraus, valas ou variação de altura. Se `ground_plane`
também resolver para o plano padrão em z=0, haverá dois suportes coplanares.
Isso não adiciona uma parede ao corredor, mas os contatos duplicados continuam
fazendo parte da planta; estabilidade, atrito e parada exigem o futuro ensaio.
Não se remove um dos planos para obter PASS.

## Envelope inspecionado

O trecho solicitado permanece aproximadamente **3,3 m**, a 0,3 m/s, com rampas
de 0,1 m/s² e patamar de 8 s. O limite terminal de 10 m não é uma meta.
A inspeção usa o footprint inteiro, seu varrimento retilíneo até 10 m e uma
margem adicional de 1 m em todo o contorno. Esse retângulo orientado tem
21,605×5,478 m; sua AABB no mundo é X=[3,369853;17,941498] e
Y=[−5,663724;16,107406] m. Para o nominal de 3,3 m, a AABB com a mesma margem
é X=[3,369853;14,941642] e Y=[0,327175;16,107406] m.

Também se registra um disco conservador centrado na posição inicial do eixo
traseiro, raio **19,484624 m**: 10 m + distância do canto mais afastado do
footprint ao eixo traseiro + 1 m. Assim, a inspeção não depende exclusivamente
de uma reta perfeita para abranger o limite de deslocamento. A margem é uma
reserva de inspeção, não um cálculo de frenagem ou garantia de contenção física.
A câmera tem colisão aproximadamente 0,135 m à frente do footprint nominal;
essa pequena extensão está dentro da reserva de inspeção, sem alterar o
footprint ou a geometria para ocultá-la.

## Verificação runtime preparada

`tools/auto_tuning/corridor_audit.py` funciona offline com `--repo` e dentro da
imagem com `--config`, `--share`, `--session-dir` e `--output`. Os comandos
completos constam em `first_dynamic_desktop_readiness.md`.

Durante `prepare --gui-mode desktop --fault-drill none`, o operador executa
somente o helper no container pertencente à preparação, após a verificação de
identidade pelo host. Ele resolve os modelos na precedência efetiva do launch
(modelos instalados, modelos Gazebo, apresentação e configuração), rejeita
candidatos não revisados no cache HOME/.gazebo/models e registra
hashes dos SDFs, confere a cópia física do caminhão e o mundo da sessão e faz
três consultas fixas `gz model -w default -m MODELO -p`. Cada consulta é limitada
a 3 s. Nenhum flag de spawn, alteração de pose ou remoção está disponível nesse
caminho. `gz` pode imprimir erro com exit zero; por isso o parser exige exatamente
seis números finitos além de retorno zero. A geometria provém dos SDFs
resolvidos; as consultas confirmam poses, não fazem um dump de todas as colisões
da árvore viva. A validade exige o mundo novo pertencente à sessão, sem inserção
ou edição manual de objetos e sem fontes adicionais de modelos.

`CORRIDOR_CLEAR` exige todos os includes resolvidos como os suportes planos
esperados/luz, preparação viva e coerente antes/depois das consultas, run ID
correspondente, modelo correspondente e `publisher_created=false`. Exige poses
reais dos suportes na origem e caminhão assentado no entorno inspecionado:
desvio XY ≤0,25 m, yaw ≤0,05 rad, |Z|≤0,05 m e |roll|/|pitch|≤0,05 rad.
Esses valores são critérios conservadores de validade desta inspeção, não
parâmetros físicos ou novos limites de atuação. Desvios exigem revisão;
não causam reposicionamento automático. O relatório vincula pose, run ID,
commit e imagem, sem criar autorização.

Arquivo de saída novo, privado 0600, com proprietário herdado do diretório de
evidências do host; não sobrescreve tentativas anteriores. Resultado diferente
de CLEAR retorna 2. Timeout, pose inválida, modelo alterado, heartbeat antigo,
publicador presente ou ambiente não resolvido permanecem UNVERIFIED. O relatório
não substitui a confirmação humana de que a sessão não sofreu edição no Gazebo,
a revisão da evidência nem a autorização de uso único.

## Evidência e fontes

- `evidence/corridor_static_audit.json`: resultado real da inspeção offline.
- `tests/test_corridor_audit.py`: 17 regressões offline, incluindo geometria,
  includes não resolvidos, queries somente leitura, timeout, pose inválida,
  sessão incorreta e propriedade/permissões de evidências.
- [Gazebo Classic, ODEPlaneShape.hh](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/physics/ode/ODEPlaneShape.hh),
  blob `3931bf1923192eddd327cfa04c92a2585e505102`.
- [Gazebo Classic, tools/gz.cc, ModelCommand](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/tools/gz.cc),
  blob `8e54c01d2727210b11273384b2765359c65bbda5`: `-p` usa a requisição
  `entity_info`, separada do ramo `model/modify`.
- [gazebo_ros_ackermann_drive.cpp 3.7.0](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.7.0/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp),
  blob `8f536598f837acef619337f4b72b626e7021dfa8`.

Nenhuma sessão ROS, Docker, Gazebo ou consulta real de pose foi executada nesta
auditoria. Gate 0 e Gate 1 continuam `NOT_YET_VERIFIED`.
