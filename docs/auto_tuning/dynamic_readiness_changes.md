# Primeiro trecho com desktop nativo — relatório da entrega

Base remota conferida antes das alterações:
`fd552cb26ab0613c7506261e566eca8ad2721a68`, branch
`engineering/2026-10-preflight-gates`, PR #2 aberta e DRAFT.

**Resultado: implementação e regressões offline concluídas; validação da nova
imagem no host pendente; movimento não autorizado.** O corredor permanece
`CORRIDOR_UNVERIFIED` até a leitura preparada no runtime. Não houve alteração
de spawn ou da planta para obter aprovação.

## Alterações mínimas

| Arquivo | Alteração e motivo |
|---|---|
| `tools/auto_tuning/commissioning.py` | Libera `execute --gui-mode desktop`; exige duas provas da modalidade correta, identifica ambos os manifests/relatórios/containers e registra seus hashes. Provas desktop exigem zero publishers, contenção inferior a 3 s, Running=false/Pid=0 e revogação X11 confirmada. Revalida prontidão quando o operador responde START. |
| `tools/auto_tuning/commissioning_session.py` | Reutiliza o desktop autenticado em execute; início/continuidade da fonte usam a prontidão gráfica com frescor já verificado. |
| `tools/auto_tuning/commissioning_supervision.py` | Vincula autorização a `gui_mode`; ausência conserva o legado Xvfb. Desktop limitado ao ensaio `straight` neste marco. |
| `tools/auto_tuning/corridor_audit.py` | Auditor somente leitura dos SDFs resolvidos e do envelope completo. Consultas limitadas de pose em preparação viva, sem comandos de atuação ou edição do mundo. |
| Testes e documentos | 23 novas regressões de desktop/execução, 17 de corredor; três expectativas antigas atualizadas para a nova opção. Relatório físico, runbook integral e evidências novas, sem substituir arquivos anteriores. |

Não foi criado outro sistema de atuação. Adaptador C++, GID, conversão,
limites, fonte, clock guards, observer R1, finalização e contenção imediata
continuam os mesmos. `authorization.used` não foi removido: uma tentativa
autorizada consome a identidade mesmo quando o lançamento falha.

## Corredor

O spawn preservado é `(8.416977, 9.692661, 0.38)` m, yaw `5.176624799` rad;
o avanço positivo no mundo é `(0.447739629, -0.894163981)`. O CTVI selecionado
é um plano com imagem aérea: a vegetação/edificações nessa textura não possuem
colisão volumétrica. `ctvi_completo` não é utilizado.

Foi auditado o footprint de 9,605 × 3,478 m até 10 m, acrescido de margem de
1 m, sem transformar o limite em meta. O nominal continua aproximadamente
3,3 m. O relatório inclui também um disco conservador que cobre o limite de
deslocamento sem pressupor uma reta perfeita. Os 20 volumes de colisão do
caminhão cabem na região inspecionada com margem.

Faltam resolver `ground_plane`/`sun` dentro da imagem e confirmar as poses
assentadas reais. O helper executa somente `gz model … -p`, com timeout, no
container pertencente à preparação. A geometria vem dos SDFs resolvidos; as
consultas confirmam poses, não constituem dump integral das colisões vivas.
A validade exige uma sessão nova sem edição manual de modelos. Detalhes,
fontes oficiais e limites em [corridor_audit.md](corridor_audit.md).

## Validação realizada

**724 testes offline PASS, zero falhas, erros ou skips**, incluindo as 40
regressões novas. Testes com processos simulados exercitam o laço real de
supervisão: perda de janela/telemetria com heartbeats ainda frescos, autorização
ausente ou incompatível, uso único, START tardio, identidade de imagem/container,
guardião X11, revogação, cancelamento e R1 durante FINALIZING. O modo Xvfb
continua padrão.

Foram conferidos 10 blocos Bash e 5 trechos Python do runbook sem executá-los.
Quinze arquivos protegidos e quatorze funções/classes foram comparados com a
base; não há mudanças nos diretórios `config`, `src` ou `docker`. Nenhum ROS,
Docker, simulador, display real ou autorização operacional foi iniciado aqui.

Evidências versionadas:

- `evidence/dynamic_readiness_unit_tests.log`
- `evidence/dynamic_readiness_offline_summary.json`
- `evidence/corridor_static_audit.json`
- `evidence/corridor_unit_tests.log`

## Próxima coleta no ipt-sim-01

O [runbook completo](first_dynamic_desktop_readiness.md) contém checkout
isolado, build com cache, probe, trio Xvfb, trio desktop, auditoria física
durante a preparação normal, leitura de zero publishers, cancelamento por
terminal independente, consolidação e arquivo de evidências. A seção de
autorização manual/execução futura está separada e não pertence à coleta atual.

As alterações em `tools/auto_tuning` entram no contexto Docker: **nova imagem
e provas nela são obrigatórias**. As aprovações anteriores do host permanecem
preservadas e não aprovam a imagem nova. Não há acesso direto deste Work ao
Docker ou ao desktop do ipt-sim-01; os resultados runtime deverão retornar
para revisão.

GO exige corredor CLEAR fundamentado, nova imagem/provas de contenção na
modalidade desktop, R1 normal, cleanup X11, identidades correspondentes,
inspeção humana, autorização explícita de Marcus e START manual com janelas e
telemetria atuais. Qualquer pendência é NO-GO para movimento. Gate 0 e Gate 1
continuam `NOT_YET_VERIFIED`; nenhum ensaio dinâmico foi executado.
