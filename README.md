# Robótica: transporte de pacotes no galpão

Entrega final da disciplina de Robótica. O robô `my_robot`, construído ao longo das práticas,
cumpre a tarefa do [warehouse_task_challenge](https://github.com/davihdsantos/warehouse_task_challenge)
no galpão [AWS RoboMaker Small Warehouse](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world):
planeja a ordem das tarefas, navega com o **Nav2**, desvia de três obstáculos móveis usando só o
lidar, coleta, entrega e inspeciona, e replaneja quando uma área de entrega é bloqueada no meio
da prova. A decisão fica numa **árvore de comportamentos** no **BehaviorTree.CPP**.

ROS 2 Humble, Gazebo Classic 11, com o ruído dos sensores e do movimento ligado
(`escala_ruido:=1.0`).

**Resultado** (5 provas completas seguidas, com sorteio das estações e das tarefas, obstáculos
móveis e evento dinâmico): **5 de 5 concluídas, 29,54 de 30 pontos em média, nenhum contato com
os obstáculos**. Detalhes em [Resultados](#resultados).

## Vídeo

_Vídeo de uma execução com sucesso e a pontuação: a inserir (issue 11)._

## Estrutura do repositório

| Pasta | O que é |
|---|---|
| [`projeto_final/`](projeto_final) | **Pacote da entrega final** (Python): robô, localização, mapa, Nav2, desvio dos obstáculos, cliente do avaliador e as habilidades da árvore. O [README dele](projeto_final/README.md) documenta cada parte em detalhe |
| [`projeto_final_bt/`](projeto_final_bt) | **Árvore de comportamentos** (C++, BehaviorTree.CPP v3): o XML da árvore e o nó que a executa |
| `01_model_description/` a `05_02_slam/`, `model_description/` | As práticas da disciplina (ver [Papel de cada prática](#papel-de-cada-prática-na-tarefa-final)) |
| `warehouse_task_challenge/`, `aws-robomaker-small-warehouse-world/` | Repositórios do professor e da AWS, clonados (não são nossos) |

## Como compilar

Dependências: ROS 2 Humble (desktop), Gazebo Classic 11 com `gazebo_ros`, `ros2_control`,
`robot_localization`, `slam_toolbox`, Nav2 (`navigation2`, `nav2_bringup`), BehaviorTree.CPP v3
(vem com o Nav2), NumPy, SciPy e Pillow. O `rosdep` instala tudo a partir dos `package.xml`.

```bash
# 1. Mundo do galpão e desafio do professor
cd ~/ros2_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge

# 2. Dependências e compilação (o --base-paths deixa as práticas de fora: elas têm
#    pacotes com nomes repetidos)
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/projeto_final src/projeto_final_bt --ignore-src -r -y
colcon build --base-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/projeto_final src/projeto_final_bt
```

Em cada terminal novo:

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && source /usr/share/gazebo/setup.bash
```

## Como executar

```bash
# Terminal 1: a arena do professor. Na avaliação, configurada pelo challenge.yaml dele:
ros2 launch warehouse_task_challenge arena.launch.py
#   (para testar com a configuração completa da prova, sem editar o challenge.yaml:
#    ros2 launch projeto_final arena_teste.launch.py perfil:=arena_tarefa.yaml)

# Terminal 2: a solução inteira (robô, localização, Nav2, desvio e a árvore)
ros2 launch projeto_final solucao.launch.py
```

A árvore espera sozinha o Nav2 ficar ativo, chama o `/challenge04/start` e cumpre a missão. No
fim, o terminal mostra cada tarefa, as recusas e o placar. Opções do `solucao.launch.py`:
`rviz:=false`, `groot:=false` (monitor do Groot) e `arvore:=py_trees` (a versão reserva da
árvore).

Para medir várias provas seguidas, sem janela do Gazebo:

```bash
cd ~/ros2_ws/src
ros2 run projeto_final medir_rodadas --ros-args -p rodadas:=5
```

Testes automáticos (sem simulador; o avaliador do professor roda com um Gazebo de mentira):

```bash
cd ~/ros2_ws/src/projeto_final && python3 -m pytest test
```

## Como a solução funciona

```
sensores com ruído ──> EKFs (map -> odom -> chassis) ──┐
(IMU, GPS, lidar,                                      │
 rodas)                mapa do galpão (SLAM) ──────────┼──> Nav2 ──> /cmd_vel ──> rodas
                       rastreador de obstáculos ───────┘     ^
                       (só lidar: previsão e faixas)         │
                                                             │ objetivos
avaliador do professor <──> cliente do avaliador <──> habilidades <──> árvore de comportamentos
(/challenge04/...)          (comandos e eventos)      (Python)         (BehaviorTree.CPP, C++)
```

| Etapa | O que faz | Documentação |
|---|---|---|
| Localização | Dois EKFs (`robot_localization`): rodas + IMU no `ekf_local` e + GPS no `ekf_global` | [issue 02](projeto_final/README.md#localização-issue-02) |
| Mapa | `slam_toolbox` numa rota automática pelo galpão; mapa de navegação com os painéis das estantes desenhados | [issue 03](projeto_final/README.md#mapa-issue-03) |
| Navegação | Nav2 sem AMCL, DWB com o retângulo do robô, ponto de aproximação para estações sorteadas perto dos painéis | [issue 04](projeto_final/README.md#navegação-issue-04) |
| Obstáculos móveis | Rastreador só com o lidar: prevê onde cada obstáculo vai estar, aprende as faixas por onde eles passam e evita ficar parado nelas | [issue 05](projeto_final/README.md#obstáculos-móveis-issue-05) |
| Avaliador | Cliente dos serviços, comandos e eventos da prova | [issue 06](projeto_final/README.md#cliente-do-avaliador-issue-06) |
| Árvore | Planeja, navega, espera a chegada, conclui e replaneja no evento dinâmico | [issue 07](projeto_final/README.md#árvore-de-comportamentos-da-tarefa-issue-07) |
| Plano | Ordem ótima das tarefas com as dependências; replanejamento sem nunca pedir a estação bloqueada | [issue 08](projeto_final/README.md#ordem-ótima-e-replanejamento-issue-08) |
| Integração | Um launch para tudo e a medição de várias provas | [issue 09](projeto_final/README.md#integração-e-medição-da-pontuação-issue-09) |

## Papel de cada prática na tarefa final

| Prática | O que fizemos nela | Onde aparece na tarefa final |
|---|---|---|
| 01: descrição do modelo (`01_model_description`, `model_description`) | O modelo do robô `my_robot` (SDF com chassis, rodas e rodízio, e a malha), carregado no Gazebo | É o robô da entrega: `projeto_final/models/my_robot`. Na final, as rodas foram para o centro do chassis, para o robô girar em volta do `chassis` (o frame do Nav2 e dos EKFs) |
| 02: controle de movimento (`02_controle_movimento`) | `ros2_control` com o `diff_drive_controller`; o robô obedece ao `/cmd_vel` | Os mesmos controladores (`config/controllers.yaml`) e o repasse do `/cmd_vel`. O Nav2 publica o `/cmd_vel` e as rodas executam |
| 03: controle de trajetória (`03_controle_trajetoria`) | Seguidor de waypoints com controle contínuo e menor caminho angular | O `percurso_teste` (rota fixa para testar a localização) e a rota automática do mapeamento usam essa ideia. Na prova, o Nav2 (DWB) faz o papel do controlador de trajetória |
| 04: sensores (`04_sensores`) | IMU, GPS, câmera e lidar 2D frontal (180°), com ruído realista | Os mesmos sensores e ruídos no robô da final. O lidar de 180° foi decisivo: ré limitada, travessia das faixas de frente e previsão dos obstáculos que saem da vista |
| 05.1: estimação de estados (`05_01_estimacao_estados`) | EKF com o `robot_localization` e a conversão do GPS para (X, Y) | Os dois EKFs da localização (issue 02), que dão a pose do robô ao Nav2 e à árvore (sem AMCL) |
| 05.2: SLAM (`05_02_slam`) | `slam_toolbox` e a comparação de cenários de ruído | O mapa do galpão (issue 03), feito com a configuração dessa prática |

## Resultados

Medição com o `medir_rodadas`: 5 provas seguidas, árvore BehaviorTree.CPP, configuração da prova
(`arena_tarefa.yaml`: estações e tarefas sorteadas, obstáculos móveis, evento dinâmico aos 45 s e
plano enviado pela equipe), Gazebo sem janela.

| Rodada | Semente | Fim | Placar | Tempo | Contatos | Folga mínima (cart_1 / cart_2 / drum_1) |
|---|---|---|---|---|---|---|
| 1 | 859179929 | `COMPLETED` | 29,59 / 30 | 82 s | 0 | 0,78 / 0,71 / 0,92 m |
| 2 | 909109938 | `COMPLETED` | 29,41 / 30 | 119 s | 0 | 0,94 / 0,57 / 3,14 m |
| 3 | 1766368091 | `COMPLETED` | 29,53 / 30 | 95 s | 0 | 0,34 / 0,92 / 0,61 m |
| 4 | 2029219753 | `COMPLETED` | 29,61 / 30 | 78 s | 0 | 1,50 / 0,64 / 2,74 m |
| 5 | 1983585443 | `COMPLETED` | 29,55 / 30 | 90 s | 0 | 0,89 / 0,58 / 0,36 m |

Em todas: planejamento 8/8, sequência 5/5, execução 8/8 e replanejamento 6/6. O que falta para
30 é a eficiência temporal, que cai com o tempo de prova.

## Principais problemas encontrados

1. **Rodas fora do centro do chassis.** Com as rodas em x = 0,1 m, o chassis andava 0,2 m a cada
   meia volta com o robô girando parado, e nem a odometria nem o EKF percebiam. As rodas foram
   para x = 0, com um rodízio na frente e outro atrás.
2. **As estantes só têm painéis.** A colisão das estantes no Gazebo são painéis verticais finos,
   e três estações (RACK_B, C e D) ficam atrás deles, no vão. O mapa do SLAM mostra os painéis
   com falhas e sombras. Fizemos um mapa de navegação com os painéis desenhados a partir do
   mundo da AWS. No sorteio, uma estação pode cair colada num painel, e o robô chegava mas não
   conseguia girar para sair: daí o **ponto de aproximação**.
3. **Lidar só à frente (180°).** Dar ré é andar às cegas: a ré ficou curta e lenta. Os
   obstáculos móveis chegam pelas costas: a árvore cruza as faixas deles de frente e não espera
   parada dentro delas.
4. **Obstáculos móveis no costmap.** Cada posição vista de um carrinho ficava marcada como
   obstáculo e bloqueava a PACK_A por quase um minuto. O rastreador passou a tirar os obstáculos
   móveis do costmap global e a marcar onde eles **vão estar** nos próximos 2 s.
5. **Robô parado na faixa da PACK_A.** Numa medição, o carrinho bateu no robô parado durante três
   entregas seguidas na PACK_A. Agora, ao chegar numa estação dentro de uma faixa, o robô vai
   para um refúgio fora dela e conclui as entregas enquanto sai (o avaliador mantém a chegada).
6. **CPU cheia.** Com o Gazebo, o Nav2 e o RViz juntos, prazos de 20 ms do Nav2 estouravam e o
   robô dava "chegou" a 2,5 m da estação. Os prazos foram aumentados e a árvore desconfia de um
   "chegou" longe do objetivo.
7. **Falhas intermitentes do DDS.** Às vezes uma resposta de serviço se perde ao subir a
   simulação: o controlador das rodas não recebe o URDF, ou o Nav2 não ativa. A árvore agora
   repete as perguntas ao Nav2; quando o próprio Nav2 ou o controlador não sobem, é preciso fechar
   tudo e abrir de novo.
8. **Penalidade do replanejamento.** Um único `navigate` para a estação bloqueada zera os 6
   pontos do replanejamento. A árvore interrompe a ida em andamento quando chega o evento e
   confere as bloqueadas antes de cada pedido.

## O que pode ser melhorado

| O quê | Como |
|---|---|
| Robô travado na frente da RACK_D (1 vez em 12 provas medidas): a árvore repetiu a mesma ida até o tempo acabar | Quando uma estação não é alcançada, passar para outra tarefa liberada e voltar depois, por outro caminho |
| Cerca de 1,5 s entre uma tarefa e a próxima (ida e volta entre a árvore em C++ e as habilidades em Python) | Rodar a preparação da árvore uma vez só, ou passar as folhas mais rápidas para o C++ |
| As faixas dos obstáculos são aprendidas do zero em cada prova: na primeira passagem não há custo extra nem refúgio | Guardar as faixas aprendidas em provas anteriores e carregá-las no início |
| Margem da chegada: o EKF global erra até 0,23 m com o robô parado (segue o ruído do GPS) | Ajustar a confiança no GPS no `ekf_global` e diminuir a tolerância de chegada do Nav2 |
| Duas versões da árvore (BehaviorTree.CPP e a reserva em `py_trees`) com as mesmas folhas | Remover a reserva depois da apresentação |
| Groot: o monitor ao vivo precisa do Groot 1, que não vem com o ROS Humble | Documentar a instalação ou gravar a árvore rodando para a apresentação |
