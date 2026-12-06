# Projeto final: transporte de pacotes no galpão

Pacote ROS 2 Humble `projeto_final` (Gazebo Classic 11) para o desafio
[warehouse_task_challenge](https://github.com/davihdsantos/warehouse_task_challenge).

O pacote coloca o robô `my_robot` na arena (issue 01), o localiza no galpão (issue 02),
traz o mapa do galpão (issue 03), navega até as estações com o Nav2 (issue 04), desvia dos
obstáculos móveis (issue 05), conversa com o avaliador da prova (issue 06) e cumpre a missão
com uma árvore de comportamentos (issue 07).

## Preparação (uma vez)

Baixar o mundo do galpão e o desafio:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge
```

**Já tinha clonado o desafio antes?** Atualize o clone antes de compilar: o professor
acrescentou o `config/challenge.yaml`, que o `arena_mapeamento.launch.py` (issue 03) lê.
Com o clone antigo, o launch para com `FileNotFoundError: ... config/challenge.yaml`.

```bash
cd ~/ros2_ws/src/warehouse_task_challenge
git pull
```

A árvore da tarefa (issue 07) fica no pacote C++ `projeto_final_bt`, com o BehaviorTree.CPP
v3 (`ros-humble-behaviortree-cpp-v3`, que já vem com o Nav2). A versão antiga, em `py_trees`,
continua como reserva (`ros-humble-py-trees`). O `rosdep` abaixo instala os dois.

Coloque as pastas `projeto_final` e `projeto_final_bt` em `~/ros2_ws/src` e compile:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/projeto_final src/projeto_final_bt --ignore-src -r -y
colcon build --base-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/projeto_final src/projeto_final_bt
```

O `--base-paths` evita que o colcon leia as pastas das práticas, que têm pacotes com nomes
repetidos.

**Em cada terminal novo:**

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && source /usr/share/gazebo/setup.bash
```

## Executar

Terminal 1, arena (abre o Gazebo com o galpão e o avaliador):

```bash
ros2 launch warehouse_task_challenge arena.launch.py
```

O professor pede que a arena seja configurada só pelo `config/challenge.yaml` dele, nunca pela
linha de comando. O nome do robô já está lá (`challenge.robot_name: "my_robot"`); confira antes
de rodar. Para os testes, os perfis de `config/arena_*.yaml` mudam esse arquivo sem editá-lo
(ver issues 03 e 04).

Terminal 2, **a solução inteira** (robô, localização, Nav2, desvio dos obstáculos e a árvore
que cumpre a missão; ver a issue 09):

```bash
ros2 launch projeto_final solucao.launch.py
```

Só o robô, sem a solução (insere o robô na arena e liga a localização):

```bash
ros2 launch projeto_final robo.launch.py
```

## Conferir

Terminal 3:

```bash
ros2 control list_controllers            # os dois controladores "active"
ros2 topic echo /scan --once             # lidar
ros2 topic echo /odom --once             # odometria das rodas
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"      # success=True
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
ros2 service call /challenge04/reset std_srvs/srv/Trigger "{}"
```

O `start` só é aceito se o avaliador encontrar o robô no Gazebo.

Para dirigir na mão:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Argumentos do `robo.launch.py`

| Argumento | Padrão | Para que serve |
|---|---|---|
| `robot_name` | `my_robot` | Nome do modelo; igual ao `challenge.robot_name` da arena |
| `x`, `y`, `yaw` | `0.0` | Pose inicial (HOME fica em 0, 0) |
| `escala_ruido` | `1.0` | Multiplica o ruído dos sensores (0 = sem ruído) |
| `ruido_lidar` | `0.03` | Desvio-padrão do lidar em metros |
| `localizacao` | `true` | Liga os EKFs; `false` = só rodas, sem `map` |
| `ekf_global` | `true` | EKF com GPS (`map -> odom`); `false` deixa o `map` livre para o SLAM |

## Localização (issue 02)

Árvore de TF, com um único dono para cada ligação:

```
map --(ekf_global: rodas + IMU + GPS)--> odom --(ekf_local: rodas + IMU)--> chassis
```

- **`ekf_local`** publica `odom -> chassis` e `/odometry/filtered`: movimento suave, sem
  saltos, mas que deriva devagar. O `diff_drive_controller` continua publicando `/odom`,
  só que sem a TF.
- **`ekf_global`** publica `map -> odom` e `/odometry/global`: o GPS corrige a deriva.
- A TF estática `world -> odom` foi removida: ela supunha que as rodas nunca erram e daria
  dois pais ao `odom`.
- Nós auxiliares: `imu_orientacao` (põe ruído na orientação da IMU, `/imu/data`) e
  `gps_pose` (GPS em metros no `map`, `/gps/pose`). Configuração em `config/ekf.yaml` e
  `config/localizacao.yaml`.

**GPS e `spherical_coordinates`:** o galpão da AWS não tem essa tag, então o Gazebo
coloca o (0, 0) do mundo em latitude 0, longitude 0. O `gps_pose` usa essa mesma origem
fixa, assim o `map` coincide com o `world` (frame das estações). Com o heading padrão (0),
o Gazebo Classic gira o GPS em 180° (leste = −x, norte = −y); isso foi medido na arena e é
corrigido com `rotacao_enu_deg: 180` no `localizacao.yaml`.

### Testar a localização

Com a arena e o robô abertos (terminais 1 e 2), em dois terminais:

```bash
# Terminal 3: mede o erro (Ctrl+C mostra o resumo)
ros2 run projeto_final erro_pose --ros-args -p use_sim_time:=true -p arquivo_csv:=resultados/erro.csv
# Terminal 4: dá duas voltas HOME -> PACK_A -> PACK_B -> PACK_A -> AUDIT -> HOME
ros2 run projeto_final percurso_teste --ros-args -p voltas:=2
```

O `percurso_teste` dirige usando a pose verdadeira do Gazebo: é só uma ferramenta de teste,
não deve ser usado no desafio. O `erro_pose` também usa a pose verdadeira, só para avaliar.

Resultado com `escala_ruido:=1.0` (2 voltas, cerca de 2 minutos), já com as rodas no centro
do chassis (ver abaixo):

| Estimativa | Erro médio | Erro máximo | 1ª volta | 2ª volta |
|---|---:|---:|---:|---:|
| Só rodas (`/odom`) | 0,06 m | 0,13 m | 0,05 m | 0,07 m |
| EKF local (rodas + IMU) | 0,07 m | 0,10 m | 0,07 m | 0,07 m |
| **EKF global (+ GPS)** | **0,07 m** | **0,17 m** | 0,07 m | 0,08 m |

O erro do EKF global não cresce de uma volta para a outra e fica bem abaixo da tolerância de
chegada do desafio (0,65 m).

**Rodas no centro do chassis.** As rodas ficavam em x = 0,1 m, então o robô girava em volta
do eixo das rodas, e não da origem do `chassis`. Só que o `diff_drive_controller`, os EKFs e o
Nav2 tratam o `chassis` como centro de giro. Medido no Gazebo: a cada meia volta parado, o
`chassis` andava 0,20 m e o `/odom` e o `ekf_local` não percebiam (erro de 0,20 m depois de
uma volta). As rodas foram para x = 0, e um segundo rodízio entrou na frente para o robô não
tombar. Agora o erro depois de uma volta parado é de 3 mm. Antes da mudança, a mesma tabela dava
rodas 0,14/0,21 m e EKF local 0,12/0,19 m (médio/máximo); com o Nav2 dirigindo, o EKF local
chegava a 0,32 m.

> **Cuidado ao comentar o URDF:** o `gazebo_ros2_control` recebe o URDF inteiro como
> parâmetro, e o ROS lê esse texto como YAML. Um comentário com dois-pontos seguido de espaço
> quebra a leitura: o `controller_manager` não sobe e o robô não anda. O teste
> `test_urdf_sobrevive_ao_parametro_do_gazebo` confere isso.

Conferir a árvore de TF:

```bash
ros2 run tf2_tools view_frames      # gera frames_*.pdf com map -> odom -> chassis
```

## Mapa (issue 03)

O mapa do galpão já está salvo em `maps/galpao.pgm` e `maps/galpao.yaml` (5 cm por pixel).
Só é preciso refazer se o mundo mudar.

**Decisões:**
- **`slam_toolbox`** (modo online assíncrono), com a configuração da prática 05_02
  (`config/slam_toolbox.yaml`).
- **Arena sem os obstáculos móveis:** o `arena_mapeamento.launch.py` abre a arena do
  professor com o `challenge.yaml` dele mais as mudanças do `config/arena_mapeamento.yaml`
  (`mapping_mode: true`). Não editamos o repositório do professor.
- **Árvore durante o mapeamento:** `map -> odom` vem do `slam_toolbox` e `odom -> chassis` do
  `ekf_local` (o robô sobe com `ekf_global:=false`).
- **Alinhado ao `world` sem nenhum ajuste:** o robô começa o mapeamento em HOME, que é o
  (0, 0) do `world`, então o `map` já nasce igual ao `world`. Só é preciso conferir (ver
  [Conferir o alinhamento](#conferir-o-alinhamento)).
- **Rota automática** (`config/rota_mapeamento.yaml`): qualquer pessoa gera o mesmo mapa.
  Passa pelos corredores nos dois sentidos (o lidar só vê 180° à frente) e volta a HOME para
  o SLAM fechar o laço. Também entra até x = 3,3 m nos vãos entre as estantes da direita:
  RACK_B, RACK_C e RACK_D ficam embaixo delas, atrás do painel oeste, e só são vistas de
  dentro dos vãos.
- **Ruído padrão** (`escala_ruido:=1.0`): o mapa sai como o robô de verdade veria.

### Refazer o mapa (e gravar)

Em cada terminal, antes:
`source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && source /usr/share/gazebo/setup.bash`

```bash
# T1: arena sem obstáculos móveis (abre o Gazebo)
ros2 launch projeto_final arena_mapeamento.launch.py
# T2: robô + slam_toolbox + RViz + rota automática (começa ~10 s depois)
ros2 launch projeto_final mapeamento.launch.py
#     (para dirigir na mão: percurso:=false e, em outro terminal,
#      ros2 run teleop_twist_keyboard teleop_twist_keyboard)
```

Quando o T2 mostrar `Percurso concluído`, **sem fechar nada**, salve o mapa:

```bash
# T3: grava maps/galpao.pgm e maps/galpao.yaml (substitui o mapa atual)
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/projeto_final/maps/galpao --ros-args -p use_sim_time:=true
```

Agora já pode fechar T1 e T2. Confira o alinhamento (seção abaixo) e só então recompile,
**a partir de `~/ros2_ws`** (rodar o `colcon` dentro de `maps/` cria `build/`, `install/` e
`log/` ali, e o `setup.py` instalaria essas pastas junto com o mapa):

```bash
cd ~/ros2_ws
colcon build --base-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/projeto_final --packages-select projeto_final
```

Se o mapa novo for pior que o antigo, volte ao mapa commitado:
`git restore projeto_final/maps/galpao.pgm projeto_final/maps/galpao.yaml`.

### Gravar o mapeamento

- **Vídeo da tela:** gravador do próprio Ubuntu (tecla `Print Screen` → ícone de vídeo →
  escolha a área ou a tela) ou o **vokoscreenNG**. Os dois funcionam no Wayland.
- **Gravar os dados (rosbag)**, para poder rever o mapa crescendo no RViz depois, sem rodar a
  simulação de novo. Em outro terminal, antes de começar a rota:

  ```bash
  ros2 bag record -o mapeamento /map /scan /tf /tf_static /clock /odom /robot_description
  ```

  Para rever: `ros2 bag play mapeamento --clock` e abrir o RViz com
  `rviz2 -d ~/ros2_ws/install/projeto_final/share/projeto_final/config/mapeamento.rviz --ros-args -p use_sim_time:=true`.

### Conferir o alinhamento

As estações do desafio estão em coordenadas do `world`. O mapa está alinhado quando o
(0, 0) do `map` é o (0, 0) do `world` e os dois eixos apontam para o mesmo lado. Isso
acontece sozinho se o mapeamento começar com o robô em HOME e yaw 0 (o padrão do
`mapeamento.launch.py`); **não há nada para editar**, só conferir.

> **Não mexa no `origin` do `galpao.yaml`.** Ele não é a posição do (0, 0) do mundo: é a
> coordenada do canto inferior esquerdo da imagem e muda conforme a área mapeada (por
> exemplo `[-7.05, -10.5, 0]` num mapa e `[-7.02, -10.6, 0]` em outro, ambos alinhados).
> Trocar por `[0, 0, 0]` desalinha o mapa.

Com o mapa novo em `maps/` (não precisa de simulação aberta):

```bash
cd ~/ros2_ws/src/ROBOTICA/projeto_final
ros2 run projeto_final conferir_mapa maps/galpao.yaml /tmp/mapa_estacoes.png
python3 -m pytest test -k "alinhado or deslocado or estacoes"   # o mesmo, como teste
```

Sem o caminho do `.yaml`, o `conferir_mapa` lê o mapa **instalado**, que só muda depois de
recompilar. A figura vai para `/tmp` para não ser commitada por engano.

O `conferir_mapa` faz duas conferências e sai com erro se alguma falhar:

1. **Alinhamento.** As 6 estantes da direita estão em posições conhecidas do `world`
   (arquivo do mundo da AWS). Na altura do lidar, cada uma tem painéis finos atravessados,
   os "tracejados" do mapa. O script confere se os painéis oeste (x = 2,80 m) e do meio
   (x = 4,75 m) caem sobre obstáculos no mapa (mínimo 90% dos pontos) e se os vãos entre as
   estantes estão livres (mínimo 85%). Um mapa deslocado 0,3 m para qualquer lado já
   reprova. Na figura, os pontos verdes batem e os vermelhos não.
2. **Estações.** O robô precisa conseguir parar em cada uma:
   - no piso aberto (HOME, RACK_A, PACK_A, PACK_B, AUDIT): o ponto e um círculo de 0,25 m
     (o raio do robô) precisam estar livres (círculo **azul**);
   - RACK_B, RACK_C e RACK_D ficam **embaixo** das estantes, 0,42 m atrás do painel oeste,
     numa área que o lidar mal vê. Para elas basta o que o desafio exige: um lugar livre a
     até 0,65 m (tolerância de chegada). Se o ponto exato não estiver livre, a figura liga a
     estação à vaga mais próxima em **laranja**.

   Círculo **vermelho** = sem lugar para o robô parar.

Se o alinhamento reprovar, o mapeamento não começou em HOME com yaw 0, ou o SLAM se perdeu
(computador sobrecarregado): refaça o mapa. Se uma estação ficar vermelha, a rota não
passou perto o bastante para o lidar ver a área: confira se o robô entrou nos vãos.

Resultado do mapa salvo (rota automática, `escala_ruido:=1.0`, cerca de 4 minutos):

| Conferência | Resultado |
|---|---|
| Alinhamento (`conferir_mapa`) | painéis 100%, vãos 100% |
| Estações onde o robô pode parar (`conferir_mapa`) | 8 de 8 |
| Erro da pose do SLAM (`map`) em relação ao `world` (`erro_pose`) | médio 0,07 m, máximo 0,44 m, final 0,11 m |
| Erro do EKF local, para comparar | médio 0,12 m, máximo 0,22 m |

**Estantes da direita:** aparecem no mapa só pelos painéis (linhas tracejadas), porque o
lidar fica abaixo das prateleiras (a primeira está a 0,74 m). RACK_B, RACK_C e RACK_D ficam
embaixo das estantes, 0,42 m atrás do painel oeste; o robô chega a elas pelos vãos entre as
estantes, não pela frente. A issue 04 explica como o mapa de navegação e o ponto de
aproximação tratam isso.

**Cuidados ao refazer:** rode o mapeamento com o computador livre (sem outra simulação
aberta). Com CPU de sobra o SLAM acompanha o robô; sobrecarregado, ele descarta
varreduras ("queue is full") e o mapa sai torto.

## Navegação (issue 04)

O Nav2 leva o robô até qualquer estação. Ele usa o mapa de navegação `maps/galpao_nav`, a
localização da issue 02 e o lidar.

**Decisões:**
- **Sem AMCL:** a localização é a dos EKFs da issue 02 (`map -> odom -> chassis`, erro
  médio de 0,07 m). O `navegacao.launch.py` sobe só o `map_server` e a parte de navegação
  do `nav2_bringup`.
- **Controlador DWB** (padrão do Humble). Parâmetros em `config/nav2.yaml`, com cada
  mudança em relação ao original marcada com `<- ajustado`.
- **Footprint** retangular do my_robot (0,42 x 0,32 m) e `robot_base_frame: chassis`.
- **Costmaps com `/scan`:** o global junta o mapa e o lidar (para planejar), e o local é uma
  janela de 4 x 4 m só com o lidar (para desviar). O que o lidar viu ao se aproximar continua
  marcado mesmo depois de ficar atrás do robô. Testamos pôr o mapa também no local, mas ele
  vem posicionado pela estimativa do EKF e, somado ao painel visto pelo lidar, deixava o
  painel com 0,25 m de largura (o real tem 0,06 m).
- **Colisão conferida com o retângulo inteiro:** o DWB usa o crítico `ObstacleFootprint`. O
  `BaseObstacle` do arquivo original só confere o centro do robô (serve para robô redondo); no
  primeiro teste, o centro ficou a 0,20 m de um painel e a frente (a 0,23 m do centro) bateu.
  A escala do crítico subiu de 0,02 para 0,3: com 0,02 o robô girava raspando no painel até
  o canto encostar e travava (toda trajetória já começava "em colisão"); com 1,0 ele não
  entrava nos vãos estreitos entre as estantes, porque ficar parado saía mais barato.
- **Velocidade:** até 0,5 m/s e 1,0 rad/s, com aceleração de 1,0 m/s²; o
  `velocity_smoother` usa os mesmos limites.
- **Lidar só na frente (180°):** ré só curta e lenta (até 0,10 m/s, `min_vel_x: -0.10`), e
  o crítico `PreferForward` faz o DWB usá-la só quando andar para frente ou girar está ruim.
  Começamos sem ré, mas no vão estreito das estantes o robô girava raspando o canto no painel
  e travava (o ruído do lidar marcava o painel uma célula mais perto e toda trajetória já
  começava "em colisão"). Recuar uns centímetros antes de girar resolve. Na árvore de
  recuperação (`config/bt_navegacao.xml`) a ré caiu de 0,30 m para 0,10 m. O giro continua,
  porque é ele que faz o lidar olhar em volta.
- **Ponto de aproximação** (`projeto_final/aproximacao.py`): o Nav2 não vai exatamente à
  estação, e sim ao ponto livre mais perto dela onde o robô consegue **girar para sair**
  (0,33 m livres em volta). Se a estação já tem essa folga, o objetivo é ela mesma; senão,
  o objetivo é deslocado até 0,20 m. Isso é preciso porque o sorteio pode pôr um RACK
  colado no painel: num teste o RACK_D caiu a 0,26 m do painel, o robô chegou e ficou preso
  sem conseguir girar (e ele não anda de ré). O README do professor prevê pontos de
  aproximação diferentes quando o footprint ou o mapa exigem.
- **Chegada:** tolerância de 0,25 m e qualquer orientação, para não perder tempo girando no
  fim. Pior caso: 0,20 (aproximação) + 0,25 (Nav2) + 0,17 (erro máximo do EKF) = 0,62 m,
  abaixo dos 0,65 m do avaliador.

### Mapa de navegação

A colisão das estantes da direita no Gazebo **não tem prateleiras, só três painéis
verticais finos** por estante (em x ≈ 2,8, 4,7 e 6,7). O robô passa entre eles, e as estações
RACK_B, RACK_C e RACK_D ficam justamente no vão, cerca de 0,5 m depois do painel. Se a
estante inteira fosse marcada como ocupada, esses RACKs ficariam a mais de 0,65 m de
qualquer ponto alcançável, ainda mais com o sorteio do professor (até 0,25 m).

Por isso o `mapa_navegacao` copia o mapa do SLAM e:
1. desenha os painéis inteiros, com as posições do `.world` da AWS e as medidas das malhas de
   colisão (o lidar às vezes deixa falhas neles);
2. troca por livre as sombras pequenas (até 0,5 m²) que o lidar nunca viu, atrás dos painéis.
   O lado de fora das paredes e o interior dos blocos continuam desconhecidos.

O mapa do SLAM (`maps/galpao`) fica intacto. Para refazer o de navegação depois de um novo
mapeamento:

```bash
cd ~/ros2_ws/src/ROBOTICA/projeto_final/maps
ros2 run projeto_final mapa_navegacao galpao.yaml galpao_nav
ros2 run projeto_final conferir_mapa galpao_nav.yaml   # todas "livre" e "sorteio ok"
```

O `conferir_mapa` também testa o **pior caso do sorteio**: com a estação deslocada 0,25 m
para qualquer lado, ainda precisa existir ponto de aproximação. O teste automático `test_estacoes_alcancaveis_com_sorteio`
faz a mesma conferência.

### Testar a navegação

A arena abre pelo `arena_teste.launch.py` com o perfil `config/arena_navegacao.yaml`:
**estações sorteadas** como na avaliação oficial, sem obstáculos móveis e sem evento
dinâmico. Como no mapeamento, o perfil é juntado ao `challenge.yaml` do professor, sem
editá-lo e sem parâmetros de configuração na linha de comando.

```bash
# T1: arena com estações sorteadas, sem obstáculos (abre o Gazebo)
ros2 launch projeto_final arena_teste.launch.py perfil:=arena_navegacao.yaml
# T2: robô + localização + Nav2 + RViz
ros2 launch projeto_final navegacao.launch.py
# T3: visita as 8 estações e mede a chegada
ros2 run projeto_final testar_estacoes --ros-args -p use_sim_time:=true
```

No RViz, o botão **2D Goal Pose** também manda o robô a qualquer ponto do mapa.

O `testar_estacoes` lê as coordenadas **efetivas** das estações em `/challenge04/mission` e
manda o Nav2 ao ponto de aproximação de cada uma. A distância é medida até a
**estação**, pela pose verdadeira do Gazebo, como faz o avaliador: vale a **menor** distância do
trecho, porque o avaliador trava o `ARRIVED` na primeira vez que o robô passa a menos de 0,65 m
(a tabela mostra também a final). Uma estação só conta como "ok" se o
Nav2 concluir e essa distância real ficar abaixo de 0,65 m; depois de 120 s de simulação
(`tempo_max_estacao`) ele desiste e marca "tempo esgotado". Ele usa essa pose só para medir, como
faz o avaliador; o robô navega só com o Nav2 e os EKFs. Para repetir um sorteio, troque
`random_seed: -1` por um número no `config/arena_navegacao.yaml` e recompile.

Resultado com as rodas no centro do chassis (4 sorteios, 7 voltas completas, `escala_ruido:=1.0`):

| Medida | Resultado |
|---|---|
| Chegadas a menos de 0,65 m | 56 de 56 |
| Distância real até a estação | média 0,28 m, máxima 0,43 m (RACK_D) |
| Tempo de uma volta (8 estações) | 68 a 76 s de simulação |
| Erro do EKF global durante as voltas | médio 0,07 m, máximo 0,18 m |
| Erro do EKF local durante as voltas | médio 0,10 m, máximo 0,23 m (antes: 0,21 m e 0,32 m) |

**Atenção:** com o robô parado, o EKF global segue o ruído do GPS e chegou a errar 0,23 m.
O pior caso da conta acima (0,20 + 0,25 + 0,17) pode passar um pouco de 0,65 m; até agora
nenhuma chegada passou de 0,43 m. A árvore da tarefa (issue 07) deve tratar o caso de o
Nav2 terminar sem o avaliador mandar `ARRIVED`.

## Obstáculos móveis (issue 05)

O professor põe três obstáculos que andam sem parar para o robô (dois carrinhos e um tambor,
teletransportados a 10 Hz). O README dele exige que eles sejam detectados **pelo
`LaserScan`**; o tópico de estado deles é só diagnóstico. Aqui o robô usa **só o lidar**: nem
o estado nem o `dynamic_obstacles.json` entram na navegação (o JSON só é lido pelo
`medir_colisoes`, que mede a folga para avaliar, como o `erro_pose` da issue 02).

**Como funciona** (`rastreador_obstaculos`, sobe com o `navegacao.launch.py`):
1. **Só o que não é galpão:** cada leitura do lidar é passada para o frame `map` (pela TF no
   instante exato do scan) e os pontos a menos de 0,25 m de algo do mapa são descartados.
2. **Grupos e rastreamento:** os pontos que sobram viram grupos, e cada grupo é associado a um
   obstáculo rastreado (filtro alfa-beta no frame `odom`).
3. **Móvel só com certeza:** um obstáculo só vira "móvel" depois de visto 4 vezes, por 0,8 s,
   com velocidade entre 0,15 e 1,0 m/s e deslocamento de 0,2 m em 1 s. Antes dessas
   condições, o balanço da pose do EKF fazia um carrinho parado parecer andar a 0,2 m/s.
4. **Previsão no costmap:** onde cada móvel vai estar nos próximos 2 s é publicado como nuvem
   de pontos (`/obstaculos_moveis/previsao`) e marcado pela camada `previsao_layer` dos dois
   costmaps. Uma leitura falsa de 360° (`/obstaculos_moveis/limpar`) apaga a previsão
   antiga a cada ciclo. Não se marca previsão a menos de 0,32 m do centro do robô: senão a
   borda dela caía embaixo dele e o DWB achava toda trajetória em colisão. Para um obstáculo
   que está numa faixa já conhecida (item 5), a previsão termina onde ele sairia da faixa.
   Na ponta ele dá meia-volta, e a reta prevista além dela virava uma parede que deixava o
   robô esperando colado na ponta, onde foi atingido.
5. **Faixas aprendidas:** por onde o lidar já viu um móvel passar vira "faixa"
   (`/obstaculos_moveis/faixas`, mesma grade do mapa de navegação). O `KeepoutFilter` do
   costmap global dá a elas custo alto, mas sem bloquear (229 de 254), com uma borda de
   0,25 m de custo menor. Assim o planejador não anda ao longo delas e as atravessa **de
   frente**, pelo caminho mais curto. O lidar só vê 180° à frente: atravessando de frente,
   ele vê os dois sentidos da faixa. Na diagonal, o carrinho chegava pela traseira do robô
   sem ser visto.
6. **Costmap global sem rastro:** a camada de obstáculos do global recebe o
   `/obstaculos_moveis/scan_fixo` (o scan sem os feixes que batem nos móveis). Com o
   `/scan`, cada posição vista de um carrinho ficava marcada até um raio do lidar passar por
   ela de novo. Com o robô de costas, o rastro ficava em cima do PACK_A e o planejador não
   chegava lá por quase um minuto. O costmap local continua com o `/scan` bruto.

**Outros ajustes do Nav2:**
- **`tolerance` do planejador: 0,5 → 0,1 m.** Com 0,5, se um móvel ocupava o objetivo, o NavFn
  planejava até um ponto livre a até 0,5 m e o Nav2 dava "chegou" a 0,78 m da estação.
- **`server_timeout` de 1 s** para limpar os costmaps na árvore (o padrão é 20 ms). Com o
  filtro, limpar o global também reinicia o filtro. Com a CPU cheia, a chamada passava de 20 ms
  e a navegação inteira era abortada.
- **`default_server_timeout` do `bt_navigator`: 20 → 200 ms.** Com a CPU cheia, o planejador
  demorava a aceitar o pedido e o controlador seguia o caminho antigo, já terminado. O Nav2
  dava "chegou" na hora, a 2,5 m da estação.

**O que quem manda o robô precisa fazer** (hoje no `testar_estacoes`; a árvore da issue 07
deve repetir):
- **Desconfiar do "chegou".** Se a pose do EKF está a mais de 0,5 m do objetivo, conta como
  falha (é o caso do caminho antigo acima).
- **Tentar de novo quando o Nav2 desiste.** Ele desiste quando um móvel ocupa o objetivo ou o
  único caminho. Antes de mandar de novo, espera 2 s, fora de faixa.
- **Não ficar parado numa faixa.** O PACK_A fica na borda da faixa do carrinho do corredor
  central, e ele bateu no robô parado ali. Por isso:
  - se a estação está numa faixa, a navegação é cancelada assim que a pose do EKF chega a
    0,45 m da estação. Com 0,17 m de erro máximo do EKF, a distância real fica abaixo de
    0,65 m e o avaliador já marcou a chegada;
  - depois disso o robô vai para o **refúgio**: o ponto livre mais perto, fora das faixas
    (`aproximacao.refugio`);
  - se, durante a navegação, o robô fica numa faixa 3 s sem sair de um raio de 0,25 m, ou
    8 s seguidos, a navegação é cancelada e ele vai para o refúgio antes de tentar de novo.
    Isso cobre as recuperações do próprio Nav2 (girar, esperar, ré), que acontecem onde o
    robô estiver. Um tambor chegou pelo lado cego enquanto o robô girava na ponta da faixa
    dele.

  Tudo isso usa a pose do EKF, não a verdadeira.

### Testar com os obstáculos

```bash
# T1: arena com obstáculos móveis e estações sorteadas
ros2 launch projeto_final arena_teste.launch.py perfil:=arena_obstaculos.yaml
# T2: robô + localização + Nav2 + rastreador + RViz
ros2 launch projeto_final navegacao.launch.py
# T3: mede a folga até os obstáculos (Ctrl+C mostra o resumo)
ros2 run projeto_final medir_colisoes --ros-args -p use_sim_time:=true
# T4: dá a partida nos obstáculos e visita as 8 estações
ros2 run projeto_final testar_estacoes --ros-args -p use_sim_time:=true -p iniciar_prova:=true
```

- Os obstáculos só começam a andar depois do serviço `/challenge04/start`. É ele que o
  `iniciar_prova:=true` chama (`ros2 service call /challenge04/start std_srvs/srv/Trigger`
  faz o mesmo).
- O `medir_colisoes` usa o contorno real do robô (não o footprint do Nav2) e as medidas
  dos obstáculos no JSON do professor. Cada contato vem com quem foi ao encontro de quem:
  "robô avançou" ou "obstáculo veio".
- No RViz aparecem a previsão (laranja) e as faixas aprendidas.
- `navegacao.launch.py rastreador:=false` desliga a previsão e as faixas (o rastreador só
  repassa o `/scan`), para comparar.

Resultado (estações sorteadas, duas voltas por rodada, `escala_ruido:=1.0`):

| Medida | Sem rastreador (issue 04) | Com rastreador (versão final) |
|---|---|---|
| Rodadas / voltas | 3 / 6 | 3 / 6 (seguidas) |
| Chegadas a menos de 0,65 m | 48 de 48 | 48 de 48 |
| Contatos com obstáculos móveis | 6 (todos com o cart_1) | 0 |
| Menor distância real até a estação | - | média 0,30 m, máxima 0,52 m (PACK_A) |
| Folga mínima: cart_1 / cart_2 / drum_1 | 0 (contato) | 0,21 / 0,59 / 0,03 m |
| Tempo de uma volta (8 estações) | 67 a 76 s | 87 a 142 s |

Antes da versão final, as rodadas intermediárias mostraram os casos tratados acima:
- robô parado no PACK_A;
- rastro do carrinho no costmap global;
- caminho colado na faixa;
- travessia na diagonal;
- previsão além da ponta da faixa;
- "chegou" falso com a CPU cheia.

A volta ficou mais lenta porque o robô espera os obstáculos passarem e evita as faixas. A
folga de 0,03 m com o drum_1 foi uma passagem rente, sem contato. O lidar só vê à frente,
e o tambor é o mais difícil de ver chegando.

**Se os nós ficarem parados ao subir** (o `map_server` não imprime nada e o Nav2 não ativa):
é a memória compartilhada do FastDDS, que fica corrompida quando processos são mortos. Feche
tudo e rode `fastdds shm clean` antes de subir de novo.

## Cliente do avaliador (issue 06)

`projeto_final/cliente_avaliador.py` tem a classe `ClienteAvaliador`, a única parte do pacote
que conversa com o avaliador do professor. Ela não depende do Nav2 e não move o robô.

| O quê | Como |
|---|---|
| Serviços `start`, `get_task`, `get_mission` (e `get_score`, `reset`) | `pedir(nome)` devolve o `Future` sem bloquear; `ler_resposta(futuro)` dá `(success, JSON)` |
| Comandos em `/challenge04/commands` | `navegar(estação)`, `concluir(tarefa)`, `enviar_plano(ordem)`, `confirmar_replanejamento(motivo)` |
| Eventos de `/challenge04/events` | aplicados no `EstadoProva` (`missao.py`): alvo, chegada (`ARRIVED`), concluídas, bloqueios, evento dinâmico, fim |
| Recusas (`NAVIGATION_REJECTED`, `TASK_REJECTED`, `PLAN_INVALID`, `COMMAND_REJECTED` ...) | aparecem no log como aviso e ficam em `estado.rejeicoes`; `robot_not_arrived` e `wrong_task_for_current_station` fazem o estado esquecer a chegada, para ela ser refeita |
| `/challenge04/score` e `/challenge04/mission` (transient-local) | guardados em `placar` e `missao` |

**Decisões:**
- **Resposta de um comando:** o avaliador não responde a todo comando, mas publica um
  evento para cada aceite ou recusa. Cada comando devolve o número do último evento recebido,
  e `estado.resposta(marca, tipos)` procura a resposta só entre os eventos que vieram depois.
- **Nada se perde no começo:** o cliente só fica `pronto()` quando os serviços existem e o
  avaliador já assina `/challenge04/commands` (um comando publicado antes de o DDS ligar os
  dois lados some sem aviso).
- **Plano** (`missao.ordem_otima`): menor caminho em linha reta entre as estações que respeita
  as dependências, o mesmo critério da "eficiência da sequência" do avaliador. No
  replanejamento ele sai da posição atual e considera o que já foi feito.
- **Os dois modos do `challenge.yaml`:** com `require_plan_submission: true` a equipe envia o
  plano, e depois do evento dinâmico envia o novo plano e o `replan_ack`. Com `false` (padrão
  do professor) o avaliador escolhe a ordem (`automatic_reference_order`) e recusa `navigate`
  para outra estação; o cliente segue essa ordem.
- **Chegada mantida na mesma estação:** depois do `complete`, o avaliador só mantém o
  `ARRIVED` se a próxima tarefa for na mesma estação (duas entregas na PACK). Aí não é preciso
  mandar `navigate` de novo.

### Testar o cliente

O executável `cliente_avaliador` faz a prova inteira **sem Nav2**: lê a missão, chama
`start`, envia o plano, manda três comandos errados de propósito (estação inexistente,
`complete` antes de chegar e ação desconhecida) e confere que o avaliador recusa, e depois faz
cada tarefa: `navigate`, espera o `ARRIVED`, `complete`. O robô vai às estações por
**teleporte** (`/gazebo/set_entity_state`, ponto de aproximação da issue 04); com
`-p teleporte:=false` quem testa leva o robô com o teleop. Quando vem o evento dinâmico, ele
replaneja e confirma. No fim mostra as conferências e o placar, e sai com 0 se tudo deu certo.

```bash
# T1: arena com estações sorteadas, evento dinâmico e plano da equipe, sem obstáculos
ros2 launch projeto_final arena_teste.launch.py perfil:=arena_tarefa_teleporte.yaml
# T2: só o robô (sem Nav2)
ros2 launch projeto_final robo.launch.py
# T3: o teste do protocolo
ros2 run projeto_final cliente_avaliador --ros-args -p use_sim_time:=true
```

O evento dinâmico vem 45 s depois do `start`; com o teleporte a missão inicial termina antes
e o cliente espera por ele. O `start` só vale uma vez por arena: para repetir, chame
`/challenge04/reset` antes (o robô continua onde estava).

Sem simulador, `python3 -m pytest test` também roda o protocolo inteiro contra o avaliador do
professor, com um Gazebo de mentira (`test/gazebo_falso.py`): modo da equipe com o evento
dinâmico no meio da missão (entregas redirecionadas) e modo automático com sorteio.

Resultado no Gazebo (perfil `arena_tarefa_teleporte.yaml`, sorteio novo):

| Conferência | Resultado |
|---|---|
| `get_mission`, `get_task`, `start` | ok |
| Plano inicial (`submit_plan`) | aceito, eficiência 1,0 |
| Recusas provocadas | 3 de 3 recebidas (`unknown_station`, `wrong_task_for_current_station`, `unknown_action`) |
| Evento dinâmico | PACK_A bloqueada, T6/T7 incluídas; novo plano aceito e `REPLAN_ACKNOWLEDGED` |
| Fim | `COMPLETED`, 7 de 7 tarefas, 29,77 de 30 pontos (o que falta é só o tempo: 46 s) |

## Árvore de comportamentos da tarefa (issue 07)

A árvore cumpre a missão: planeja, navega com o Nav2, espera o `ARRIVED`, conclui cada
tarefa e replaneja no evento dinâmico. Usa o cliente da issue 06.

**Biblioteca: BehaviorTree.CPP v3**, a que o professor indica (o Groot, citado nas instruções
da entrega, é o editor e monitor dela) e a mesma que o Nav2 usa por dentro
(`config/bt_navegacao.xml`). A árvore fica em `projeto_final_bt/arvores/arvore_tarefa.xml`:
abre no Groot e, com o `arvore_bt` rodando, é acompanhada ao vivo por ele.

**Como está dividida (híbrida):**

| Parte | Onde | O que faz |
|---|---|---|
| Árvore | `projeto_final_bt/arvores/arvore_tarefa.xml` | A ordem das coisas: sequências, fallbacks, retry e a reação ao evento dinâmico |
| Executor da árvore | `arvore_bt` (C++, `projeto_final_bt/src/arvore_bt.cpp`) | Carrega o XML, "ticka" a árvore a cada 0,1 s e publica para o Groot |
| Habilidades | `habilidades_tarefa` (Python, `projeto_final/habilidades.py`) | O que cada folha faz: avaliador (issue 06), plano ótimo, Nav2, faixas e refúgio (issues 04 e 05) |

As duas partes conversam por uma interface do `projeto_final_bt`:
- **ação `/tarefa/habilidade`** (`Habilidade.action`): cada folha de ação manda um objetivo
  com o nome da habilidade (`pedir_navegacao`, `ir_ate_estacao` ...) e fica RUNNING até o
  resultado. Quando a árvore interrompe a folha, o objetivo é cancelado e a habilidade para
  (inclusive o objetivo do Nav2).
- **serviço `/tarefa/condicao`** (`Condicao.srv`): as condições `Prova terminada?`,
  `Plano em dia?` e `Já chegou?`, perguntadas a cada tick.

Por que híbrida: o BehaviorTree.CPP é C++ e o resto do projeto é Python. Assim a decisão fica
na biblioteca do professor e as habilidades continuam sendo o código já testado no Gazebo,
sem reescrever o cliente do avaliador, o plano e o desvio em C++.

```
Prova (Sequence)
├── Missão recebida?        avaliador pronto e /challenge04/mission lida
├── Navegação pronta?       Nav2 ativo e pose do EKF (ou o teleporte)
├── Iniciar prova           /challenge04/start
└── Executar (ReactiveFallback: reavaliado a cada tick)
    ├── Prova terminada?
    ├── Replanejar (ReactiveSequence: só quando o plano não é da fase atual)
    │   ├── NÃO plano em dia? (Inverter)
    │   └── Refazer plano (Sequence)
    │       ├── Consultar tarefas          get_task
    │       ├── Enviar plano               submit_plan (no modo automático, a ordem do avaliador)
    │       └── Confirmar replanejamento   replan_ack, depois do evento dinâmico
    └── Fazer próxima tarefa (Sequence)
        ├── Escolher tarefa            a primeira liberada do plano; espera se não há
        ├── Chegar (Fallback)
        │   ├── Já chegou?             ARRIVED para a estação (2ª tarefa na mesma PACK)
        │   ├── Ir (Sequence)
        │   │   ├── Pedir navegação    navigate; espera NAVIGATION_REQUESTED
        │   │   ├── RetryUntilSuccessful 5x: Preparar nova tentativa -> Ir até a estação (Nav2)
        │   │   └── Esperar ARRIVED
        │   └── Ir ao ponto exato      o Nav2 terminou sem ARRIVED: vai à própria estação
        └── Concluir                   complete; espera TASK_COMPLETED
```

**Decisões:**
- **Fluxo da issue:** navegar, esperar `ARRIVED`, concluir. Quem decide a chegada é o
  avaliador (pose verdadeira), não o "chegou" do Nav2. Se o Nav2 termina e o `ARRIVED` não
  vem em 3 s, o ramo "Ir ao ponto exato" manda o robô à própria estação (e não ao ponto de
  aproximação). Se mesmo assim não vier, a tarefa recomeça com um `navigate` novo.
- **Evento dinâmico com prioridade:** o ramo Replanejar vem antes da tarefa num
  `ReactiveFallback`. Quando chega o `DYNAMIC_CHANGE`, a tarefa em andamento é interrompida
  (o objetivo do Nav2 é cancelado), o plano é refeito da posição atual com as entregas
  redirecionadas e T6/T7, o `replan_ack` é enviado, e a tarefa recomeça pelo plano novo. A
  árvore nunca manda `navigate` para uma estação bloqueada (isso zera os pontos do
  replanejamento).
- **Falhas do Nav2** (o que a issue 05 pediu para a árvore repetir): até 5 tentativas por
  chegada; antes de cada nova tentativa o robô sai da faixa de obstáculos móveis (refúgio) e
  espera 2 s; "chegou" com a pose do EKF a mais de 0,5 m do objetivo conta como falha; parado
  numa faixa (3 s sem sair de 0,25 m, ou 8 s seguidos) cancela; 120 s por estação.
- **Estação numa faixa** (PACK_A): assim que vem o `ARRIVED`, cancela o Nav2 e segue, em vez
  de desacelerar até parar no caminho do carrinho. Esperando o evento dinâmico sem tarefa,
  o robô não fica parado numa faixa.
- **Sem bloquear:** a árvore é "tickada" a cada 0,1 s; as habilidades rodam no
  `habilidades_tarefa`, uma por vez, e os serviços e o objetivo do Nav2 (ação
  `navigate_to_pose`, `navegador.py`) são assíncronos.
- **Os dois modos do `challenge.yaml`** (plano da equipe ou ordem do avaliador) funcionam.
- **Reserva em `py_trees`:** a versão anterior (`arvore_tarefa.py`, mesma árvore) continua
  funcionando até a nova passar nas mesmas rodadas no Gazebo. Enquanto ela existir, as folhas
  das duas versões devem mudar juntas.

### Ver a árvore no Groot

O `arvore_bt` publica a árvore para o **Groot 1** (o que monitora o BehaviorTree.CPP v3),
nas portas 1666 e 1667. No Groot: **Monitor** → `localhost` → **Connect**. Para só ver ou
editar o desenho, abra `projeto_final_bt/arvores/arvore_tarefa.xml` no modo **Editor**. O
Groot não vem com o ROS Humble: é preciso instalá-lo à parte. Sem ele, a árvore aparece no
terminal ao iniciar, e `transicoes:=true` mostra cada mudança de estado dos nós.

### Testar a árvore

**Com teleporte (T1 a T5 e o evento, sem Nav2)**, como a issue pede: as mesmas habilidades,
com `navegacao:=teleporte`, põem o robô em cada estação com `/gazebo/set_entity_state`.

```bash
# T1: arena com sorteio, evento dinâmico e plano da equipe, sem obstáculos
ros2 launch projeto_final arena_teste.launch.py perfil:=arena_tarefa_teleporte.yaml
# T2: só o robô
ros2 launch projeto_final robo.launch.py
# T3: a árvore (habilidades_tarefa + arvore_bt)
ros2 launch projeto_final tarefa_bt.launch.py navegacao:=teleporte
```

**A prova completa, com Nav2** (sorteio, obstáculos móveis, evento dinâmico e plano da equipe):

```bash
# T1: arena como na avaliação oficial
ros2 launch projeto_final arena_teste.launch.py perfil:=arena_tarefa.yaml
# T2: robô + localização + Nav2 + rastreador + RViz
ros2 launch projeto_final navegacao.launch.py
# T3 (opcional): mede a folga até os obstáculos (Ctrl+C mostra o resumo)
ros2 run projeto_final medir_colisoes --ros-args -p use_sim_time:=true
# T4: a árvore (chama o start, planeja e cumpre a missão)
ros2 launch projeto_final tarefa_bt.launch.py
```

No fim, o `habilidades_tarefa` mostra cada tarefa (quando foi concluída e quantos objetivos
foram mandados ao navegador), as recusas e o placar, e o launch fecha.

**Reserva (`py_trees`):** troque o último comando por
`ros2 run projeto_final arvore_tarefa --ros-args -p use_sim_time:=true`
(com `-p navegacao:=teleporte` no teste com teleporte).

Sem simulador, `python3 -m pytest test` roda as duas versões da árvore contra o avaliador do
professor com o Gazebo de mentira: T1 a T5, evento dinâmico no meio da missão, modo automático
com sorteio e falhas de navegação (6 recusas seguidas e um "chegou" falso). Os testes da
versão BehaviorTree.CPP (`test_arvore_bt.py`) precisam do `projeto_final_bt` compilado e rodam
num `ROS_DOMAIN_ID` próprio, para não conversar com uma arena aberta. Os da reserva são
pulados sem o `py_trees`.

Resultados no Gazebo com a versão BehaviorTree.CPP (`tarefa_bt.launch.py`, sorteio novo,
`escala_ruido:=1.0`):

| Rodada | Fim | Tarefas | Recusas | Placar | Tempo | Contatos (`medir_colisoes`) |
|---|---|---|---|---|---|---|
| Teleporte, plano da equipe (`arena_tarefa_teleporte.yaml`) | `COMPLETED` | 7 de 7 | 0 | 29,75 / 30 | 49 s (espera o evento) | - |
| Nav2, plano da equipe, obstáculos (`arena_tarefa.yaml`) | `COMPLETED` | 7 de 7 | 0 | 29,51 / 30 | 99 s | 0 (folga mínima 0,62 m) |

- Nas duas o evento dinâmico bloqueou uma PACK, o novo plano e o `replan_ack` foram aceitos
  (6 de 6 no replanejamento) e a árvore nunca mandou `navigate` para a estação bloqueada.
- Com Nav2, as três entregas (T2, T4 e T7) caíram na mesma PACK e foram feitas com uma
  chegada só. A ida ao RACK_C (T1) precisou de 2 objetivos: o "Retry" da árvore tentou de novo.
- Entre uma tarefa e a próxima há cerca de 2 s a mais que na versão em `py_trees`: a raiz
  recomeça depois de cada tarefa e cada folha é uma ida e volta entre o C++ e o Python. Na
  prova completa isso custa algo como 0,07 ponto de eficiência temporal.

Resultados anteriores, com a versão em `py_trees` (mesmas folhas):

| Rodada | Fim | Tarefas | Recusas | Placar | Tempo |
|---|---|---|---|---|---|
| Teleporte, plano da equipe (`arena_tarefa_teleporte.yaml`) | `COMPLETED` | 7 de 7 | 0 | 29,77 / 30 | 47 s (espera o evento) |
| Nav2, plano da equipe, obstáculos (`arena_tarefa.yaml`) | `COMPLETED` | 7 de 7 | 0 | 29,05 / 30 | 190 s |
| Nav2, modo automático do avaliador, obstáculos | `COMPLETED` | 7 de 7 | 0 | 29,34 / 30 | 133 s |

- Nas três o evento dinâmico bloqueou uma PACK: a árvore interrompeu a ida em andamento,
  enviou o novo plano e o `replan_ack` (6 de 6 no replanejamento) e nunca mandou `navigate`
  para a estação bloqueada. As entregas que caíram na mesma PACK foram feitas com uma
  chegada só.
- Na 3ª rodada o robô ficou parado numa faixa a caminho do RACK_C: a árvore cancelou, foi ao
  refúgio e chegou na 2ª tentativa.
- O que falta para 30 é só a eficiência temporal (3 pontos que caem com o tempo).

**Ponto de atenção (navegação, issue 05):** na 3ª rodada houve 1 contato com o cart_1
(`medir_colisoes`: "robô avançou", a 0,38 m/s, no corredor central, indo do RACK_A ao
RACK_D). Nesse trecho a árvore só tinha mandado um objetivo ao Nav2 e não interferiu. Quem
dirigiu foi o Nav2 com o rastreador. Na 2ª rodada não houve contato (folga mínima de 0,18 m,
com o drum_1). Vale repetir mais rodadas e, se o contato voltar, rever o desvio local.

## Ordem ótima e replanejamento (issue 08)

Os pontos de planejamento (8), sequência (5) e replanejamento (6) dependem disto. Tudo já
está no cliente do avaliador (issue 06) e na árvore (issue 07):

| O que a issue pede | Onde está |
|---|---|
| Menor rota respeitando as dependências | `missao.ordem_otima`: programação dinâmica sobre os subconjuntos de tarefas, com as distâncias em linha reta entre estações, como o avaliador calcula a rota de referência |
| `submit_plan` logo após o `start` | Na árvore, "Replanejar" roda logo depois de "Iniciar prova" (o plano sai menos de 1 s depois do `STARTED`) |
| No `DYNAMIC_CHANGE`, cancelar o destino na PACK bloqueada | "Replanejar" vem antes da tarefa num `ReactiveFallback`: quando o plano deixa de estar em dia, a tarefa em andamento é interrompida e o objetivo do navegador é cancelado |
| Novo plano com T6 e T7 e depois o `replan_ack` | "Refazer plano": `get_task`, `submit_plan` (calculado da posição atual, com as entregas redirecionadas) e `replan_ack` |
| Nunca pedir navegação para a estação bloqueada | A tarefa é escolhida sem as estações bloqueadas, e "Pedir navegação" confere de novo antes de cada `navigate` |

A PACK bloqueada é a PACK_A no modo estático e é sorteada no modo aleatório: a árvore trata
as duas.

**Por que nunca pedir navegação para a estação bloqueada:** o avaliador marca
`blocked_navigation_attempt` no primeiro `navigate` para ela, e isso zera os 6 pontos de
"Replanejamento dinâmico" de vez, mesmo que o novo plano seja aceito depois.

**Teste** (`test/test_replanejamento.py`): o caso mais delicado, o evento chegando **com o
robô a caminho da PACK que vai ser bloqueada**. O Gazebo de mentira dispara o evento no meio
da primeira ida à PACK_A, e o teste confere que a árvore:
- interrompe a ida (a entrega em andamento teve 2 objetivos: o cancelado e o novo);
- faz as entregas na PACK_B (redirecionadas) e termina T1 a T7;
- não recebe nenhuma recusa, nunca pede `navigate` para a PACK_A e ganha os 6 pontos de
  replanejamento e os 5 de sequência.

Roda nas duas versões da árvore (BehaviorTree.CPP e a reserva em `py_trees`).

Com a interrupção desligada (árvore sem o `ReactiveFallback`), o placar ainda teria os 6
pontos: o avaliador apaga o alvo bloqueado e a árvore acaba se corrigindo. Mas o robô
termina a ida inútil e só depois replaneja, e a prova levou o dobro do tempo no teste.
Interromper economiza tempo, e é isso que o teste confere.

Resultados no Gazebo: em todas as rodadas registradas acima (issues 06 e 07), planejamento
8 de 8, sequência 5 de 5 e replanejamento 6 de 6.

## Integração e medição da pontuação (issue 09)

**Um comando para a solução inteira:** `launch/solucao.launch.py` sobe o robô, a localização
(issue 02), o Nav2 com o rastreador de obstáculos (issues 04 e 05) e a árvore da tarefa (issue
07). A arena é do professor e abre antes, em outro terminal.

```bash
# T1: a arena (na avaliação, o arena.launch.py do professor; nos testes, a mesma configuração:)
ros2 launch projeto_final arena_teste.launch.py perfil:=arena_tarefa.yaml
# T2: a solução
ros2 launch projeto_final solucao.launch.py
```

| Argumento | Padrão | O que faz |
|---|---|---|
| `arvore` | `bt` | `bt` (BehaviorTree.CPP) ou `py_trees` (a reserva) |
| `rviz` | `true` | Abre o RViz com o mapa, os costmaps, o caminho e as faixas |
| `groot` | `true` | Publica a árvore para o monitor do Groot |
| `escala_ruido` | `1.0` | Ruído dos sensores (1.0 = o padrão realista do desafio) |
| `fechar_no_fim` | `false` | Fecha tudo quando a prova termina (só com `arvore:=bt`) |

A árvore espera sozinha o Nav2 ficar ativo e a pose do EKF existir antes de chamar o
`/challenge04/start`: não é preciso esperar nada entre os dois terminais.

### Medir várias rodadas

O `medir_rodadas` faz N provas completas seguidas, sem ninguém olhando: abre a arena sem
janela (perfil `arena_tarefa.yaml`: sorteio, obstáculos móveis, evento dinâmico e plano da
equipe), sobe a solução, mede a folga até os obstáculos (o mesmo cálculo do `medir_colisoes`),
espera o fim da prova, anota tudo e fecha. No fim mostra uma tabela em Markdown (pronta para
este README) e grava `rodadas.csv` e a saída de cada launch numa pasta `resultados/rodadas_<data>`.

```bash
cd ~/ros2_ws/src
ros2 run projeto_final medir_rodadas --ros-args -p rodadas:=5
```

- Cada rodada leva de 3 a 5 minutos. **Feche qualquer Gazebo antes:** o script recusa começar
  com um aberto, porque fecha o Gazebo no fim de cada rodada.
- Se a prova não começa em 3 minutos (por exemplo, a falha intermitente em que o controlador
  das rodas não sobe e o frame `odom` não aparece), a rodada é refeita uma vez. Isso é falha ao
  subir a simulação, não da solução, e não entra como prova ruim.
- Outros parâmetros: `-p arvore:=py_trees` (mede a reserva), `-p headless:=false` (mostra o
  Gazebo), `-p pasta:=<pasta>` (onde gravar).
- Ctrl+C interrompe: as rodadas já feitas ficam no CSV.

### Resultados (`medir_rodadas`, 5 rodadas seguidas)

Árvore BehaviorTree.CPP, perfil `arena_tarefa.yaml` (sorteio, obstáculos móveis, evento
dinâmico e plano da equipe), Gazebo sem janela, `escala_ruido:=1.0`:

| Rodada | Semente | Fim | Tarefas | Placar | Tempo | Contatos | Folga mínima (cart_1 / cart_2 / drum_1) |
|---|---|---|---|---|---|---|---|
| 1 | 1242865302 | `COMPLETED` | 7 de 7 | 29,64 / 30 | 72 s | 0 | 1,44 / 0,42 / 2,34 |
| 2 | 2025249450 | `COMPLETED` | 7 de 7 | 29,52 / 30 | 95 s | 1 | 0,00 / 0,83 / 0,48 |
| 3 | 300821149 | `COMPLETED` | 7 de 7 | 29,51 / 30 | 98 s | 0 | 0,14 / 0,66 / 0,80 |
| 4 | 1317134837 | `COMPLETED` | 7 de 7 | 29,64 / 30 | 72 s | 0 | 1,18 / 0,62 / 2,47 |
| 5 | 1212047340 | `COMPLETED` | 7 de 7 | 29,44 / 30 | 112 s | 0 | 0,23 / 0,30 / 0,62 |

Placar: média 29,55, mínimo 29,44, máximo 29,64. Completas: 5 de 5. O que falta para 30 é
quase só a eficiência temporal.

**Problema encontrado: o contato da rodada 2.** O cart_1 bateu no robô **parado** (0,01 m/s,
"obstáculo veio") ao lado da PACK_A, que fica na faixa dele. Pelo log da solução:
1. O robô chegou à PACK_A e, como ela está numa faixa, a árvore cancelou o Nav2 assim que veio
   o `ARRIVED`. Cancelar o objetivo **para o robô ali, dentro da faixa**.
2. Vieram três entregas na mesma PACK (T2, T4 e T7), com cerca de 1,5 s entre uma e outra (a
   sobrecarga de ida e volta entre a árvore em C++ e as habilidades em Python).
3. O robô ficou uns 4 s parado na faixa, e o carrinho chegou entre a T4 e a T7.

O avaliador mantém o `ARRIVED` mesmo que o robô saia da estação, enquanto a próxima tarefa
for na mesma PACK. Então o robô não precisa ficar parado para concluir as entregas.

**Correções depois dessa medição:**
- **Refúgio ao chegar numa estação de faixa:** quando vem o `ARRIVED` numa estação dentro de
  uma faixa, o robô não para mais: segue para o refúgio mais perto fora da faixa
  (`aproximacao.refugio`) e as tarefas da estação são concluídas enquanto ele sai.
  (`habilidades.py` e a reserva `arvore_tarefa.py`.) No fim da prova o robô só para: depois do
  `FINISHED` a nota está fechada, e um objetivo novo ficaria vivo no Nav2 (que seguiria
  tentando, com erros no terminal) depois que a árvore sai.
- **Pergunta "o Nav2 está ativo?" com prazo:** numa medição seguinte, o DDS perdeu a resposta
  do `bt_navigator/get_state`, e a árvore ficou esperando para sempre em "Esperando a
  navegação", com o Nav2 já ativo. Agora o `navegador.py` repete a pergunta se a resposta não
  vier em 2 s (teste `test_navegador_pergunta_de_novo_se_a_resposta_se_perde`).

### Resultados depois das correções (`medir_rodadas`, 5 rodadas seguidas)

Mesma configuração da medição anterior:

| Rodada | Semente | Fim | Tarefas | Placar | Tempo | Contatos | Folga mínima (cart_1 / cart_2 / drum_1) |
|---|---|---|---|---|---|---|---|
| 1 | 859179929 | `COMPLETED` | 7 de 7 | 29,59 / 30 | 82 s | 0 | 0,78 / 0,71 / 0,92 |
| 2 | 909109938 | `COMPLETED` | 7 de 7 | 29,41 / 30 | 119 s | 0 | 0,94 / 0,57 / 3,14 |
| 3 | 1766368091 | `COMPLETED` | 7 de 7 | 29,53 / 30 | 95 s | 0 | 0,34 / 0,92 / 0,61 |
| 4 | 2029219753 | `COMPLETED` | 7 de 7 | 29,61 / 30 | 78 s | 0 | 1,50 / 0,64 / 2,74 |
| 5 | 1983585443 | `COMPLETED` | 7 de 7 | 29,55 / 30 | 90 s | 0 | 0,89 / 0,58 / 0,36 |

Placar: média 29,54, mínimo 29,41, máximo 29,61. Completas: 5 de 5. Contatos: 0. O refúgio
foi usado na PACK_A nas rodadas 3 e 5. Todas as rodadas começaram na primeira tentativa.

**Problemas ainda em aberto:**
- **Robô travado na frente da RACK_D** (1 vez em 12 provas medidas com o `medir_rodadas`, numa medição interrompida
  entre as duas tabelas acima): depois do evento dinâmico, o robô parou a cerca de 1 m da RACK_D,
  na frente do painel oeste da estante, sem conseguir entrar no vão ("Failed to make
  progress", "No valid trajectories"). A árvore repetiu a mesma ida a cada 120 s até o limite
  de 600 s (`TIME_LIMIT`, 21,29 pontos). Como melhorar: quando uma estação não é alcançada,
  passar para outra tarefa liberada e voltar depois, chegando por outro caminho.
- **Falhas intermitentes do DDS ao subir a simulação** (o controlador das rodas não recebe o
  URDF, ou o Nav2 não ativa porque uma resposta de serviço se perdeu): fechar tudo e abrir de
  novo resolve. O `medir_rodadas` refaz sozinho uma rodada que não começa.
