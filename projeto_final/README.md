# Projeto final: transporte de pacotes no galpão

Pacote ROS 2 Humble `projeto_final` (Gazebo Classic 11) para o desafio
[warehouse_task_challenge](https://github.com/davihdsantos/warehouse_task_challenge).

O pacote coloca o robô `my_robot` na arena (issue 01), o localiza no galpão (issue 02),
traz o mapa do galpão (issue 03) e navega até as estações com o Nav2 (issue 04).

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

Coloque a pasta `projeto_final` em `~/ros2_ws/src` e compile:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/projeto_final --ignore-src -r -y
colcon build --base-paths src/aws-robomaker-small-warehouse-world src/warehouse_task_challenge src/projeto_final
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

Terminal 2, robô (insere o robô na arena já aberta e liga a localização):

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
manda o Nav2 ao ponto de aproximação de cada uma. A distância final é medida até a
**estação** (como faz o avaliador), pela pose verdadeira do Gazebo. Uma estação só conta como "ok" se o
Nav2 concluir e a distância real ficar abaixo de 0,65 m; depois de 120 s de simulação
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
