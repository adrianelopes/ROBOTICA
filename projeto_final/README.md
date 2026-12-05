# Projeto final: transporte de pacotes no galpão

Pacote ROS 2 Humble `projeto_final` (Gazebo Classic 11) para o desafio
[warehouse_task_challenge](https://github.com/davihdsantos/warehouse_task_challenge).

O pacote coloca o robô `my_robot` na arena (issue 01), o localiza no galpão (issue 02) e
traz o mapa do galpão para o Nav2 (issue 03).

## Preparação (uma vez)

Baixar o mundo do galpão e o desafio:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge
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
ros2 launch warehouse_task_challenge arena.launch.py robot_name:=my_robot
```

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
| `robot_name` | `my_robot` | Nome do modelo; igual ao da arena |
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

Resultado com `escala_ruido:=1.0` (2 voltas, cerca de 2 minutos):

| Estimativa | Erro médio | Erro máximo | 1ª volta | 2ª volta |
|---|---:|---:|---:|---:|
| Só rodas (`/odom`) | 0,14 m | 0,21 m | 0,14 m | 0,15 m |
| EKF local (rodas + IMU) | 0,12 m | 0,19 m | 0,12 m | 0,13 m |
| **EKF global (+ GPS)** | **0,07 m** | **0,17 m** | 0,07 m | 0,08 m |

O erro do EKF global não cresce de uma volta para a outra e fica bem abaixo da tolerância de
chegada do desafio (0,65 m).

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
- **Alinhado ao `world`:** o SLAM põe a origem do `map` onde o robô começa; o robô nasce em
  HOME (0, 0) com yaw 0, então `map` = `world`. Conferido com o `conferir_mapa` e com o
  `erro_pose` (ver abaixo).
- **Rota automática** (`config/rota_mapeamento.yaml`): qualquer pessoa gera o mesmo mapa.
  Passa pelos corredores nos dois sentidos (o lidar só vê 180° à frente) e volta a HOME para
  o SLAM fechar o laço.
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
# T3: salva maps/galpao.pgm e maps/galpao.yaml
cd ~/ros2_ws/src/ROBOTICA/projeto_final/maps
ros2 run nav2_map_server map_saver_cli -f galpao --ros-args -p use_sim_time:=true
```

Depois recompile (`colcon build --symlink-install --packages-select projeto_final`).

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

```bash
ros2 run projeto_final conferir_mapa       # desenha as estações sobre o mapa: mapa_estacoes.png
```

Cada estação deve cair numa área livre (círculo azul), no lugar certo do galpão. O teste
automático `test_estacoes_livres_no_mapa` faz a mesma conferência.

Resultado do mapa salvo (rota automática, `escala_ruido:=1.0`, cerca de 4 minutos):

| Conferência | Resultado |
|---|---|
| Estações em área livre (`conferir_mapa`) | 8 de 8 |
| Erro da pose do SLAM (`map`) em relação ao `world` (`erro_pose`) | médio 0,07 m, máximo 0,44 m, final 0,11 m |
| Erro do EKF local, para comparar | médio 0,12 m, máximo 0,22 m |

**Atenção para a issue 04:** as estantes da direita aparecem no mapa só pelos pés (linhas
tracejadas), porque o lidar fica abaixo das prateleiras. RACK_B, RACK_C e RACK_D ficam no
corredor entre esses pés. O Nav2 vai enxergar passagens por baixo das estantes; pode ser
preciso marcá-las como ocupadas no mapa ou numa zona proibida.

**Cuidados ao refazer:** rode o mapeamento com o computador livre (sem outra simulação
aberta). Com CPU de sobra o SLAM acompanha o robô; sobrecarregado, ele descarta
varreduras ("queue is full") e o mapa sai torto.
