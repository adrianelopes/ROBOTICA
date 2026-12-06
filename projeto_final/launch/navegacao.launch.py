# Sobe o robô com localização e o Nav2 no galpão (issue 04).
#
# A arena deve estar aberta antes (arena_teste.launch.py ou o arena.launch.py
# do professor). Este launch NÃO abre o Gazebo.
#
# Escolhas:
# - Robô com os dois EKFs da issue 02: map -> odom (ekf_global) e
#   odom -> chassis (ekf_local). Por isso não há AMCL: subimos só o
#   map_server e a parte de navegação do nav2_bringup (navigation_launch.py).
# - Mapa de navegação maps/galpao_nav (gerado pelo mapa_navegacao a partir do
#   mapa do SLAM), com os painéis das estantes desenhados.
# - Parâmetros em config/nav2.yaml e árvore em config/bt_navegacao.xml.
# - Obstáculos móveis (issue 05): o rastreador_obstaculos acompanha pelo lidar o
#   que não está no mapa e publica onde cada obstáculo móvel vai estar; a camada
#   previsao_layer dos dois costmaps marca essas posições. Ele também publica as
#   faixas por onde eles passam (custo no costmap global, via KeepoutFilter) e o
#   scan sem eles para a camada de obstáculos do costmap global.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


# Monta a lista do que sobe na navegação.
def generate_launch_description():
    pkg_share = get_package_share_directory('projeto_final')
    config = os.path.join(pkg_share, 'config')
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')

    # Põe os caminhos completos do mapa e da árvore no nav2.yaml.
    parametros = RewrittenYaml(
        source_file=os.path.join(config, 'nav2.yaml'),
        param_rewrites={
            'yaml_filename': LaunchConfiguration('mapa'),
            'default_nav_to_pose_bt_xml': os.path.join(config, 'bt_navegacao.xml'),
        },
        convert_types=True)

    # Robô na arena, com os dois EKFs (map -> odom -> chassis).
    robo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'robo.launch.py')),
        launch_arguments={'escala_ruido': LaunchConfiguration('escala_ruido'),
                          'ekf_global': 'true'}.items(),
    )

    # Mapa de navegação em /map, ligado pelo seu próprio lifecycle manager.
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        output='screen', parameters=[parametros],
    )
    # Informação do filtro das faixas de obstáculos móveis (issue 05): aponta o
    # KeepoutFilter do costmap global para a máscara do rastreador_obstaculos.
    filtro_faixas = Node(
        package='nav2_map_server', executable='costmap_filter_info_server',
        name='filtro_faixas', output='screen', parameters=[parametros],
    )
    gerente_mapa = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_mapa', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['map_server', 'filtro_faixas']}],
    )

    # Nav2 (planejador, controlador, recuperação, árvore e velocity_smoother).
    # Espera alguns segundos para o robô e as TFs já existirem.
    nav2 = TimerAction(period=5.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                          'params_file': parametros}.items(),
    )])

    # Rastreador de obstáculos móveis (só lidar), com o mesmo mapa do Nav2.
    rastreador = Node(
        package='projeto_final', executable='rastreador_obstaculos',
        name='rastreador_obstaculos', output='screen',
        parameters=[{'use_sim_time': True, 'mapa': LaunchConfiguration('mapa'),
                     'prever': ParameterValue(LaunchConfiguration('rastreador'),
                                              value_type=bool)}],
    )

    # RViz com mapa, costmaps, caminho e lidar; o objetivo pode ser dado com "2D Goal Pose".
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(config, 'navegacao.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mapa', default_value=os.path.join(pkg_share, 'maps', 'galpao_nav.yaml'),
            description='Mapa de navegação (.yaml)'),
        DeclareLaunchArgument(
            'escala_ruido', default_value='1.0',
            description='Ruído dos sensores (1.0 = padrão realista)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Abre o RViz'),
        DeclareLaunchArgument('rastreador', default_value='true',
                              description='Prevê os obstáculos móveis no costmap (issue 05); '
                                          'false só repassa o /scan, para comparar'),
        robo,
        map_server,
        filtro_faixas,
        gerente_mapa,
        nav2,
        rastreador,
        rviz,
    ])
