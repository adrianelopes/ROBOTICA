# Mapeia o galpão: robô + slam_toolbox + RViz + rota automática (issue 03).
#
# Escolhas (discutidas na issue 03):
# - A arena deve estar aberta antes, com o arena_mapeamento.launch.py
#   (sem obstáculos móveis).
# - O robô sobe com ekf_global:=false: o ekf_local (rodas + IMU) dá o
#   odom -> chassis e o slam_toolbox fica com o map -> odom.
# - Ruído padrão (escala_ruido 1.0): o mapa sai como o robô de verdade veria.
# - A rota automática (config/rota_mapeamento.yaml) começa alguns segundos
#   depois, quando o SLAM já está de pé; com percurso:=false dá para dirigir
#   na mão com o teleop.
# O mapa NÃO é salvo sozinho: no fim, rode o map_saver_cli (ver README).

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Monta a lista do que sobe no mapeamento.
def generate_launch_description():
    pkg_share = get_package_share_directory('projeto_final')
    config = os.path.join(pkg_share, 'config')

    # Robô com só o EKF local: o map -> odom fica para o SLAM.
    robo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'robo.launch.py')),
        launch_arguments={
            'escala_ruido': LaunchConfiguration('escala_ruido'),
            'ekf_global': 'false',
        }.items(),
    )

    # SLAM: monta o mapa com o /scan e publica map -> odom.
    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        output='screen', parameters=[os.path.join(config, 'slam_toolbox.yaml')],
    )

    # RViz já configurado: mapa, lidar, robô e TF, visto de cima.
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(config, 'mapeamento.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # Rota automática pelo galpão, depois que o SLAM recebeu as primeiras varreduras.
    percurso = TimerAction(period=10.0, actions=[Node(
        package='projeto_final', executable='percurso_teste', name='percurso_teste',
        output='screen', parameters=[os.path.join(config, 'rota_mapeamento.yaml')],
        condition=IfCondition(LaunchConfiguration('percurso')),
    )])

    return LaunchDescription([
        DeclareLaunchArgument(
            'escala_ruido', default_value='1.0',
            description='Ruído dos sensores durante o mapeamento (1.0 = padrão realista)'),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Abre o RViz para ver o mapa crescendo'),
        DeclareLaunchArgument(
            'percurso', default_value='true',
            description='Segue a rota automática; false para dirigir com o teleop'),
        robo,
        slam,
        rviz,
        percurso,
    ])
