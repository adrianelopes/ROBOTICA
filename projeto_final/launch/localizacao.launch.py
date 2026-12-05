# Sobe a localização do robô: prepara IMU e GPS e liga os dois EKFs (issue 02).
#
# Escolha: este launch fica separado do robo.launch.py para cada parte do
# projeto poder ligar só o que precisa. O robo.launch.py já inclui este aqui.
# Com ekf_global:=false sobe só o filtro local (odom -> chassis), deixando o
# map -> odom livre para outro nó, por exemplo o slam_toolbox ao mapear.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Monta a lista de nós da localização.
def generate_launch_description():
    config = os.path.join(get_package_share_directory('projeto_final'), 'config')
    ekf_yaml = os.path.join(config, 'ekf.yaml')
    sensores_yaml = os.path.join(config, 'localizacao.yaml')
    escala_ruido = LaunchConfiguration('escala_ruido')

    # IMU com orientação ruidosa em /imu/data.
    imu_orientacao = Node(
        package='projeto_final', executable='imu_orientacao', name='imu_orientacao',
        output='screen',
        parameters=[sensores_yaml, {'escala_ruido': escala_ruido}],
    )

    # GPS convertido em posição (x, y) no map, em /gps/pose.
    gps_pose = Node(
        package='projeto_final', executable='gps_pose', name='gps_pose',
        output='screen', parameters=[sensores_yaml],
        condition=IfCondition(LaunchConfiguration('ekf_global')),
    )

    # Filtro local: rodas + IMU, publica odom -> chassis e /odometry/filtered.
    ekf_local = Node(
        package='robot_localization', executable='ekf_node', name='ekf_local',
        output='screen', parameters=[ekf_yaml],
        remappings=[('odometry/filtered', '/odometry/filtered')],
    )

    # Filtro global: rodas + IMU + GPS, publica map -> odom e /odometry/global.
    ekf_global = Node(
        package='robot_localization', executable='ekf_node', name='ekf_global',
        output='screen', parameters=[ekf_yaml],
        remappings=[('odometry/filtered', '/odometry/global')],
        condition=IfCondition(LaunchConfiguration('ekf_global')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'escala_ruido', default_value='1.0',
            description='Mesma escala de ruído usada no robô (0 = sem ruído)'),
        DeclareLaunchArgument(
            'ekf_global', default_value='true',
            description='Liga o EKF global com GPS (map -> odom); false para mapear com SLAM'),
        imu_orientacao,
        gps_pose,
        ekf_local,
        ekf_global,
    ])
