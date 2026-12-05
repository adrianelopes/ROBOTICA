# Insere o robô my_robot na arena do desafio, que já deve estar aberta.
#
# Este launch NÃO abre o Gazebo: quem abre é o arena.launch.py do pacote
# warehouse_task_challenge, em outro terminal. Aqui entram o robô, os
# controladores das rodas, o repasse do /cmd_vel e a localização.
#
# Escolha da issue 02: não existe mais a TF estática world -> odom (ela dizia
# que as rodas nunca erram). A árvore agora é map -> odom -> chassis, com os
# dois EKFs do localizacao.launch.py. Com localizacao:=false o robô volta ao
# modo antigo: só as rodas publicam odom -> chassis e não há map.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


# Monta o robô com os argumentos já resolvidos e devolve os nós.
def _inserir_robo(context):
    pkg_share = get_package_share_directory('projeto_final')
    model_xacro = os.path.join(pkg_share, 'models', 'my_robot', 'model.urdf.xacro')
    arg = {nome: LaunchConfiguration(nome).perform(context) for nome in (
        'robot_name', 'x', 'y', 'yaw', 'escala_ruido', 'ruido_lidar', 'localizacao')}
    com_localizacao = arg['localizacao'].lower() in ('true', '1')

    # Com a localização ligada, quem publica odom -> chassis é o ekf_local, não as rodas.
    robot_description = xacro.process_file(
        model_xacro,
        mappings={
            'escala_ruido': arg['escala_ruido'],
            'ruido_lidar': arg['ruido_lidar'],
            'odom_tf_rodas': 'false' if com_localizacao else 'true',
        }).toxml()

    # Publica as TFs fixas do robô (chassis -> rodas, sensores).
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
    )

    # O nome da entidade tem que ser o mesmo robot_name passado para a arena:
    # é por ele que o avaliador acha o robô em /gazebo/model_states.
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', arg['robot_name'],
            '-x', arg['x'], '-y', arg['y'], '-z', '0.1', '-Y', arg['yaw'],
        ],
    )

    # Os controladores só podem subir depois que o robô existe no Gazebo.
    controladores = [
        Node(package='controller_manager', executable='spawner', arguments=[nome])
        for nome in ('joint_state_broadcaster', 'diff_drive_controller')
    ]
    start_controllers = RegisterEventHandler(
        OnProcessExit(target_action=spawn_entity, on_exit=controladores))

    # Repassa /cmd_vel para o diff_drive_controller.
    cmd_vel_relay = Node(
        package='projeto_final',
        executable='cmd_vel_relay',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    acoes = [robot_state_publisher, spawn_entity, start_controllers, cmd_vel_relay]

    # Localização (IMU, GPS e os dois EKFs), com o mesmo ruído do robô.
    if com_localizacao:
        acoes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'localizacao.launch.py')),
            launch_arguments={
                'escala_ruido': arg['escala_ruido'],
                'ekf_global': LaunchConfiguration('ekf_global').perform(context),
            }.items(),
        ))
    return acoes


# Declara os argumentos do launch e chama a montagem do robô.
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='my_robot',
            description='Nome do modelo no Gazebo (igual ao robot_name da arena)'),
        # A estação HOME do desafio fica em (0, 0). Nascer ali com yaw 0 deixa o
        # odom alinhado com o world no começo.
        DeclareLaunchArgument('x', default_value='0.0', description='Posição inicial x (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Posição inicial y (m)'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0', description='Orientação inicial (rad)'),
        DeclareLaunchArgument(
            'escala_ruido', default_value='1.0',
            description='Multiplica o desvio-padrão do ruído dos sensores (0 = sem ruído)'),
        DeclareLaunchArgument(
            'ruido_lidar', default_value='0.03',
            description='Desvio-padrão do lidar em metros (também multiplicado por escala_ruido)'),
        DeclareLaunchArgument(
            'localizacao', default_value='true',
            description='Liga os EKFs (map -> odom -> chassis); false = só rodas, sem map'),
        DeclareLaunchArgument(
            'ekf_global', default_value='true',
            description='Liga o EKF global com GPS (map -> odom); false para mapear com SLAM'),
        OpaqueFunction(function=_inserir_robo),
    ])
