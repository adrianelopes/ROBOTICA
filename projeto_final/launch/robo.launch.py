"""
Insere o robô my_robot na arena do desafio, que já deve estar aberta.

Este launch NÃO abre o Gazebo: quem abre é o arena.launch.py do pacote
warehouse_task_challenge, em outro terminal. Aqui só entram o robô, os
controladores das rodas e o repasse do /cmd_vel.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _inserir_robo(context):
    pkg_share = get_package_share_directory('projeto_final')
    model_xacro = os.path.join(pkg_share, 'models', 'my_robot', 'model.urdf.xacro')
    arg = {nome: LaunchConfiguration(nome).perform(context) for nome in (
        'robot_name', 'x', 'y', 'yaw', 'escala_ruido', 'ruido_lidar', 'odom_tf_rodas')}

    robot_description = xacro.process_file(
        model_xacro,
        mappings={nome: arg[nome]
                  for nome in ('escala_ruido', 'ruido_lidar', 'odom_tf_rodas')}).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
    )

    # TF estática world -> odom: o odom começa na pose em que o robô nasce.
    # Quando houver localização (map -> odom), usar publicar_world_odom:=false,
    # porque um frame só pode ter um pai.
    tf_world_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_para_odom',
        output='screen',
        arguments=[
            '--x', arg['x'], '--y', arg['y'], '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', arg['yaw'],
            '--frame-id', 'world', '--child-frame-id', 'odom',
        ],
        condition=IfCondition(LaunchConfiguration('publicar_world_odom')),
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

    cmd_vel_relay = Node(
        package='projeto_final',
        executable='cmd_vel_relay',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return [
        robot_state_publisher,
        tf_world_odom,
        spawn_entity,
        start_controllers,
        cmd_vel_relay,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='my_robot',
            description='Nome do modelo no Gazebo (igual ao robot_name da arena)'),
        # A estação HOME do desafio fica em (0, 0).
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
            'publicar_world_odom', default_value='true',
            description='Publica a TF estática world -> odom (use false com localização)'),
        DeclareLaunchArgument(
            'odom_tf_rodas', default_value='true',
            description='O diff_drive_controller publica a TF odom -> chassis'),
        OpaqueFunction(function=_inserir_robo),
    ])
