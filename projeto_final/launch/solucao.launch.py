# A solução inteira (issue 09): robô, localização, Nav2, rastreador e a árvore da tarefa.
#
# A arena é do professor e abre antes, em outro terminal: na avaliação, o
# arena.launch.py dele com o challenge.yaml; nos testes, o nosso
# arena_teste.launch.py perfil:=arena_tarefa.yaml (mesma configuração da prova).
#
# Escolhas:
# - Reaproveita o navegacao.launch.py (issues 02 a 05) e o tarefa_bt.launch.py
#   (issue 07). A árvore espera sozinha o Nav2 ficar ativo e a pose do EKF existir
#   antes de chamar o /challenge04/start.
# - arvore:=py_trees troca a árvore pela reserva (arvore_tarefa.py), sem mudar mais nada.
# - Por padrão o launch continua aberto depois da prova (RViz com o estado final);
#   fechar_no_fim:=true fecha tudo (o medir_rodadas usa isso).
#
# Uso:
#   ros2 launch projeto_final solucao.launch.py [rviz:=false] [arvore:=py_trees]

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Inclui a navegação e a árvore escolhida.
def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('projeto_final'), 'launch')

    navegacao = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navegacao.launch.py')),
        launch_arguments={'rviz': LaunchConfiguration('rviz'),
                          'escala_ruido': LaunchConfiguration('escala_ruido')}.items(),
    )
    # Árvore no BehaviorTree.CPP (padrão).
    arvore_bt = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'tarefa_bt.launch.py')),
        launch_arguments={'navegacao': 'nav2',
                          'groot': LaunchConfiguration('groot'),
                          'fechar_no_fim': LaunchConfiguration('fechar_no_fim')}.items(),
        condition=LaunchConfigurationEquals('arvore', 'bt'),
    )
    # Reserva: a mesma árvore em py_trees.
    arvore_py_trees = Node(
        package='projeto_final', executable='arvore_tarefa', name='arvore_tarefa',
        output='screen', parameters=[{'use_sim_time': True}],
        condition=LaunchConfigurationEquals('arvore', 'py_trees'),
    )
    return LaunchDescription([
        DeclareLaunchArgument('arvore', default_value='bt',
                              description='bt (BehaviorTree.CPP) ou py_trees (reserva)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Abre o RViz'),
        DeclareLaunchArgument('groot', default_value='true',
                              description='Publica a árvore para o monitor do Groot'),
        DeclareLaunchArgument('escala_ruido', default_value='1.0',
                              description='Ruído dos sensores (1.0 = padrão realista)'),
        DeclareLaunchArgument('fechar_no_fim', default_value='false',
                              description='Fecha tudo quando a prova termina (só árvore bt)'),
        navegacao,
        arvore_bt,
        arvore_py_trees,
    ])
