# Sobe a árvore de comportamentos da tarefa (issue 07) no BehaviorTree.CPP.
#
# Dois nós:
# - habilidades_tarefa (Python, projeto_final/habilidades.py): faz o que cada
#   folha pede (avaliador, plano, Nav2, faixas e refúgio);
# - arvore_bt (C++, pacote projeto_final_bt): executa a árvore de
#   arvores/arvore_tarefa.xml e, com groot:=true, publica para o Groot.
#
# A arena e (com navegacao:=nav2) o navegacao.launch.py devem estar abertos antes.
# Com navegacao:=teleporte basta a arena e o robo.launch.py: o robô vai às
# estações por /gazebo/set_entity_state (teste sem Nav2, como a issue 07 pede).
#
# Uso: ros2 launch projeto_final tarefa_bt.launch.py [navegacao:=teleporte] [groot:=false]
# (fechar_no_fim:=false deixa o launch aberto depois da prova; o solucao.launch.py usa isso)

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Os dois nós; quando as habilidades terminam (fim da prova), o launch fecha
# (se fechar_no_fim for true).
def generate_launch_description():
    habilidades = Node(
        package='projeto_final', executable='habilidades_tarefa', name='habilidades_tarefa',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'navegacao': LaunchConfiguration('navegacao'),
                     'iniciar_prova': ParameterValue(LaunchConfiguration('iniciar_prova'),
                                                     value_type=bool)}],
    )
    arvore = Node(
        package='projeto_final_bt', executable='arvore_bt', name='arvore_bt',
        output='screen',
        parameters=[{'groot': ParameterValue(LaunchConfiguration('groot'), value_type=bool),
                     'mostrar_transicoes': ParameterValue(LaunchConfiguration('transicoes'),
                                                          value_type=bool)}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('navegacao', default_value='nav2',
                              description='nav2 (prova) ou teleporte (teste sem Nav2)'),
        DeclareLaunchArgument('iniciar_prova', default_value='true',
                              description='true: a árvore chama /challenge04/start'),
        DeclareLaunchArgument('groot', default_value='true',
                              description='Publica a árvore para o monitor do Groot'),
        DeclareLaunchArgument('transicoes', default_value='false',
                              description='Mostra cada mudança de estado dos nós da árvore'),
        DeclareLaunchArgument('fechar_no_fim', default_value='true',
                              description='Fecha o launch quando a prova termina'),
        habilidades,
        arvore,
        RegisterEventHandler(OnProcessExit(
            target_action=habilidades, on_exit=[EmitEvent(event=Shutdown())]),
            condition=IfCondition(LaunchConfiguration('fechar_no_fim'))),
    ])
