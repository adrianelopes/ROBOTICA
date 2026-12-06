# Abre a arena do professor no perfil de mapeamento (issue 03).
#
# Atalho para: ros2 launch projeto_final arena_teste.launch.py perfil:=arena_mapeamento.yaml
# A junção do challenge.yaml do professor com o nosso config/arena_mapeamento.yaml
# fica no arena_teste.launch.py (issue 04), usado também pela navegação.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


# Inclui o arena_teste.launch.py com o perfil de mapeamento.
def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('projeto_final'), 'launch')
    return LaunchDescription([
        # Vazio = usa o valor do YAML (Gazebo com janela). true = sem janela.
        DeclareLaunchArgument('headless', default_value='',
                              description='true abre o Gazebo sem janela'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'arena_teste.launch.py')),
            launch_arguments={'perfil': 'arena_mapeamento.yaml',
                              'headless': LaunchConfiguration('headless')}.items(),
        ),
    ])
