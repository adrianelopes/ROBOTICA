# Abre a arena do professor no perfil de mapeamento (issue 03).
#
# Escolha: lemos o challenge.yaml original do warehouse_task_challenge,
# aplicamos por cima as mudanças do nosso config/arena_mapeamento.yaml e
# abrimos o arena.launch.py dele com esse arquivo combinado (config_file:=).
# Assim respeitamos o "configure pelo YAML" do professor, não editamos o
# repositório dele e ficamos em dia se ele mudar os outros valores.

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


# Junta dois dicionários: o que está em "mudancas" substitui o que está em "base".
def mesclar(base, mudancas):
    for chave, valor in mudancas.items():
        if isinstance(valor, dict) and isinstance(base.get(chave), dict):
            mesclar(base[chave], valor)
        else:
            base[chave] = valor
    return base


# Monta o YAML combinado e inclui o arena.launch.py do professor.
def generate_launch_description():
    desafio = get_package_share_directory('warehouse_task_challenge')
    config_desafio = os.path.join(desafio, 'config')
    nosso = os.path.join(
        get_package_share_directory('projeto_final'), 'config', 'arena_mapeamento.yaml')

    with open(os.path.join(config_desafio, 'challenge.yaml'), encoding='utf-8') as f:
        config = yaml.safe_load(f)
    with open(nosso, encoding='utf-8') as f:
        mesclar(config, yaml.safe_load(f))

    # O arena.launch.py procura os JSON das estações e da missão na pasta do
    # YAML; como o nosso arquivo fica em /tmp, apontamos para a pasta dele.
    missao = config.setdefault('mission', {})
    for chave, padrao in (('stations_file', 'stations.json'), ('mission_file', 'mission.json')):
        missao[chave] = os.path.join(config_desafio, missao.get(chave) or padrao)

    combinado = os.path.join(tempfile.gettempdir(), 'projeto_final_arena_mapeamento.yaml')
    with open(combinado, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, allow_unicode=True, sort_keys=False)

    return LaunchDescription([
        # Vazio = usa o valor do YAML (Gazebo com janela). true = sem janela.
        DeclareLaunchArgument('headless', default_value='',
                              description='true abre o Gazebo sem janela'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desafio, 'launch', 'arena.launch.py')),
            launch_arguments={'config_file': combinado,
                              'headless': LaunchConfiguration('headless')}.items(),
        ),
    ])
