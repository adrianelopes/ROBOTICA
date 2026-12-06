# Abre a arena do professor com um perfil de configuração nosso (issues 03 e 04).
#
# Escolha: lemos o challenge.yaml original do warehouse_task_challenge,
# aplicamos por cima as mudanças de um YAML nosso (o "perfil", em config/) e
# abrimos o arena.launch.py dele com esse arquivo combinado (config_file:=).
# Assim respeitamos o "configure pelo YAML" do professor, não editamos o
# repositório dele e ficamos em dia se ele mudar os outros valores.
#
# Perfis:
#   arena_mapeamento.yaml  sem obstáculos móveis, estações fixas (issue 03)
#   arena_navegacao.yaml   sem obstáculos móveis, estações sorteadas (issue 04)
#   arena_obstaculos.yaml  com obstáculos móveis, estações sorteadas (issue 05)
#   arena_tarefa_teleporte.yaml  sem obstáculos, sorteio, evento dinâmico e plano da
#                          equipe: teste do protocolo com teleporte (issues 06 e 07)
#   arena_tarefa.yaml      a prova completa: obstáculos, sorteio, evento e plano (issue 07)
#
# Uso: ros2 launch projeto_final arena_teste.launch.py perfil:=arena_navegacao.yaml

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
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


# Monta o YAML combinado do perfil escolhido e inclui o arena.launch.py do professor.
def _abrir_arena(context):
    desafio = get_package_share_directory('warehouse_task_challenge')
    config_desafio = os.path.join(desafio, 'config')
    perfil = LaunchConfiguration('perfil').perform(context)
    if not os.path.isabs(perfil):
        perfil = os.path.join(get_package_share_directory('projeto_final'), 'config', perfil)

    with open(os.path.join(config_desafio, 'challenge.yaml'), encoding='utf-8') as f:
        config = yaml.safe_load(f)
    with open(perfil, encoding='utf-8') as f:
        mesclar(config, yaml.safe_load(f))

    # O arena.launch.py procura os JSON das estações, da missão e dos obstáculos
    # na pasta do YAML; como o nosso arquivo fica em /tmp, apontamos para a pasta dele.
    missao = config.setdefault('mission', {})
    for chave, padrao in (('stations_file', 'stations.json'), ('mission_file', 'mission.json')):
        missao[chave] = os.path.join(config_desafio, missao.get(chave) or padrao)
    obstaculos = config.setdefault('dynamic_obstacles', {})
    obstaculos['config_file'] = os.path.join(
        config_desafio, obstaculos.get('config_file') or 'dynamic_obstacles.json')

    nome = os.path.splitext(os.path.basename(perfil))[0]
    combinado = os.path.join(tempfile.gettempdir(), f'projeto_final_{nome}.yaml')
    with open(combinado, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, allow_unicode=True, sort_keys=False)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desafio, 'launch', 'arena.launch.py')),
        launch_arguments={'config_file': combinado,
                          'headless': LaunchConfiguration('headless')}.items(),
    )]


# Declara os argumentos e abre a arena.
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('perfil', default_value='arena_navegacao.yaml',
                              description='YAML de config/ com as mudanças na arena'),
        # Vazio = usa o valor do YAML (Gazebo com janela). true = sem janela.
        DeclareLaunchArgument('headless', default_value='',
                              description='true abre o Gazebo sem janela'),
        OpaqueFunction(function=_abrir_arena),
    ])
