import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'projeto_final'


# Instala uma pasta inteira (com subpastas) em share/projeto_final, mantendo a estrutura.
# Usada para models/ (robô) e maps/ (mapa do galpão).
def package_files(directory):
    return [
        (os.path.join('share', package_name, path),
         [os.path.join(path, f) for f in files])
        for path, _, files in os.walk(directory) if files
    ]


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ] + package_files('models') + package_files('maps'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fernanda, Renan, Adriane',
    maintainer_email='todos@todo.todo',
    description='Transporte de pacotes no galpão com o robô my_robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cmd_vel_relay = projeto_final.cmd_vel_relay:main',
            'imu_orientacao = projeto_final.imu_orientacao:main',
            'gps_pose = projeto_final.gps_pose:main',
            'erro_pose = projeto_final.erro_pose:main',
            'percurso_teste = projeto_final.percurso_teste:main',
            'conferir_mapa = projeto_final.conferir_mapa:main',
            'mapa_navegacao = projeto_final.mapa_navegacao:main',
            'testar_estacoes = projeto_final.testar_estacoes:main',
            'medir_colisoes = projeto_final.medir_colisoes:main',
            'rastreador_obstaculos = projeto_final.rastreador_obstaculos:main',
            'cliente_avaliador = projeto_final.cliente_avaliador:main',
            'arvore_tarefa = projeto_final.arvore_tarefa:main',
            'habilidades_tarefa = projeto_final.habilidades:main',
            'medir_rodadas = projeto_final.medir_rodadas:main',
        ],
    },
)
