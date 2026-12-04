"""Conferências do pacote que rodam sem ROS e sem simulador."""

from pathlib import Path
import re
import xml.etree.ElementTree as ET

RAIZ = Path(__file__).resolve().parents[1]


def _ler(caminho):
    return (RAIZ / caminho).read_text(encoding='utf-8')


def test_launch_nao_abre_o_gazebo():
    launch = _ler('launch/robo.launch.py')
    assert 'IncludeLaunchDescription' not in launch
    assert 'gzserver' not in launch


def test_nome_do_robo_igual_ao_documentado_para_a_arena():
    assert "'robot_name', default_value='my_robot'" in _ler('launch/robo.launch.py')
    assert 'arena.launch.py robot_name:=my_robot' in _ler('README.md')


def test_modelo_so_aponta_para_arquivos_deste_pacote():
    modelo = _ler('models/my_robot/model.urdf.xacro')
    assert set(re.findall(r'\$\(find (\w+)\)', modelo)) == {'projeto_final'}
    for caminho in re.findall(r'\$\(find projeto_final\)/([\w./]+)', modelo):
        assert (RAIZ / caminho).is_file(), caminho


def test_arquivos_xml_validos():
    for caminho in ('package.xml', 'models/my_robot/model.urdf.xacro',
                    'models/my_robot/sensores.xacro'):
        ET.parse(RAIZ / caminho)
