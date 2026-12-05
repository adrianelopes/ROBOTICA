# Conferências do pacote que rodam sem ROS e sem simulador.

from pathlib import Path
import re
import xml.etree.ElementTree as ET

# Pasta do pacote (um nível acima de test/).
RAIZ = Path(__file__).resolve().parents[1]


# Lê um arquivo de texto do pacote.
def _ler(caminho):
    return (RAIZ / caminho).read_text(encoding='utf-8')


# ---------------- Issue 01: robô na arena ----------------

# O launch do robô só insere o robô: o Gazebo é aberto pela arena do professor.
def test_launch_nao_abre_o_gazebo():
    launch = _ler('launch/robo.launch.py')
    # Pode incluir o localizacao.launch.py, mas nunca os launches do Gazebo.
    assert 'gzserver' not in launch
    assert 'gzclient' not in launch
    assert "get_package_share_directory('gazebo_ros')" not in launch


# O nome do modelo no Gazebo é o mesmo que a arena usa para achar o robô.
def test_nome_do_robo_igual_ao_documentado_para_a_arena():
    assert "'robot_name', default_value='my_robot'" in _ler('launch/robo.launch.py')
    assert 'arena.launch.py robot_name:=my_robot' in _ler('README.md')


# O modelo não depende de outros pacotes, e os arquivos que ele cita existem.
def test_modelo_so_aponta_para_arquivos_deste_pacote():
    modelo = _ler('models/my_robot/model.urdf.xacro')
    assert set(re.findall(r'\$\(find (\w+)\)', modelo)) == {'projeto_final'}
    for caminho in re.findall(r'\$\(find projeto_final\)/([\w./]+)', modelo):
        assert (RAIZ / caminho).is_file(), caminho


# package.xml e os xacro são XML bem formados.
def test_arquivos_xml_validos():
    for caminho in ('package.xml', 'models/my_robot/model.urdf.xacro',
                    'models/my_robot/sensores.xacro'):
        ET.parse(RAIZ / caminho)


# ---------------- Issue 02: localização ----------------

# Lê um YAML do pacote.
def _yaml(caminho):
    import yaml
    return yaml.safe_load(_ler(caminho))


# A TF estática world -> odom foi removida: o odom não pode ter dois pais.
def test_sem_tf_estatica_world_odom():
    launch = _ler('launch/robo.launch.py')
    assert 'static_transform_publisher' not in launch
    assert "'--child-frame-id', 'odom'" not in launch


# Cada ligação da árvore tem um dono só: ekf_local (odom -> chassis) e ekf_global (map -> odom).
def test_cada_tf_tem_um_dono():
    ekf = _yaml('config/ekf.yaml')
    local = ekf['ekf_local']['ros__parameters']
    glob = ekf['ekf_global']['ros__parameters']
    assert local['publish_tf'] and local['world_frame'] == 'odom'
    assert glob['publish_tf'] and glob['world_frame'] == 'map'
    for p in (local, glob):
        assert (p['map_frame'], p['odom_frame'], p['base_link_frame']) == (
            'map', 'odom', 'chassis')
    # O GPS só entra no global; senão o odom daria saltos.
    assert not any(chave.startswith('pose') for chave in local)
    assert glob['pose0'] == '/gps/pose'
    # E as rodas deixam de publicar a TF quando a localização está ligada.
    sem_tf = _yaml('config/controllers_sem_tf_odom.yaml')
    assert sem_tf['diff_drive_controller']['ros__parameters']['enable_odom_tf'] is False
    assert "'false' if com_localizacao else 'true'" in _ler('launch/robo.launch.py')


# Com a origem em (0, 0), um ponto 1 m a leste e 2 m ao norte vira (1, 2) em metros.
# (Tolerância de 2%: a conta de "metros por grau" aqui é de uma Terra redonda.)
def test_conversao_gps_com_origem_fixa():
    import math
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.geodesia import ConversorGps
    conversor = ConversorGps(0.0, 0.0, 0.0)
    graus_por_metro = math.degrees(1.0 / 6378137.0)
    leste, norte, _ = conversor.para_enu(2 * graus_por_metro, 1 * graus_por_metro, 0.0)
    assert abs(leste - 1.0) < 0.02 and abs(norte - 2.0) < 0.04


# A pasta do mapa (issue 03) já é instalada pelo setup.py.
def test_pasta_maps_instalada():
    assert "package_files('maps')" in _ler('setup.py')
    assert (RAIZ / 'maps').is_dir()


# ---------------- Issue 03: mapa ----------------

# Estações do stations.json do desafio (frame world), copiadas para o teste
# não depender do pacote do professor.
ESTACOES = {
    'HOME': (0.0, 0.0), 'RACK_A': (-3.9, -0.96), 'RACK_B': (3.25, -1.24),
    'RACK_C': (3.25, -6.75), 'RACK_D': (3.25, -8.665), 'PACK_A': (0.0, -3.0),
    'PACK_B': (1.5, -7.6), 'AUDIT': (0.8, -0.8),
}


# O mapa salvo está no pacote, na pasta instalada pelo setup.py.
def test_mapa_salvo_no_pacote():
    info = _yaml('maps/galpao.yaml')
    assert (RAIZ / 'maps' / info['image']).is_file()
    assert info['resolution'] == 0.05


# Abre o mapa salvo com as funções do conferir_mapa.
def _mapa():
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final import conferir_mapa
    return conferir_mapa, conferir_mapa.carregar_mapa(str(RAIZ / 'maps' / 'galpao.yaml'))


# Mapa alinhado ao world: os painéis das estantes caem onde o mundo diz.
def test_mapa_alinhado_ao_world():
    conferir_mapa, (mapa, resolucao, origem) = _mapa()
    alinhado, paineis, vaos, _ = conferir_mapa.conferir_alinhamento(mapa, resolucao, origem)
    assert alinhado, f'Mapa desalinhado: painéis {paineis:.0%}, vãos {vaos:.0%}'


# A conferência pega um mapa deslocado 0,3 m para qualquer lado.
def test_conferencia_pega_mapa_deslocado():
    conferir_mapa, (mapa, resolucao, origem) = _mapa()
    for dx, dy in ((0.3, 0.0), (-0.3, 0.0), (0.0, 0.3), (0.0, -0.3)):
        deslocada = [origem[0] + dx, origem[1] + dy]
        assert not conferir_mapa.conferir_alinhamento(mapa, resolucao, deslocada)[0], (
            f'deslocamento ({dx}, {dy}) não foi detectado')


# O robô consegue parar em cada estação: as do piso aberto caem em área livre e
# as que ficam embaixo das estantes têm um lugar livre a até 0,65 m (tolerância do desafio).
def test_estacoes_livres_no_mapa():
    conferir_mapa, (mapa, resolucao, origem) = _mapa()
    bloqueadas = [nome for nome, (x, y) in ESTACOES.items()
                  if not conferir_mapa.conferir_estacao(mapa, resolucao, origem, nome, x, y)[0]]
    assert not bloqueadas, f'Estações fora da área livre do mapa: {bloqueadas}'


# A arena de mapeamento tira os obstáculos móveis pelo YAML, como pede o professor.
def test_arena_de_mapeamento_sem_obstaculos():
    arena = _yaml('config/arena_mapeamento.yaml')
    assert arena['simulation']['mapping_mode'] is True
    assert "'config_file': combinado" in _ler('launch/arena_mapeamento.launch.py')
    # E o mapeamento deixa o map -> odom para o SLAM.
    assert "'ekf_global': 'false'" in _ler('launch/mapeamento.launch.py')
