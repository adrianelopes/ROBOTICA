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
# Regra do professor: a arena é configurada só pelo challenge.yaml, sem
# parâmetros na linha de comando (issue 04 tirou o robot_name:= do README).
def test_nome_do_robo_igual_ao_da_arena():
    assert "'robot_name', default_value='my_robot'" in _ler('launch/robo.launch.py')
    assert 'robot_name:=' not in _ler('README.md')
    # Se o pacote do professor estiver instalado, confere o challenge.yaml dele.
    import pytest
    try:
        from ament_index_python.packages import get_package_share_directory
        desafio = Path(get_package_share_directory('warehouse_task_challenge'))
    except (ImportError, LookupError):
        pytest.skip('warehouse_task_challenge não instalado')
    import yaml
    config = yaml.safe_load((desafio / 'config' / 'challenge.yaml').read_text(encoding='utf-8'))
    assert config['challenge']['robot_name'] == 'my_robot'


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


# As rodas ficam no meio do chassis (x = 0): assim o robô gira em volta da origem
# do chassis, que é o frame base do diff_drive_controller, dos EKFs e do Nav2.
# Com as rodas em x = 0.1, o chassis andava 0.2 m a cada meia volta parado e a
# odometria não percebia (medido no Gazebo).
def test_rodas_no_centro_do_chassis():
    # Só as juntas do URDF (com type); o bloco <ros2_control> repete os nomes.
    juntas = {j.get('name'): j for j in ET.parse(
        RAIZ / 'models/my_robot/model.urdf.xacro').getroot().iter('joint') if j.get('type')}
    for nome in ('left_wheel_hinge', 'right_wheel_hinge'):
        x, y, _ = map(float, juntas[nome].find('origin').get('xyz').split())
        assert x == 0.0, nome
        assert abs(y) == 0.13, nome  # wheel_separation 0.26 do controllers.yaml


# O gazebo_ros2_control passa o URDF inteiro como "--param robot_description:=...",
# e o ROS lê esse valor como YAML. Um comentário com ": " quebra a leitura (o
# controller_manager não sobe e o robô não anda) e um " #" cortaria o URDF.
# Aqui o URDF gerado precisa voltar do YAML igualzinho.
def test_urdf_sobrevive_ao_parametro_do_gazebo():
    import pytest
    import yaml
    try:
        import xacro
        urdf = xacro.process_file(
            str(RAIZ / 'models/my_robot/model.urdf.xacro'),
            mappings={'odom_tf_rodas': 'false'}).toxml()
    except Exception as erro:  # sem ROS ou sem o pacote instalado
        pytest.skip(f'xacro indisponível: {erro}')
    # O YAML junta as quebras de linha em espaços (inofensivo); o resto tem que ficar igual.
    lido = yaml.safe_load(urdf)
    assert isinstance(lido, str) and lido.split() == urdf.split()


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
    # O arena_mapeamento usa o arena_teste (issue 04) com este perfil.
    assert "'perfil': 'arena_mapeamento.yaml'" in _ler('launch/arena_mapeamento.launch.py')
    assert "'config_file': combinado" in _ler('launch/arena_teste.launch.py')
    # E o mapeamento deixa o map -> odom para o SLAM.
    assert "'ekf_global': 'false'" in _ler('launch/mapeamento.launch.py')


# ---------------- Issue 04: navegação ----------------

# Teste da navegação: sem obstáculos, estações sorteadas e sem evento, tudo pelo YAML.
def test_arena_de_navegacao_sorteada_sem_obstaculos():
    arena = _yaml('config/arena_navegacao.yaml')
    assert arena['dynamic_obstacles']['enabled'] is False
    assert arena['mission']['randomize'] is True
    assert arena['dynamic_event']['enabled'] is False


# Parâmetros pedidos na issue: frame chassis, footprint, /scan, ré só curta, chegada < 0,65 m.
def test_parametros_do_nav2():
    nav2 = _yaml('config/nav2.yaml')
    texto = _ler('config/nav2.yaml')
    assert 'base_link' not in texto
    assert texto.count('robot_base_frame: chassis') == 4  # bt, 2 costmaps, behaviors
    controle = nav2['controller_server']['ros__parameters']
    dwb = controle['FollowPath']
    assert dwb['plugin'] == 'dwb_core::DWBLocalPlanner'
    # Lidar só na frente: ré só lenta, e o PreferForward a deixa como exceção.
    assert -0.10 <= dwb['min_vel_x'] <= 0.0
    assert 'PreferForward' in dwb['critics']
    assert controle['general_goal_checker']['xy_goal_tolerance'] < 0.65
    assert nav2['velocity_smoother']['ros__parameters']['min_velocity'][0] >= -0.10
    for nome in ('local_costmap', 'global_costmap'):
        costmap = nav2[nome][nome]['ros__parameters']
        assert 'footprint' in costmap and 'robot_radius' not in costmap
        assert costmap['obstacle_layer']['scan']['topic'] == '/scan'


# Robô retangular: o DWB confere o footprint inteiro (o BaseObstacle só olha o centro
# e deixou a frente bater num painel) e dá peso à distância dos obstáculos (com 0,02 o
# robô raspava no painel ao girar e travava).
def test_dwb_confere_o_footprint_inteiro():
    nav2 = _yaml('config/nav2.yaml')
    dwb = nav2['controller_server']['ros__parameters']['FollowPath']
    assert 'ObstacleFootprint' in dwb['critics'] and 'BaseObstacle' not in dwb['critics']
    assert dwb['ObstacleFootprint.scale'] > 0.02  # acima do original
    # O mapa no costmap local engordava os painéis com o erro do EKF.
    local = nav2['local_costmap']['local_costmap']['ros__parameters']
    assert 'static_layer' not in local['plugins']


# A árvore de navegação é a padrão do Nav2 com a ré encurtada (robô cego atrás).
def test_arvore_com_re_curta():
    arvore = ET.parse(RAIZ / 'config' / 'bt_navegacao.xml')
    re_ = arvore.getroot().find('.//BackUp')
    assert float(re_.get('backup_dist')) <= 0.15
    assert 'bt_navegacao.xml' in _ler('launch/navegacao.launch.py')


# O Nav2 sobe sem AMCL: a localização é a dos EKFs da issue 02.
def test_navegacao_sem_amcl_com_ekf_global():
    launch = _ler('launch/navegacao.launch.py')
    assert 'amcl' not in launch.lower().replace('sem amcl', '').replace('não há amcl', '')
    assert "'ekf_global': 'true'" in launch
    assert 'galpao_nav.yaml' in launch


# O mapa de navegação tem a mesma grade do mapa do SLAM (continua alinhado ao world).
def test_mapa_de_navegacao_alinhado():
    slam = _yaml('maps/galpao.yaml')
    nav = _yaml('maps/galpao_nav.yaml')
    assert (RAIZ / 'maps' / nav['image']).is_file()
    assert nav['resolution'] == slam['resolution']
    assert nav['origin'] == slam['origin']


# Pior caso do sorteio do professor: cada estação deslocada 0,25 m ainda tem ponto
# de aproximação (lugar onde o robô chega e consegue girar).
def test_estacoes_alcancaveis_com_sorteio():
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.conferir_mapa import carregar_mapa, resiste_ao_sorteio
    mapa, resolucao, origem = carregar_mapa(str(RAIZ / 'maps' / 'galpao_nav.yaml'))
    falhas = [nome for nome, (x, y) in ESTACOES.items()
              if nome != 'HOME' and not resiste_ao_sorteio(mapa, x, y, resolucao, origem)]
    assert not falhas, f'Estações que o sorteio pode tornar inalcançáveis: {falhas}'


# Os painéis das estantes estão desenhados como ocupados no mapa de navegação.
def test_paineis_das_estantes_no_mapa():
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.conferir_mapa import carregar_mapa, mundo_para_pixel
    mapa, resolucao, origem = carregar_mapa(str(RAIZ / 'maps' / 'galpao_nav.yaml'))
    # Painel oeste da ShelfD_01_001 (x = 4,73 - 1,93; y = -1,24), de ponta a ponta.
    for y in (-1.6, -1.24, -0.9):
        coluna, linha = mundo_para_pixel(2.80, y, resolucao, origem, mapa.size[1])
        assert mapa.getpixel((coluna, linha)) == 0, y


# Estação sorteada colada num painel (x = 3,0): o objetivo do Nav2 sai até 0,20 m dali,
# para um ponto com folga para girar. Estação com folga: o objetivo é ela mesma.
def test_ponto_de_aproximacao():
    import math
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.aproximacao import (DESLOCAMENTO_MAX, ponto_de_aproximacao,
                                           tem_folga)
    from projeto_final.conferir_mapa import carregar_mapa
    mapa, resolucao, origem = carregar_mapa(str(RAIZ / 'maps' / 'galpao_nav.yaml'))
    assert ponto_de_aproximacao(mapa, 3.25, -1.24, resolucao, origem) == (3.25, -1.24)
    assert not tem_folga(mapa, 3.0, -1.24, resolucao, origem)
    x, y = ponto_de_aproximacao(mapa, 3.0, -1.24, resolucao, origem)
    assert math.hypot(x - 3.0, y + 1.24) <= DESLOCAMENTO_MAX + 1e-9
    assert tem_folga(mapa, x, y, resolucao, origem)
    # Margem do avaliador: deslocamento + tolerância do Nav2 + erro máximo do EKF (0,17 m).
    nav2 = _yaml('config/nav2.yaml')
    tolerancia = nav2['controller_server']['ros__parameters'][
        'general_goal_checker']['xy_goal_tolerance']
    assert DESLOCAMENTO_MAX + tolerancia + 0.17 < 0.65
