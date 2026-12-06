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
    # O local desvia com o /scan bruto; o global usa o scan sem os obstáculos móveis
    # (issue 05) e os vê pela previsão, com as faixas de custo no filtro.
    assert nav2['local_costmap']['local_costmap']['ros__parameters'][
        'obstacle_layer']['scan']['topic'] == '/scan'
    glob = nav2['global_costmap']['global_costmap']['ros__parameters']
    assert glob['obstacle_layer']['scan']['topic'] == '/obstaculos_moveis/scan_fixo'
    assert 'previsao_layer' in glob['plugins'] and glob['filters'] == ['faixas_filter']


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


# Folga entre o robô e os obstáculos do professor (medir_colisoes, issue 05).
def test_folga_robo_obstaculos():
    import math
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.colisao import (ROBO_FRENTE, ROBO_MEIA_LARGURA, contorno_robo,
                                       distancia_robo_obstaculo)
    caixa = {'shape': 'box', 'size': [0.82, 0.62, 0.96]}   # cart_1
    tambor = {'shape': 'cylinder', 'radius': 0.38}          # drum_1
    robo = contorno_robo(0.0, 0.0, 0.0)
    # Caixa 0,30 m à frente da câmera; girada 90° ela fica mais perto (0,31 m em x).
    x = ROBO_FRENTE + 0.30 + 0.41
    assert math.isclose(distancia_robo_obstaculo(robo, caixa, x, 0, 0), 0.30, abs_tol=1e-9)
    assert math.isclose(distancia_robo_obstaculo(robo, caixa, x, 0, math.pi / 2),
                        0.30 + 0.41 - 0.31, abs_tol=1e-9)
    # Tambor ao lado da roda, a 0,10 m; depois encostado.
    y = ROBO_MEIA_LARGURA + 0.38 + 0.10
    assert math.isclose(distancia_robo_obstaculo(robo, tambor, 0, y, 0), 0.10, abs_tol=1e-9)
    assert distancia_robo_obstaculo(robo, tambor, 0, y - 0.15, 0) == 0.0
    # Caixa no canto, na diagonal: a folga é medida entre os cantos.
    d = distancia_robo_obstaculo(robo, caixa, ROBO_FRENTE + 0.41 + 0.3,
                                 ROBO_MEIA_LARGURA + 0.31 + 0.4, 0)
    assert math.isclose(d, 0.5, abs_tol=1e-9)
    # Robô girado 90°: a frente aponta para y; a caixa na frente dele encosta.
    robo = contorno_robo(0.0, 0.0, math.pi / 2)
    assert distancia_robo_obstaculo(robo, caixa, 0, ROBO_FRENTE + 0.30, 0) == 0.0


# Rastreamento pelo lidar (issue 05): um carrinho a 0,38 m/s vira "móvel" com a
# velocidade certa e a previsão cobre o caminho à frente dele; uma caixa parada
# não; um móvel fora da vista é lembrado por um tempo e apagado se o lidar vê livre.
def test_rastreamento_obstaculos():
    import math
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.rastreamento import MEMORIA, Rastreador, agrupar

    # Face de 0,6 m voltada para o robô (pontos a cada 0,03 m, ruído de ±1 cm).
    def face(cx, cy, k):
        return [(cx + 0.01 * ((i + k) % 3 - 1), cy - 0.3 + 0.03 * i) for i in range(21)]

    rastreador = Rastreador()
    t = 0.0
    for k in range(30):                       # 3 s a 10 Hz
        t = k * 0.1
        carrinho = face(2.0 + 0.38 * t, 0.0, k)
        caixa = face(-2.0, 3.0, k)
        assert len(agrupar(carrinho + caixa)) == 2
        rastreador.atualizar(t, agrupar(carrinho + caixa))
    moveis = rastreador.moveis()
    assert len(moveis) == 1 and len(rastreador.obstaculos) == 2
    o = moveis[0]
    assert abs(o.vx - 0.38) < 0.05 and abs(o.vy) < 0.05
    pontos = rastreador.previsao(t, horizonte=2.0)
    # Cobre de onde ele está até 0,76 m à frente, e nada atrás nem na caixa.
    perto = [min(math.hypot(px - x, py) for px, py in pontos)
             for x in (o.x, o.x + 0.38, o.x + 0.76)]
    assert max(perto) < 0.06
    assert all(px > o.x - 0.55 for px, _ in pontos)

    # Some da vista (o lidar não o vê): continua previsto até MEMORIA segundos.
    rastreador.atualizar(t + 1.0, [])
    assert len(rastreador.moveis()) == 1
    rastreador.atualizar(t + MEMORIA + 0.1, [])
    assert not rastreador.moveis()

    # Se o lidar vê livre onde ele deveria estar, ele é apagado na hora.
    rastreador = Rastreador()
    for k in range(30):
        rastreador.atualizar(k * 0.1, agrupar(face(0.38 * k * 0.1, 0.0, k)))
    assert rastreador.moveis()
    rastreador.atualizar(3.1, [], visivel_livre=lambda x, y: True)
    assert not rastreador.moveis()


# Objeto parado com o centro balançando ±6 cm a cada leitura (ruído do lidar e
# face vista mudando): o filtro chega a ver 0,2 m/s, mas não pode virar móvel.
def test_rastreamento_ignora_balanco_de_objeto_parado():
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.rastreamento import Rastreador
    rastreador = Rastreador()
    balanco = [0.06, -0.06, 0.05, -0.04, 0.06, -0.06]
    for k in range(60):
        d = balanco[k % len(balanco)]
        grupo = [(4.0 + d, -0.3 + 0.03 * i + d) for i in range(21)]
        rastreador.atualizar(k * 0.1, [grupo])
        assert not rastreador.moveis(), k


# Faixas aprendidas e refúgio (issue 05): robô parado no meio de uma faixa
# horizontal de 0,6 m vai para o ponto livre mais perto a FOLGA_FAIXA dela.
def test_refugio_fora_da_faixa():
    import math
    import sys
    import numpy as np
    from PIL import Image
    sys.path.insert(0, str(RAIZ))
    from projeto_final.aproximacao import FOLGA_FAIXA, refugio
    from projeto_final.rastreamento import marcar_disco
    resolucao, origem = 0.05, (0.0, 0.0)
    mapa = Image.new('L', (100, 100), 254)              # 5 x 5 m livre
    faixas = np.zeros((100, 100), dtype=np.uint8)
    for k in range(10, 90):                             # carrinho andando em y = 2,5
        marcar_disco(faixas, k * 0.05, 2.5, 0.3, resolucao, origem)
    assert faixas[49, 50] and not faixas[20, 50]        # linha 49 = y 2,5; linha 20 = y 4,0

    def na_faixa(x, y, raio):
        for li, c in zip(*np.nonzero(faixas)):
            cx, cy = (c + 0.5) * resolucao, (99 - li + 0.5) * resolucao
            if math.hypot(cx - x, cy - y) < raio:
                return True
        return False

    x, y = refugio(mapa, na_faixa, 2.5, 2.5, resolucao, origem)
    assert not na_faixa(x, y, FOLGA_FAIXA)
    # Sai para o lado (y), pelo caminho mais curto: 0,3 da faixa + FOLGA_FAIXA.
    assert abs(x - 2.5) < 0.11
    assert 0.3 + FOLGA_FAIXA - 0.1 < abs(y - 2.5) < 0.3 + FOLGA_FAIXA + 0.15


# Scan para o costmap global: os feixes que batem no obstáculo móvel viram
# "livre" (alcance_livre); os da parede continuam.
def test_scan_sem_moveis():
    import sys
    import numpy as np
    sys.path.insert(0, str(RAIZ))
    from projeto_final.rastreamento import Obstaculo, sem_moveis
    angulos = np.radians([-10.0, 0.0, 10.0, 60.0])
    alcances = np.array([2.03, 2.0, 2.03, np.inf])
    carrinho = Obstaculo(1, 0.0, 2.0, 0.0, 0.3)
    saida = sem_moveis(alcances, angulos, (0.0, 0.0, 0.0), [carrinho], 0.0, 9.99)
    assert list(saida[:3]) == [9.99, 9.99, 9.99] and np.isinf(saida[3])
    parede = np.array([4.0, 4.0, 4.0, 4.0])
    assert list(sem_moveis(parede, angulos, (0.0, 0.0, 0.0), [carrinho], 0.0, 9.99)) == [4.0] * 4


# Previsão cortada na ponta de uma faixa conhecida: o carrinho volta ali, então a
# reta prevista não passa dela.
def test_previsao_para_na_ponta_da_faixa():
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final.rastreamento import Obstaculo, Rastreador
    r = Rastreador()
    o = Obstaculo(1, 0.0, 0.0, 0.0, 0.3)
    o.vx, o.movel = 0.4, True
    r.obstaculos = [o]
    livre = r.previsao(0.0, horizonte=2.0)
    cortada = r.previsao(0.0, horizonte=2.0, na_faixa=lambda x, y: x <= 0.3)
    assert max(x for x, _ in livre) > 1.0
    assert max(x for x, _ in cortada) <= 0.3 + 0.3 + 0.05


# ---------------- Issue 09: integração ----------------

# O DDS às vezes perde a resposta do get_state. O navegador pergunta de novo depois do
# prazo, em vez de esperar para sempre (a árvore ficava em "Esperando a navegação").
def test_navegador_pergunta_de_novo_se_a_resposta_se_perde(monkeypatch):
    import pytest
    pytest.importorskip('nav2_msgs')
    import sys
    sys.path.insert(0, str(RAIZ))
    from projeto_final import navegador as nav_mod

    class Futuro:
        def __init__(self, resposta=None):
            self.resposta = resposta

        def done(self):
            return self.resposta is not None

        def result(self):
            return self.resposta

    class Cliente:
        def __init__(self, respostas):
            self.respostas, self.pedidos, self.removidos = list(respostas), 0, 0

        def service_is_ready(self):
            return True

        def call_async(self, _):
            self.pedidos += 1
            return Futuro(self.respostas.pop(0))

        def remove_pending_request(self, _):
            self.removidos += 1

    class Ativo:
        class current_state:
            label = 'active'

    class Acao:
        def server_is_ready(self):
            return True

    agora = [100.0]
    monkeypatch.setattr(nav_mod.NavegadorNav2, '_agora_parede', staticmethod(lambda: agora[0]))
    nav = object.__new__(nav_mod.NavegadorNav2)
    # 1ª resposta se perde (nunca chega); a 2ª diz "active".
    clientes = {nome: Cliente([None, Ativo()]) for nome in nav_mod.NOS_NAV2}
    nav._estados, nav._consultas, nav._ativos, nav.acao = clientes, {}, set(), Acao()
    nav.pose = lambda: (0.0, 0.0)
    assert not nav.pronto()                      # perguntou
    agora[0] += nav_mod.ESPERA_GET_STATE - 0.5
    assert not nav.pronto()                      # ainda dentro do prazo: não pergunta de novo
    assert all(c.pedidos == 1 for c in clientes.values())
    agora[0] += 1.0
    assert not nav.pronto()                      # prazo vencido: desiste da pergunta perdida
    assert all(c.removidos == 1 for c in clientes.values())
    assert not nav.pronto()                      # pergunta de novo
    assert nav.pronto()                          # resposta "active" lida
    assert all(c.pedidos == 2 for c in clientes.values())
