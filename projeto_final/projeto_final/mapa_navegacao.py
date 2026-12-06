# Gera o mapa de navegação (maps/galpao_nav) a partir do mapa do SLAM (issue 04).
#
# Escolha: o mapa do SLAM (maps/galpao) fica intacto; o Nav2 usa uma cópia
# ajustada, refeita por este script sempre que o mapa do SLAM mudar.
# Ajustes:
# 1. Sombras: manchas desconhecidas pequenas e fechadas dentro do galpão
#    (atrás dos painéis das estantes, que o lidar nunca viu) viram livres. O
#    desconhecido ligado à borda da imagem (fora das paredes) e o interior dos
#    blocos continuam desconhecidos.
# 2. Painéis das estantes: a colisão das estantes no Gazebo NÃO tem
#    prateleiras, só painéis verticais finos. O robô passa entre eles, e as
#    estações RACK_B/C/D ficam justamente no vão entre os painéis. Por isso os
#    painéis são desenhados inteiros (sem falhas da leitura do lidar), mas o
#    vão continua livre. Preencher a estante inteira deixaria esses RACKs
#    a mais de 0,65 m de qualquer ponto alcançável.
# As posições das estantes vêm do .world da AWS; as medidas dos painéis vêm
# das malhas de colisão (*_collision.DAE), convertidas para metros.
#
# Uso (dentro de projeto_final/maps):
#   ros2 run projeto_final mapa_navegacao [galpao.yaml] [galpao_nav]

from collections import deque
import math
import os
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from PIL import Image
import yaml

# Valores do .pgm salvo pelo map_saver.
LIVRE, OCUPADO, DESCONHECIDO = 254, 0, 205
# Maior sombra que vira livre (m²). As sombras medidas vão até ~0,4 m²; o menor bloco do
# galpão tem ~0,7 m² por dentro e fica de fora.
AREA_MAX_SOMBRA = 0.5

# Painéis de cada modelo de estante, no frame do modelo: (x_min, x_max, y_min, y_max) em m.
# ShelfD/ShelfE: 3 painéis de 0,88 m em y (pontas e meio), estante de 3,92 m em x.
# ShelfF (parede esquerda): 5 painéis de 2,1 m em x, a cada ~4,4 m em y.
PAINEIS = {
    'ShelfD_01': [(-1.96, -1.90, -0.44, 0.44), (-0.01, 0.04, -0.44, 0.44),
                  (1.90, 1.96, -0.44, 0.44)],
    'ShelfE_01': [(-1.96, -1.90, -0.44, 0.44), (-0.01, 0.04, -0.44, 0.44),
                  (1.90, 1.96, -0.44, 0.44)],
    'ShelfF_01': [(-1.04, 1.06, y0, y1) for y0, y1 in (
        (-9.02, -8.87), (-4.55, -4.40), (-0.18, -0.03), (4.31, 4.46), (8.87, 9.02))],
}


# Lê as estantes do .world da AWS: lista de (tipo, x, y, yaw).
def carregar_estantes(caminho_world):
    estantes = []
    for modelo in ET.parse(caminho_world).getroot().iter('model'):
        uri = modelo.findtext('include/uri') or ''
        tipo = next((t for t in PAINEIS if uri.endswith(t)), None)
        pose = modelo.findtext('pose')
        if tipo and pose:
            x, y, _, _, _, yaw = map(float, pose.split())
            estantes.append((tipo, x, y, yaw))
    return estantes


# Troca por LIVRE as manchas desconhecidas pequenas e fechadas (sombras).
# Manchas que encostam na borda da imagem (fora das paredes) ou maiores que
# area_max (interior dos blocos do galpão, nunca visto) ficam como estão.
def limpar_sombras(px, largura, altura, area_max_px):
    visitado = bytearray(largura * altura)
    limpos = 0
    for li0 in range(altura):
        for c0 in range(largura):
            if visitado[li0 * largura + c0] or px[c0, li0] != DESCONHECIDO:
                continue
            # Junta a mancha inteira (vizinhos de 4 lados).
            mancha, na_borda = [], False
            fila = deque([(c0, li0)])
            visitado[li0 * largura + c0] = 1
            while fila:
                c, li = fila.popleft()
                mancha.append((c, li))
                if c in (0, largura - 1) or li in (0, altura - 1):
                    na_borda = True
                for nc, nl in ((c + 1, li), (c - 1, li), (c, li + 1), (c, li - 1)):
                    if 0 <= nc < largura and 0 <= nl < altura:
                        i = nl * largura + nc
                        if not visitado[i] and px[nc, nl] == DESCONHECIDO:
                            visitado[i] = 1
                            fila.append((nc, nl))
            if not na_borda and len(mancha) <= area_max_px:
                for c, li in mancha:
                    px[c, li] = LIVRE
                limpos += len(mancha)
    return limpos


# Pinta como OCUPADO um retângulo do modelo, já girado e posto no mundo.
def pintar_painel(px, largura, altura, info, estante, painel):
    _, ex, ey, yaw = estante
    x0, x1, y0, y1 = painel
    resolucao, origem = info['resolution'], info['origin']
    cos, sen = math.cos(yaw), math.sin(yaw)
    # Cantos no mundo -> caixa em pixels; para yaw 0 (caso do galpão) é exato.
    cantos = [(ex + x * cos - y * sen, ey + x * sen + y * cos)
              for x in (x0, x1) for y in (y0, y1)]
    c_min = int(math.floor((min(p[0] for p in cantos) - origem[0]) / resolucao))
    c_max = int(math.floor((max(p[0] for p in cantos) - origem[0]) / resolucao))
    l_min = int(math.floor((min(p[1] for p in cantos) - origem[1]) / resolucao))
    l_max = int(math.floor((max(p[1] for p in cantos) - origem[1]) / resolucao))
    for c in range(max(c_min, 0), min(c_max, largura - 1) + 1):
        for lm in range(max(l_min, 0), min(l_max, altura - 1) + 1):
            px[c, altura - 1 - lm] = OCUPADO  # linha 0 da imagem é o topo


# Lê o mapa do SLAM, aplica os ajustes e salva <saida>.pgm e <saida>.yaml.
def gerar(caminho_yaml, saida, caminho_world):
    with open(caminho_yaml, encoding='utf-8') as f:
        info = yaml.safe_load(f)
    imagem = Image.open(os.path.join(os.path.dirname(caminho_yaml), info['image'])).convert('L')
    largura, altura = imagem.size
    px = imagem.load()

    limpos = limpar_sombras(px, largura, altura, int(AREA_MAX_SOMBRA / info['resolution'] ** 2))
    estantes = carregar_estantes(caminho_world)
    for estante in estantes:
        for painel in PAINEIS[estante[0]]:
            pintar_painel(px, largura, altura, info, estante, painel)

    pasta = os.path.dirname(os.path.abspath(saida))
    nome = os.path.basename(saida)
    imagem.save(os.path.join(pasta, nome + '.pgm'))
    novo = dict(info, image=nome + '.pgm')
    with open(os.path.join(pasta, nome + '.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(novo, f, sort_keys=False, default_flow_style=None)
    print(f'{limpos} pixels de sombra viraram livres; {len(estantes)} estantes desenhadas.')
    print(f'Mapa de navegação salvo em {os.path.join(pasta, nome)}.pgm/.yaml')


# Argumentos: mapa do SLAM (padrão galpao.yaml) e nome de saída (padrão galpao_nav).
def main():
    caminho_yaml = sys.argv[1] if len(sys.argv) > 1 else 'galpao.yaml'
    saida = sys.argv[2] if len(sys.argv) > 2 else 'galpao_nav'
    world = os.path.join(
        get_package_share_directory('aws_robomaker_small_warehouse_world'),
        'worlds', 'small_warehouse', 'small_warehouse.world')
    gerar(caminho_yaml, saida, world)


if __name__ == '__main__':
    main()
