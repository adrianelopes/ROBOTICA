# Confere se o mapa salvo está alinhado com o frame world (issue 03).
#
# Escolha: as estações do desafio estão em coordenadas do world. Se o mapa
# estiver alinhado, cada estação cai numa área LIVRE do mapa, perto de onde
# deveria (RACK_A em frente à estante ShelfF, e assim por diante). Este script
# desenha as estações por cima do mapa (para conferir de olho) e diz, para
# cada uma, se o ponto e um círculo do tamanho do robô ao redor estão livres.
# Issue 04: confere também o pior caso do sorteio do professor (estação
# deslocada até 0,25 m): ainda precisa existir um ponto de aproximação
# (aproximacao.py), onde o robô chega e consegue girar para sair.
# Não precisa de ROS rodando: só lê o .yaml e o .pgm.
#
# Uso: ros2 run projeto_final conferir_mapa [mapa.yaml] [saida.png]
# Sem argumentos usa o mapa de navegação (maps/galpao_nav.yaml).

import json
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from PIL import Image, ImageDraw
import yaml

from .aproximacao import ponto_de_aproximacao

# Raio do robô com folga (m): a estação precisa de espaço para ele parar ali.
RAIO_ROBO = 0.25
# No .pgm salvo pelo map_saver: 254 = livre, 0 = ocupado, 205 = desconhecido.
LIVRE = 254

# Sorteio do professor (issue 04): no modo aleatório cada estação anda até JITTER metros.
JITTER = 0.25


# Lê o .yaml do mapa e abre a imagem que ele aponta.
def carregar_mapa(caminho_yaml):
    with open(caminho_yaml, encoding='utf-8') as f:
        info = yaml.safe_load(f)
    imagem = os.path.join(os.path.dirname(caminho_yaml), info['image'])
    return Image.open(imagem).convert('L'), info['resolution'], info['origin']


# Converte (x, y) do mundo em (coluna, linha) da imagem; a linha 0 é o topo.
def mundo_para_pixel(x, y, resolucao, origem, altura):
    coluna = int((x - origem[0]) / resolucao)
    linha = altura - 1 - int((y - origem[1]) / resolucao)
    return coluna, linha


# Diz se todos os pixels num círculo de raio r (m) ao redor do ponto estão livres.
def area_livre(mapa, coluna, linha, resolucao, raio):
    r = int(math.ceil(raio / resolucao))
    largura, altura = mapa.size
    for dc in range(-r, r + 1):
        for dl in range(-r, r + 1):
            if dc * dc + dl * dl > r * r:
                continue
            c, li = coluna + dc, linha + dl
            if not (0 <= c < largura and 0 <= li < altura) or mapa.getpixel((c, li)) != LIVRE:
                return False
    return True


# Pior caso do sorteio: o centro e 16 pontos a JITTER m em volta (o deslocamento máximo)
# precisam ter ponto de aproximação.
def resiste_ao_sorteio(mapa, x, y, resolucao, origem):
    pontos = [(x, y)] + [(x + JITTER * math.cos(a * math.pi / 8),
                          y + JITTER * math.sin(a * math.pi / 8)) for a in range(16)]
    return all(ponto_de_aproximacao(mapa, px, py, resolucao, origem) is not None
               for px, py in pontos)


# Lê as estações do desafio (stations.json do professor).
def carregar_estacoes():
    caminho = os.path.join(
        get_package_share_directory('warehouse_task_challenge'), 'config', 'stations.json')
    with open(caminho, encoding='utf-8') as f:
        return {nome: (d['x'], d['y']) for nome, d in json.load(f).items()}


# Confere cada estação, desenha a figura e devolve quantas estão bloqueadas.
def conferir(caminho_yaml, caminho_png):
    mapa, resolucao, origem = carregar_mapa(caminho_yaml)
    largura, altura = mapa.size
    figura = mapa.convert('RGB')
    desenho = ImageDraw.Draw(figura)
    print(f'Mapa {largura}x{altura} px, {resolucao} m/px, origem {origem[:2]}')

    # Cruz verde na origem do world (0, 0): deve ficar em HOME.
    c0, l0 = mundo_para_pixel(0.0, 0.0, resolucao, origem, altura)
    desenho.line([c0 - 10, l0, c0 + 10, l0], fill=(0, 160, 0), width=2)
    desenho.line([c0, l0 - 10, c0, l0 + 10], fill=(0, 160, 0), width=2)

    bloqueadas = 0
    for nome, (x, y) in carregar_estacoes().items():
        coluna, linha = mundo_para_pixel(x, y, resolucao, origem, altura)
        livre = area_livre(mapa, coluna, linha, resolucao, RAIO_ROBO)
        # HOME não é sorteada pelo professor.
        sorteio = nome == 'HOME' or resiste_ao_sorteio(mapa, x, y, resolucao, origem)
        bloqueadas += not (livre and sorteio)
        cor = (0, 120, 255) if livre and sorteio else (230, 0, 0)
        r = int(RAIO_ROBO / resolucao)
        desenho.ellipse([coluna - r, linha - r, coluna + r, linha + r], outline=cor, width=2)
        desenho.text((coluna + r + 2, linha - 6), nome, fill=cor)
        print(f'  {nome:<7} ({x:+6.2f}, {y:+6.2f})  {"livre" if livre else "BLOQUEADA"}'
              f'  sorteio {"ok" if sorteio else "FALHA"}')

    figura.save(caminho_png)
    print(f'Figura salva em {caminho_png} (azul = ok, vermelho = bloqueada ou falha no sorteio)')
    return bloqueadas


# Lê os argumentos (ou usa o mapa de navegação do pacote) e sai com erro se alguma
# estação estiver bloqueada ou falhar no sorteio.
def main():
    padrao = os.path.join(get_package_share_directory('projeto_final'), 'maps', 'galpao_nav.yaml')
    caminho_yaml = sys.argv[1] if len(sys.argv) > 1 else padrao
    caminho_png = sys.argv[2] if len(sys.argv) > 2 else 'mapa_estacoes.png'
    sys.exit(1 if conferir(caminho_yaml, caminho_png) else 0)


if __name__ == '__main__':
    main()
