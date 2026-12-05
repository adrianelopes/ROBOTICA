# Confere se o mapa salvo está alinhado com o frame world (issue 03).
#
# Escolha: duas conferências.
# 1. Alinhamento: as 6 estantes da direita estão em posições conhecidas do
#    world (arquivo do mundo da AWS). Na altura do lidar, cada uma tem painéis
#    finos atravessados, que aparecem no mapa como os "tracejados". Se o mapa
#    estiver alinhado, os painéis oeste e do meio caem sobre pixels ocupados e
#    os vãos entre as estantes ficam livres. Um mapa deslocado 0,3 m (0,2 m em
#    x) já reprova. Só conferir as estações não basta: elas ficam em áreas
#    grandes, e um mapa 1 m deslocado ainda as deixaria livres.
# 2. Estações: o robô precisa conseguir parar em cada uma.
#    - no piso aberto (HOME, PACK_A...): o ponto e um círculo do tamanho do
#      robô ao redor precisam estar livres;
#    - RACK_B, RACK_C e RACK_D ficam EMBAIXO das estantes, 0,42 m atrás do
#      painel oeste, numa área que o lidar mal vê. Para elas basta o que o
#      desafio exige: um lugar livre a até 0,65 m (tolerância de chegada).
# 3. Sorteio (issue 04, informativo): no modo aleatório do professor cada
#    estação anda até 0,25 m. No pior caso ainda precisa existir um ponto de
#    aproximação (aproximacao.py), onde o robô chega e consegue girar para sair.
#    Vale para o mapa de navegação (galpao_nav); o teste confere.
# O script desenha tudo por cima do mapa (para conferir de olho) e sai com erro
# se algo falhar. Não precisa de ROS rodando: só lê o .yaml e o .pgm.
#
# Uso: ros2 run projeto_final conferir_mapa [mapa.yaml] [saida.png]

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
# Distância máxima até a estação para o avaliador aceitar a chegada (arrival_tolerance).
TOLERANCIA_CHEGADA = 0.65
# Estações embaixo das estantes (medido na malha de colisão do mundo da AWS).
SOB_ESTANTE = ('RACK_B', 'RACK_C', 'RACK_D')
# No .pgm salvo pelo map_saver: 254 = livre, 0 = ocupado, 205 = desconhecido.
LIVRE = 254
OCUPADO_ATE = 100           # abaixo disso o pixel é obstáculo

# Estantes ShelfD/ShelfE (small_warehouse.world): todas em x = 4,73 m, com 0,88 m
# de largura em y. Painéis (malha de colisão): oeste em x = 2,80 m, meio em 4,75 m.
ESTANTES_Y = (0.579, -1.243, -3.039, -4.827, -6.751, -8.665)
PAINEIS_X = (2.80, 4.75)
# Fração mínima de pontos certos para o mapa ser considerado alinhado.
MINIMO_PAINEIS = 0.90       # pontos dos painéis com obstáculo a até 10 cm
MINIMO_VAOS = 0.85          # pontos no meio dos vãos sem obstáculo a até 5 cm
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

    # Alinhamento: pontos verdes onde o mapa bate com as estantes, vermelhos onde não.
    alinhado, nota_paineis, nota_vaos, pontos = conferir_alinhamento(mapa, resolucao, origem)
    for x, y, certo in pontos:
        c, li = mundo_para_pixel(x, y, resolucao, origem, altura)
        desenho.point((c, li), fill=(0, 160, 0) if certo else (230, 0, 0))
    print(f'  Alinhamento: painéis {nota_paineis:.0%} (mín. {MINIMO_PAINEIS:.0%}), '
          f'vãos {nota_vaos:.0%} (mín. {MINIMO_VAOS:.0%})  '
          f'{"ALINHADO" if alinhado else "DESALINHADO"}')

    bloqueadas = 0 if alinhado else 1
    r = int(RAIO_ROBO / resolucao)
    for nome, (x, y) in carregar_estacoes().items():
        coluna, linha = mundo_para_pixel(x, y, resolucao, origem, altura)
        ok, vaga = conferir_estacao(mapa, resolucao, origem, nome, x, y)
        bloqueadas += not ok
        if not ok:
            cor, texto = (230, 0, 0), 'BLOQUEADA'
        elif vaga[2] == 0.0:
            cor, texto = (0, 120, 255), 'livre'
        else:
            cor, texto = (255, 140, 0), f'vaga livre a {vaga[2]:.2f} m'
            # Linha laranja até a vaga mais próxima, onde o robô pode parar.
            cv, lv = mundo_para_pixel(vaga[0], vaga[1], resolucao, origem, altura)
            desenho.line([coluna, linha, cv, lv], fill=cor, width=1)
            desenho.ellipse([cv - r, lv - r, cv + r, lv + r], outline=cor, width=1)
        desenho.ellipse([coluna - r, linha - r, coluna + r, linha + r], outline=cor, width=2)
        desenho.text((coluna + r + 2, linha - 6), nome, fill=cor)
        # Informativo (issue 04): só o mapa de navegação (galpao_nav) precisa passar;
        # no mapa do SLAM a sombra das estantes cobre RACK_B/C/D. HOME não é sorteada.
        sorteio = nome == 'HOME' or resiste_ao_sorteio(mapa, x, y, resolucao, origem)
        print(f'  {nome:<7} ({x:+6.2f}, {y:+6.2f})  {texto:<24} '
              f'sorteio {"ok" if sorteio else "FALHA"}')

    figura.save(caminho_png)
    print(f'Figura salva em {caminho_png} (estações: azul = livre, laranja = vaga livre '
          'perto, vermelho = bloqueada; pontos das estantes: verde = bate, vermelho = não)')
    return bloqueadas


# Diz se há algum pixel ocupado a até `raio` metros do ponto (x, y) do mundo.
def obstaculo_perto(mapa, x, y, resolucao, origem, raio):
    largura, altura = mapa.size
    coluna, linha = mundo_para_pixel(x, y, resolucao, origem, altura)
    r = int(round(raio / resolucao))
    for dc in range(-r, r + 1):
        for dl in range(-r, r + 1):
            c, li = coluna + dc, linha + dl
            if (dc * dc + dl * dl <= r * r and 0 <= c < largura and 0 <= li < altura
                    and mapa.getpixel((c, li)) < OCUPADO_ATE):
                return True
    return False


# Compara o mapa com as estantes conhecidas do world (ver o cabeçalho).
# Devolve (alinhado, nota dos painéis, nota dos vãos, [(x, y, certo), ...]).
def conferir_alinhamento(mapa, resolucao, origem):
    pontos_paineis, pontos_vaos = [], []
    for x in PAINEIS_X:
        # 9 pontos ao longo de cada painel: devem cair em obstáculo.
        for y0 in ESTANTES_Y:
            for k in range(9):
                y = y0 - 0.40 + 0.10 * k
                pontos_paineis.append(
                    (x, y, obstaculo_perto(mapa, x, y, resolucao, origem, 0.10)))
        # 5 pontos no meio do vão entre duas estantes vizinhas: devem estar livres.
        for y1, y2 in zip(ESTANTES_Y, ESTANTES_Y[1:]):
            for k in range(-2, 3):
                y = (y1 + y2) / 2 + 0.10 * k
                pontos_vaos.append(
                    (x, y, not obstaculo_perto(mapa, x, y, resolucao, origem, 0.05)))
    nota_paineis = sum(p[2] for p in pontos_paineis) / len(pontos_paineis)
    nota_vaos = sum(p[2] for p in pontos_vaos) / len(pontos_vaos)
    alinhado = nota_paineis >= MINIMO_PAINEIS and nota_vaos >= MINIMO_VAOS
    return alinhado, nota_paineis, nota_vaos, pontos_paineis + pontos_vaos


# Procura, a até `alcance` metros do ponto, o lugar livre (do tamanho do robô)
# mais perto dele. Devolve (x, y, distância) no mundo, ou None se não houver.
def vaga_mais_proxima(mapa, x, y, resolucao, origem, alcance):
    altura = mapa.size[1]
    coluna, linha = mundo_para_pixel(x, y, resolucao, origem, altura)
    n = int(alcance / resolucao)
    candidatos = sorted(
        (math.hypot(dc, dl) * resolucao, dc, dl)
        for dc in range(-n, n + 1) for dl in range(-n, n + 1)
        if math.hypot(dc, dl) * resolucao <= alcance)
    for distancia, dc, dl in candidatos:
        if area_livre(mapa, coluna + dc, linha + dl, resolucao, RAIO_ROBO):
            return x + dc * resolucao, y - dl * resolucao, distancia
    return None


# Aplica o critério da estação (ver o cabeçalho). Devolve (ok, vaga), em que
# vaga é o (x, y, distância) do lugar livre encontrado, ou None.
def conferir_estacao(mapa, resolucao, origem, nome, x, y):
    alcance = TOLERANCIA_CHEGADA if nome in SOB_ESTANTE else 0.0
    vaga = vaga_mais_proxima(mapa, x, y, resolucao, origem, alcance)
    return vaga is not None, vaga


# Pior caso do sorteio: o centro e 16 pontos a JITTER m em volta (o deslocamento máximo)
# precisam ter ponto de aproximação.
def resiste_ao_sorteio(mapa, x, y, resolucao, origem):
    pontos = [(x, y)] + [(x + JITTER * math.cos(a * math.pi / 8),
                          y + JITTER * math.sin(a * math.pi / 8)) for a in range(16)]
    return all(ponto_de_aproximacao(mapa, px, py, resolucao, origem) is not None
               for px, py in pontos)


# Lê os argumentos (ou usa o mapa do pacote) e sai com erro se o mapa estiver
# desalinhado ou alguma estação bloqueada.
def main():
    if len(sys.argv) > 1:
        caminho_yaml = sys.argv[1]
    else:
        caminho_yaml = os.path.join(
            get_package_share_directory('projeto_final'), 'maps', 'galpao.yaml')
    caminho_png = sys.argv[2] if len(sys.argv) > 2 else 'mapa_estacoes.png'
    sys.exit(1 if conferir(caminho_yaml, caminho_png) else 0)


if __name__ == '__main__':
    main()
