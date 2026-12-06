# Ponto de aproximação: para onde mandar o Nav2 quando o destino é uma estação (issue 04).
#
# Problema: no modo aleatório do professor a estação anda até 0,25 m e pode
# cair colada num painel de estante. O robô até chega lá, mas não consegue
# girar para sair (precisa de ~0,29 m livres em volta) e anda sem ré, porque
# o lidar não vê atrás. Foi o que travou o robô no RACK_D no teste.
#
# Escolha: o README do professor prevê "pontos de aproximação" diferentes
# quando o footprint ou o mapa exigem. Mandamos o Nav2 ao ponto livre mais
# perto da estação onde o robô consegue girar (FOLGA), deslocado no máximo
# DESLOCAMENTO_MAX. Conta para ficar dentro dos 0,65 m do avaliador:
#   0,20 (deslocamento) + 0,25 (tolerância do Nav2) + 0,17 (erro máx. do EKF) = 0,62 m.
# Usa só o mapa de navegação (o mesmo do Nav2), nunca a pose verdadeira.
# Será usado também pelas issues 06/07 ao converter "navigate" em objetivo.

import math

# Refúgio (issue 05): ponto fora das faixas de obstáculos móveis para onde o robô
# sai depois de chegar a uma estação que fica dentro de uma faixa (o PACK_A fica
# na do carrinho que cruza o corredor central). A chegada já foi registrada pelo
# avaliador, que trava o ARRIVED assim que o robô passa a menos de 0,65 m.
# Folga do robô até a faixa: 0,29 m (girando) mais a tolerância de chegada do
# Nav2 (0,25 m), porque ele pode parar antes do ponto, no lado da faixa.
FOLGA_FAIXA = 0.55
# Até onde procurar o refúgio, a partir do robô (m).
ALCANCE_REFUGIO = 1.5

# Folga até o centro do pixel ocupado mais próximo (m): raio para girar com o
# footprint (0,29 m) mais meia célula da grade de 5 cm de margem.
FOLGA = 0.33
# Quanto o objetivo pode se afastar da estação (m).
DESLOCAMENTO_MAX = 0.20
# No .pgm do map_saver: 254 = livre. Ocupado e desconhecido contam como obstáculo.
LIVRE = 254


# Converte (x, y) do mundo em (coluna, linha) da imagem; a linha 0 é o topo.
def _pixel(x, y, resolucao, origem, altura):
    coluna = int(math.floor((x - origem[0]) / resolucao))
    linha = altura - 1 - int(math.floor((y - origem[1]) / resolucao))
    return coluna, linha


# Diz se nenhum pixel não livre tem o centro a menos de "folga" m do ponto (x, y).
def tem_folga(mapa, x, y, resolucao, origem, folga=FOLGA):
    largura, altura = mapa.size
    coluna, linha = _pixel(x, y, resolucao, origem, altura)
    r = int(math.ceil(folga / resolucao)) + 1
    for dc in range(-r, r + 1):
        for dl in range(-r, r + 1):
            c, li = coluna + dc, linha + dl
            centro_x = origem[0] + (c + 0.5) * resolucao
            centro_y = origem[1] + (altura - 1 - li + 0.5) * resolucao
            if math.hypot(centro_x - x, centro_y - y) >= folga:
                continue
            if not (0 <= c < largura and 0 <= li < altura) or mapa.getpixel((c, li)) != LIVRE:
                return False
    return True


# Ponto com folga mais perto de (x, y), a até "alcance", testando a cada "passo" m,
# que "aceita(px, py)" aprova. None se não houver.
def _mais_perto(mapa, x, y, resolucao, origem, alcance, passo, aceita=None):
    n = int(alcance / passo)
    candidatos = sorted(
        (math.hypot(i, j) * passo, x + i * passo, y + j * passo)
        for i in range(-n, n + 1) for j in range(-n, n + 1)
        if math.hypot(i, j) * passo <= alcance)
    for _, cx, cy in candidatos:
        if (aceita is None or aceita(cx, cy)) and tem_folga(mapa, cx, cy, resolucao, origem):
            return cx, cy
    return None


# Devolve o ponto (x, y) para o Nav2: a própria estação, se tem folga; senão o
# ponto com folga mais perto dela, a até deslocamento_max. None se não houver.
def ponto_de_aproximacao(mapa, x, y, resolucao, origem, deslocamento_max=DESLOCAMENTO_MAX):
    return _mais_perto(mapa, x, y, resolucao, origem, deslocamento_max, resolucao)


# Refúgio: ponto livre mais perto de (x, y), com folga das paredes e a pelo menos
# FOLGA_FAIXA de qualquer ponto de faixa ("na_faixa(px, py, raio)" diz se há faixa a
# menos de "raio" de (px, py)). None se não houver até "alcance".
def refugio(mapa, na_faixa, x, y, resolucao, origem, alcance=ALCANCE_REFUGIO):
    return _mais_perto(mapa, x, y, resolucao, origem, alcance, 2 * resolucao,
                       lambda cx, cy: not na_faixa(cx, cy, FOLGA_FAIXA))
