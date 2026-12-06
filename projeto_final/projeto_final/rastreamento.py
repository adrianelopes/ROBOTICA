# Rastreamento de obstáculos móveis com o lidar (issue 05). Funções sem ROS.
#
# Escolhas:
# - Só o LaserScan (regra do professor): os pontos que não batem com o mapa
#   são agrupados, e cada grupo vira um "obstáculo" acompanhado de uma
#   leitura para a outra.
# - A posição de cada obstáculo é filtrada com um filtro alfa-beta (posição e
#   velocidade constantes). Ele só conta como MÓVEL depois de algumas leituras
#   andando acima de VEL_MOVEL; objetos parados que não estão no mapa ficam
#   com o costmap normal.
# - O centro usado é o dos pontos vistos (só a face voltada para o robô), por
#   isso o raio marcado é o tamanho visto, com mínimo e máximo.
# - Um obstáculo móvel que sai da vista (o lidar só vê 180° à frente) continua
#   sendo previsto por MEMORIA segundos, andando em linha reta. Se o lidar olha
#   para onde ele deveria estar e vê livre, ele é apagado antes.

import math

import numpy as np

# Pontos vizinhos (em ordem de ângulo) a até esta distância ficam no mesmo grupo.
DIST_GRUPO = 0.15
# Grupos com menos pontos que isso são ruído.
PONTOS_MIN = 3
# Distância máxima entre a posição prevista de um obstáculo e um grupo novo para
# serem o mesmo (um carrinho a 0,4 m/s anda 0,04 m entre duas leituras a 10 Hz).
PORTA = 0.6
# Velocidade acima da qual o obstáculo é móvel e abaixo da qual deixa de ser.
VEL_MOVEL = 0.15
VEL_PARADO = 0.07
# Leituras seguidas acima de VEL_MOVEL para virar móvel.
ACERTOS_MOVEL = 4
# Idade mínima (s) para virar móvel: um rastro novo tem velocidade mal estimada.
IDADE_MIN = 0.8
# Acima disso é ruído (um grupo trocando de forma), não um obstáculo do galpão.
VEL_MAX = 1.0
# Deslocamento mínimo (m) na última JANELA (s) para ser móvel. O ruído do lidar
# faz o centro de um objeto parado balançar e o filtro achar 0,2 m/s (aconteceu
# com um carrinho parado a 4 m), mas esse balanço vai e volta e não se acumula.
DESLOC_MIN = 0.2
JANELA = 1.0
# Segundos que um obstáculo móvel fora da vista continua sendo previsto.
MEMORIA = 3.0
# Segundos que um obstáculo parado (ou ainda não confirmado) fica sem ser visto.
MEMORIA_PARADO = 0.5
# Filtro alfa-beta: quanto a medida corrige a posição e a velocidade.
ALFA = 0.5
BETA = 0.15
# Raio marcado em volta de cada posição prevista.
RAIO_MIN = 0.25
RAIO_MAX = 0.50


# Ponto a menos disto de algo ocupado no mapa é do galpão (erro do EKF + ruído).
FOLGA_MAPA = 0.25


# Aplica a pose (x, y, yaw) a pontos (N x 2): leva do frame da pose para o pai.
def aplicar(pose, pontos):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((x + c * pontos[:, 0] - s * pontos[:, 1],
                            y + s * pontos[:, 0] + c * pontos[:, 1]))


# Leva um ponto do frame pai para o frame da pose (inversa de aplicar).
def no_frame(pose, px, py):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - x, py - y
    return c * dx + s * dy, -s * dx + c * dy


# Compõe duas poses 2D: a pose b (dada no frame de a) levada para o pai de a.
def compor(a, b):
    (x, y), = aplicar(a, np.array([[b[0], b[1]]]))
    return x, y, a[2] + b[2]


# O mapa do galpão, com a distância de cada célula até o que é fixo (paredes, estantes).
class MapaGalpao:

    # "grade" é a imagem do mapa (linha 0 no topo): 0 ocupado, 254 livre, 205
    # desconhecido. Desconhecido conta como galpão: é o lado de dentro de paredes
    # e blocos. Guarda a distância (m) de cada célula até o galpão.
    def __init__(self, grade, resolucao, origem):
        from scipy.ndimage import distance_transform_edt
        grade = np.asarray(grade)
        self.altura, self.largura = grade.shape
        self.resolucao, self.origem = resolucao, origem[:2]
        self.distancia = distance_transform_edt(grade >= 250) * resolucao

    # Verdadeiro para os pontos (N x 2, frame map) que estão perto do galpão.
    def do_galpao(self, pontos, folga=FOLGA_MAPA):
        col = np.floor((pontos[:, 0] - self.origem[0]) / self.resolucao).astype(int)
        lin = self.altura - 1 - np.floor(
            (pontos[:, 1] - self.origem[1]) / self.resolucao).astype(int)
        dentro = (col >= 0) & (col < self.largura) & (lin >= 0) & (lin < self.altura)
        perto = np.ones(len(pontos), dtype=bool)  # fora do mapa = galpão
        perto[dentro] = self.distancia[lin[dentro], col[dentro]] < folga
        return perto


# Pontos de uma leitura do lidar que não são do galpão, no frame odom e em ordem
# de ângulo. As poses são as do lidar no frame map e no frame odom.
def pontos_soltos(alcances, angulos, alcance_max, mapa, mapa_lidar, odom_lidar):
    validos = np.isfinite(alcances) & (alcances < alcance_max)
    r, a = alcances[validos], angulos[validos]
    no_lidar = np.column_stack((r * np.cos(a), r * np.sin(a)))
    soltos = ~mapa.do_galpao(aplicar(mapa_lidar, no_lidar))
    return [tuple(p) for p in aplicar(odom_lidar, no_lidar[soltos])]


# Marca na grade (numpy, linha 0 no topo, como a imagem do mapa) um disco de
# raio "raio" em volta de (x, y) do frame map. Usado para as faixas aprendidas:
# por onde já se viu um obstáculo móvel passar.
def marcar_disco(grade, x, y, raio, resolucao, origem):
    altura, largura = grade.shape
    n = int(math.ceil(raio / resolucao))
    c0 = int(math.floor((x - origem[0]) / resolucao))
    l0 = altura - 1 - int(math.floor((y - origem[1]) / resolucao))
    for dc in range(-n, n + 1):
        for dl in range(-n, n + 1):
            c, li = c0 + dc, l0 + dl
            if 0 <= c < largura and 0 <= li < altura and math.hypot(dc, dl) * resolucao <= raio:
                grade[li, c] = 1


# Cópia dos alcances do lidar sem os feixes que batem em obstáculos móveis: esses
# viram "alcance_livre" (além do alcance de marcação do costmap), e o costmap
# limpa o caminho do feixe em vez de marcar. "obstaculos" são os móveis
# (Obstaculo), no frame odom, como os pontos do lidar via "odom_lidar".
def sem_moveis(alcances, angulos, odom_lidar, obstaculos, t, alcance_livre, margem=0.15):
    saida = np.array(alcances, dtype=float)
    if not obstaculos:
        return saida
    validos = np.isfinite(saida)
    r = np.where(validos, saida, 0.0)
    pontos = aplicar(odom_lidar, np.column_stack((r * np.cos(angulos), r * np.sin(angulos))))
    tirar = np.zeros(len(saida), dtype=bool)
    for o in obstaculos:
        x, y = o.posicao(t)
        tirar |= np.hypot(pontos[:, 0] - x, pontos[:, 1] - y) <= o.raio + margem
    saida[tirar & validos] = alcance_livre
    return saida


# Junta pontos consecutivos (em ordem de ângulo do lidar) que estão perto.
# Devolve uma lista de grupos, cada um uma lista de (x, y).
def agrupar(pontos, distancia=DIST_GRUPO, minimo=PONTOS_MIN):
    grupos, atual = [], []
    for p in pontos:
        if atual and math.hypot(p[0] - atual[-1][0], p[1] - atual[-1][1]) > distancia:
            if len(atual) >= minimo:
                grupos.append(atual)
            atual = []
        atual.append(p)
    if len(atual) >= minimo:
        grupos.append(atual)
    return grupos


# Centro (média dos pontos) e raio (ponto mais longe do centro) de um grupo.
def centro_e_raio(grupo):
    cx = sum(p[0] for p in grupo) / len(grupo)
    cy = sum(p[1] for p in grupo) / len(grupo)
    return cx, cy, max(math.hypot(p[0] - cx, p[1] - cy) for p in grupo)


# Um obstáculo acompanhado pelo lidar: posição e velocidade filtradas (alfa-beta).
class Obstaculo:

    # Começa parado na primeira posição vista.
    def __init__(self, ident, t, x, y, raio):
        self.ident = ident
        self.x, self.y = x, y
        self.vx = self.vy = 0.0
        self.raio = raio
        self.t = t              # instante da última atualização do filtro
        self.criado = t
        self.visto = t          # instante em que foi visto pela última vez
        self.acertos = 0        # leituras seguidas acima de VEL_MOVEL
        self.movel = False
        self.historico = [(t, x, y)]   # medidas do último JANELA s (e uma antes)
        self.pontos = []        # pontos do lidar vistos na última medida

    # Velocidade estimada (m/s).
    def velocidade(self):
        return math.hypot(self.vx, self.vy)

    # Quanto a medida andou desde a mais antiga guardada (cerca de JANELA s atrás).
    def deslocamento(self):
        t0, x0, y0 = self.historico[0]
        _, x1, y1 = self.historico[-1]
        return math.hypot(x1 - x0, y1 - y0)

    # Posição prevista no instante t, andando em linha reta.
    def posicao(self, t):
        dt = t - self.t
        return self.x + self.vx * dt, self.y + self.vy * dt

    # Corrige posição e velocidade com uma medida (filtro alfa-beta).
    def corrigir(self, t, x, y, raio, pontos=()):
        self.pontos = list(pontos)
        dt = t - self.t
        if dt <= 0:
            return
        px, py = self.posicao(t)
        rx, ry = x - px, y - py
        self.x, self.y = px + ALFA * rx, py + ALFA * ry
        self.vx += BETA * rx / dt
        self.vy += BETA * ry / dt
        self.t = self.visto = t
        self.raio = min(RAIO_MAX, max(self.raio, raio, RAIO_MIN))
        self.historico.append((t, x, y))
        while len(self.historico) > 2 and t - self.historico[1][0] >= JANELA:
            self.historico.pop(0)
        v = self.velocidade()
        self.acertos = self.acertos + 1 if VEL_MOVEL < v < VEL_MAX else 0
        if (self.acertos >= ACERTOS_MOVEL and t - self.criado >= IDADE_MIN
                and self.deslocamento() >= DESLOC_MIN):
            self.movel = True
        elif v < VEL_PARADO or v > VEL_MAX:
            self.movel = False


# Associa os grupos de cada leitura aos obstáculos acompanhados e prevê os móveis.
class Rastreador:

    def __init__(self):
        self.obstaculos = []
        self._proximo = 0

    # Atualiza com os grupos de uma leitura do lidar, em t (s).
    # "visivel_livre(x, y)" diz se o lidar está vendo livre o ponto (x, y)
    # nesta leitura; serve para apagar obstáculos que já não estão lá.
    def atualizar(self, t, grupos, visivel_livre=None):
        medidas = [centro_e_raio(g) for g in grupos]
        livres = set(range(len(medidas)))
        # Associação gulosa pelo par mais perto, até a PORTA.
        pares = sorted(
            (math.hypot(mx - px, my - py), i, j)
            for i, o in enumerate(self.obstaculos)
            for px, py in [o.posicao(t)]
            for j, (mx, my, _) in enumerate(medidas))
        usados = set()
        for d, i, j in pares:
            if d > PORTA:
                break
            if i in usados or j not in livres:
                continue
            usados.add(i)
            livres.discard(j)
            self.obstaculos[i].corrigir(t, *medidas[j], pontos=grupos[j])
        for j in sorted(livres):
            x, y, raio = medidas[j]
            self.obstaculos.append(Obstaculo(self._proximo, t, x, y, max(raio, RAIO_MIN)))
            self._proximo += 1
        # Apaga quem sumiu: tempo de memória esgotado ou lidar vendo livre onde estaria.
        vivos = []
        for o in self.obstaculos:
            sumido = t - o.visto
            if sumido > (MEMORIA if o.movel else MEMORIA_PARADO):
                continue
            if sumido > 0 and visivel_livre is not None and visivel_livre(*o.posicao(t)):
                continue
            vivos.append(o)
        self.obstaculos = vivos

    # Obstáculos móveis que ainda estão sendo acompanhados.
    def moveis(self):
        return [o for o in self.obstaculos if o.movel]

    # Pontos a marcar no costmap: um disco de raio o.raio em cada posição que cada
    # obstáculo móvel vai ocupar de agora (t) até t + horizonte, a cada "passo" s.
    # Os pontos ficam numa grade de "espaco" m (a resolução do costmap).
    # "na_faixa(x, y)" (opcional) diz se o ponto do frame odom está numa faixa já
    # conhecida. Se o obstáculo está numa faixa, a previsão para onde sairia dela:
    # na ponta da faixa ele volta, e a reta prevista além da ponta virava uma
    # parede onde o robô ficava esperando, colado na ponta (e foi atingido).
    def previsao(self, t, horizonte=2.0, passo=0.25, espaco=0.05, na_faixa=None):
        pontos = set()
        for o in self.moveis():
            n = int(math.ceil(o.raio / espaco))
            disco = [(i * espaco, j * espaco) for i in range(-n, n + 1) for j in range(-n, n + 1)
                     if math.hypot(i * espaco, j * espaco) <= o.raio]
            cortar = na_faixa is not None and na_faixa(*o.posicao(t))
            k = 0
            while k * passo <= horizonte + 1e-9:
                cx, cy = o.posicao(t + k * passo)
                if cortar and k > 0 and not na_faixa(cx, cy):
                    break
                for dx, dy in disco:
                    pontos.add((round((cx + dx) / espaco), round((cy + dy) / espaco)))
                k += 1
        return [(i * espaco, j * espaco) for i, j in pontos]
