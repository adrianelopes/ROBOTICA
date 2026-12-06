# Geometria 2D para medir a folga entre o robô e os obstáculos (issue 05).
#
# Funções puras (sem ROS), usadas pelo medir_colisoes e pelos testes.
# Polígonos são listas de vértices (x, y) em ordem, convexos.

import math

# Contorno real do my_robot visto de cima, em relação à origem do chassis:
# a câmera vai até x = 0,205 m na frente, o rodízio de trás até x = -0,20 m,
# e as rodas até y = ±0,155 m. É um pouco menor que o footprint do Nav2
# (0,42 x 0,32 m), que tem folga de propósito.
ROBO_FRENTE = 0.205
ROBO_TRAS = 0.20
ROBO_MEIA_LARGURA = 0.155


# Vértices de um retângulo com centro (cx, cy) girado de yaw. O retângulo vai
# de -tras a +frente no eixo x dele e de -meia_largura a +meia_largura no y.
def retangulo(cx, cy, yaw, frente, tras, meia_largura):
    c, s = math.cos(yaw), math.sin(yaw)
    cantos = ((frente, meia_largura), (-tras, meia_largura),
              (-tras, -meia_largura), (frente, -meia_largura))
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in cantos]


# Contorno do robô na pose (x, y, yaw) do chassis.
def contorno_robo(x, y, yaw):
    return retangulo(x, y, yaw, ROBO_FRENTE, ROBO_TRAS, ROBO_MEIA_LARGURA)


# Distância do ponto p ao segmento ab.
def distancia_ponto_segmento(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    comprimento2 = dx * dx + dy * dy
    t = 0.0 if comprimento2 == 0 else ((p[0] - ax) * dx + (p[1] - ay) * dy) / comprimento2
    t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


# Arestas (a, b) de um polígono.
def _arestas(poligono):
    return [(poligono[i], poligono[(i + 1) % len(poligono)]) for i in range(len(poligono))]


# Verdadeiro se o ponto está dentro do polígono convexo (ou na borda).
def ponto_dentro(p, poligono):
    sinal = 0
    for a, b in _arestas(poligono):
        cruz = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cruz) < 1e-12:
            continue
        if sinal == 0:
            sinal = 1 if cruz > 0 else -1
        elif (cruz > 0) != (sinal > 0):
            return False
    return True


# Verdadeiro se dois polígonos convexos se sobrepõem (eixo separador).
def sobrepoem(a, b):
    for poligono in (a, b):
        for p, q in _arestas(poligono):
            normal = (q[1] - p[1], p[0] - q[0])
            proj_a = [normal[0] * x + normal[1] * y for x, y in a]
            proj_b = [normal[0] * x + normal[1] * y for x, y in b]
            if max(proj_a) < min(proj_b) or max(proj_b) < min(proj_a):
                return False
    return True


# Menor distância entre dois polígonos convexos (0 se encostam ou se sobrepõem).
def distancia_poligonos(a, b):
    if sobrepoem(a, b):
        return 0.0
    # Sem sobreposição, o ponto mais perto é sempre um vértice de um deles.
    return min(min(distancia_ponto_segmento(p, *aresta) for p in a for aresta in _arestas(b)),
               min(distancia_ponto_segmento(p, *aresta) for p in b for aresta in _arestas(a)))


# Menor distância entre um polígono convexo e um círculo (0 se encostam).
def distancia_poligono_circulo(poligono, cx, cy, raio):
    if ponto_dentro((cx, cy), poligono):
        return 0.0
    borda = min(distancia_ponto_segmento((cx, cy), *aresta) for aresta in _arestas(poligono))
    return max(0.0, borda - raio)


# Distância do contorno do robô a um obstáculo do dynamic_obstacles.json do
# professor, com o obstáculo na pose (x, y, yaw). Caixas usam "size"
# (comprimento no eixo x do modelo, largura no y); cilindros usam "radius".
def distancia_robo_obstaculo(robo, obstaculo, x, y, yaw):
    if obstaculo.get('shape') == 'cylinder':
        return distancia_poligono_circulo(robo, x, y, float(obstaculo['radius']))
    comprimento, largura = float(obstaculo['size'][0]), float(obstaculo['size'][1])
    caixa = retangulo(x, y, yaw, comprimento / 2, comprimento / 2, largura / 2)
    return distancia_poligonos(robo, caixa)
