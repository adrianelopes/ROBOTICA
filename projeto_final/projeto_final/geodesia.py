# Conversão de (latitude, longitude, altitude) do GPS para metros (trazido da 05_01).
#
# Escolha: o galpão da AWS não tem <spherical_coordinates>, então o Gazebo
# coloca o ponto (0, 0) do mundo em latitude 0, longitude 0. Usamos essa mesma
# origem fixa aqui, assim o (x, y) do GPS cai direto no frame do mundo, que é o
# frame das estações do desafio.

import math

# Medidas da Terra no modelo WGS84 (o mesmo que o Gazebo usa).
SEMI_EIXO_MAIOR = 6378137.0                 # m
ACHATAMENTO = 1.0 / 298.257223563
EXCENTRICIDADE_2 = ACHATAMENTO * (2.0 - ACHATAMENTO)


# Passa (lat, lon em graus; alt em m) para coordenadas cartesianas centradas na Terra.
def geodetica_para_ecef(lat, lon, alt):
    phi, lam = math.radians(lat), math.radians(lon)
    sin_phi = math.sin(phi)
    n = SEMI_EIXO_MAIOR / math.sqrt(1.0 - EXCENTRICIDADE_2 * sin_phi ** 2)
    x = (n + alt) * math.cos(phi) * math.cos(lam)
    y = (n + alt) * math.cos(phi) * math.sin(lam)
    z = (n * (1.0 - EXCENTRICIDADE_2) + alt) * sin_phi
    return x, y, z


# Converte leituras do GPS em (leste, norte, cima) em metros a partir de uma origem.
class ConversorGps:

    # Guarda a origem e os senos/cossenos que a conversão usa toda hora.
    def __init__(self, lat0, lon0, alt0):
        if not -90.0 <= lat0 <= 90.0:
            raise ValueError(f'Latitude da origem fora de [-90, 90]: {lat0}.')
        self._ecef0 = geodetica_para_ecef(lat0, lon0, alt0)
        phi, lam = math.radians(lat0), math.radians(lon0)
        self._sin_phi, self._cos_phi = math.sin(phi), math.cos(phi)
        self._sin_lam, self._cos_lam = math.sin(lam), math.cos(lam)

    # Devolve (leste, norte, cima) em metros do ponto em relação à origem.
    def para_enu(self, lat, lon, alt):
        x, y, z = geodetica_para_ecef(lat, lon, alt)
        dx = x - self._ecef0[0]
        dy = y - self._ecef0[1]
        dz = z - self._ecef0[2]
        leste = -self._sin_lam * dx + self._cos_lam * dy
        norte = (-self._sin_phi * self._cos_lam * dx
                 - self._sin_phi * self._sin_lam * dy
                 + self._cos_phi * dz)
        cima = (self._cos_phi * self._cos_lam * dx
                + self._cos_phi * self._sin_lam * dy
                + self._sin_phi * dz)
        return leste, norte, cima
