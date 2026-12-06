# Nó que acompanha os obstáculos móveis pelo lidar e marca no costmap onde eles
# vão estar (issue 05).
#
# Escolhas:
# - Só o /scan (regra do professor: obstáculos detectados pelo LaserScan).
# - Pontos que caem perto de algo ocupado (ou desconhecido) no mapa de
#   navegação são do galpão e são descartados; o que sobra é agrupado e
#   acompanhado pelo rastreamento.py.
# - Acompanha no frame odom (EKF local, sem os saltos do GPS) e descarta os
#   pontos do galpão no frame map (é nele que o mapa está).
# - Publica para o costmap (camada "previsao_layer" do nav2.yaml):
#     /obstaculos_moveis/previsao  nuvem de pontos com as posições previstas
#                                  de cada obstáculo móvel nos próximos segundos;
#     /obstaculos_moveis/limpar    leitura falsa de 360° que apaga a camada em
#                                  volta do robô antes de cada marcação, para a
#                                  previsão antiga não ficar como rastro.
# - Publica também /obstaculos_moveis/faixas (OccupancyGrid no frame map, igual
#   ao mapa de navegação): por onde já se viu um obstáculo móvel passar. Serve
#   para o robô não ficar parado no caminho deles (aproximacao.refugio) e,
#   pelo KeepoutFilter do costmap global, para o planejador evitar andar nelas.
# - Publica /obstaculos_moveis/scan_fixo: o /scan sem os feixes dos obstáculos
#   móveis, para a camada de obstáculos do costmap global (sem rastro deles).
# - Com prever:=false (navegacao.launch.py rastreador:=false) só repassa o /scan
#   como scan_fixo, sem previsão nem faixas: serve para comparar.
# - Não marca em cima nem em volta do próprio robô (RAIO_LIVRE): com o robô
#   "dentro" da previsão, o DWB acha toda trajetória em colisão, até ficar
#   parado, e não consegue sair do caminho.
#
# Uso: sobe no navegacao.launch.py.

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .conferir_mapa import carregar_mapa
from .rastreamento import (MapaGalpao, Rastreador, agrupar, compor, marcar_disco, no_frame,
                           pontos_soltos, sem_moveis)
from .ruido import quaternion_para_rpy

# Pontos do lidar mais longe que isso não entram (menos ruído, menos conta).
ALCANCE = 6.0
# Previsões mais longe do robô que isso não são marcadas, e a leitura de limpeza
# alcança um pouco além, para apagar tudo o que foi marcado.
ALCANCE_PREVISAO = 4.5
ALCANCE_LIMPEZA = 5.0
# Raio em volta do centro do robô onde não se marca previsão: o robô girando
# parado (0,29 m) mais um pouco. Só o retângulo do robô deixava a borda da
# previsão embaixo dele ao girar, e o DWB achava toda trajetória em colisão
# (cerca de 130 vezes por rodada, mas ele só parava e seguia). Com 0,45 m o
# carrinho chegando perto deixava de ser previsto justamente quando importava, e
# bateu no robô. O obstáculo visto continua no costmap pela camada normal do lidar.
RAIO_LIVRE = 0.32
# Margem em volta de cada ponto visto de obstáculo móvel ao marcar as faixas.
MARGEM_FAIXA = 0.10
# Valor das faixas na OccupancyGrid (0 a 100). O KeepoutFilter do costmap global
# converte em custo (90 -> 229 de 254; 253 já bloquearia) e só aumenta o custo da
# célula: o planejador prefere caminhos fora das faixas e as atravessa de frente,
# pelo lado mais curto. Atravessando na diagonal, o carrinho chegava pela traseira
# do robô, fora dos 180° do lidar (com 50 ainda aconteceu). Fora das faixas vai -1
# (ignorado pelo filtro).
VALOR_FAIXA = 90
# Borda de LARGURA_BORDA em volta das faixas, com custo menor (60 -> 152). O
# planejador traça o caminho do centro do robô: sem a borda, ele andava colado na
# faixa com meio robô dentro dela, e o carrinho bateu na ponta. Quem lê a grade
# (testar_estacoes) só considera faixa o que tem VALOR_FAIXA.
VALOR_BORDA = 60
LARGURA_BORDA = 0.25


# (x, y, yaw) de uma TransformStamped.
def pose2d(t: TransformStamped):
    r = t.transform.rotation
    return (t.transform.translation.x, t.transform.translation.y,
            quaternion_para_rpy(r.x, r.y, r.z, r.w)[2])


# Nó do rastreador: lidar -> obstáculos móveis -> previsão, faixas e scan sem eles.
class RastreadorObstaculos(Node):

    # Carrega o mapa, prepara a distância até o galpão e liga /scan, TF e saídas.
    def __init__(self):
        super().__init__('rastreador_obstaculos')
        mapa_yaml = self.declare_parameter('mapa', '').value
        self.frame_odom = self.declare_parameter('frame_odom', 'odom').value
        self.frame_mapa = self.declare_parameter('frame_mapa', 'map').value
        self.frame_base = self.declare_parameter('frame_base', 'chassis').value
        self.horizonte = float(self.declare_parameter('horizonte', 2.0).value)
        self.prever = bool(self.declare_parameter('prever', True).value)

        imagem, resolucao, origem = carregar_mapa(mapa_yaml)
        self.mapa = MapaGalpao(imagem, resolucao, origem)
        # Faixas aprendidas: mesma grade do mapa de navegação (linha 0 no topo).
        self.faixas = np.zeros((self.mapa.altura, self.mapa.largura), dtype=np.uint8)
        self.faixas_mudou = True   # publica a grade vazia logo no início (o filtro espera)
        qos_faixas = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_faixas = self.create_publisher(OccupancyGrid, '/obstaculos_moveis/faixas',
                                                qos_faixas)
        self.create_timer(1.0, self._publicar_faixas)

        self.rastreador = Rastreador()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Leituras esperando a TF do seu instante (o EKF publica um pouco depois do scan).
        self.fila = []
        self.descartadas = self.processadas = 0
        self.pub_previsao = self.create_publisher(PointCloud2, '/obstaculos_moveis/previsao', 10)
        self.pub_limpar = self.create_publisher(LaserScan, '/obstaculos_moveis/limpar', 10)
        self.pub_fixo = self.create_publisher(LaserScan, '/obstaculos_moveis/scan_fixo',
                                              qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_timer(0.02, self._processar_fila)
        self.create_timer(30.0, self._relatorio)
        self.moveis_antes = set()
        if self.prever:
            self.get_logger().info(f'Rastreando obstáculos móveis (mapa {mapa_yaml}).')
        else:
            self.get_logger().warn('prever:=false: só repassando o /scan, sem previsão.')

    # Pose 2D de "filho" em "pai" no instante exato do scan, sem esperar. Sem cair
    # para a TF mais recente: com o robô girando, uma TF de outro instante põe as
    # paredes fora do mapa, e elas viram "obstáculos móveis" falsos (aconteceu no
    # teste). Esperar com timeout dentro do callback também não serve: a TF só
    # chega quando o callback termina.
    def _pose(self, pai, filho, quando):
        try:
            return pose2d(self.tf_buffer.lookup_transform(pai, filho, quando))
        except TransformException:
            return None

    # Guarda a leitura até a TF do instante dela chegar.
    def _scan_cb(self, scan):
        if self.prever:
            self.fila.append(scan)
        else:
            self.pub_fixo.publish(scan)

    # Processa as leituras cuja TF já chegou; descarta as que esperaram demais.
    def _processar_fila(self):
        agora = self.get_clock().now()
        while self.fila:
            scan = self.fila[0]
            quando = Time.from_msg(scan.header.stamp)
            poses = self._poses(scan.header.frame_id, quando)
            if poses is None:
                if (agora - quando).nanoseconds * 1e-9 > 0.5:
                    self.fila.pop(0)
                    self.descartadas += 1
                    continue
                break  # ainda esperando a TF desta (e das seguintes)
            self.fila.pop(0)
            self._processar(scan, quando, *poses)

    # Poses do lidar no odom e no map, e do robô no odom, no instante do scan.
    def _poses(self, frame, quando):
        poses = (self._pose(self.frame_odom, frame, quando),
                 self._pose(self.frame_mapa, frame, quando),
                 self._pose(self.frame_odom, self.frame_base, quando),
                 self._pose(self.frame_mapa, self.frame_odom, quando))
        return None if None in poses else poses

    # Mostra quantas leituras foram usadas e quantas ficaram sem TF.
    def _relatorio(self):
        self.get_logger().info(
            f'{self.processadas} leituras usadas, {self.descartadas} sem TF; '
            f'{len(self.rastreador.moveis())} obstáculo(s) móvel(is) agora.')

    # Cada leitura: separa o que não é galpão, agrupa, rastreia e publica a previsão.
    def _processar(self, scan, quando, odom_lidar, mapa_lidar, odom_base, mapa_odom):
        self.processadas += 1
        alcances = np.array(scan.ranges, dtype=float)
        angulos = scan.angle_min + scan.angle_increment * np.arange(len(alcances))
        pontos = pontos_soltos(alcances, angulos, min(scan.range_max, ALCANCE),
                               self.mapa, mapa_lidar, odom_lidar)

        # O lidar vê livre o ponto (x, y) do frame odom se ele está no campo de visão
        # e o feixe naquela direção vai além dele.
        def visivel_livre(x, y):
            lx, ly = no_frame(odom_lidar, x, y)
            d, ang = math.hypot(lx, ly), math.atan2(ly, lx)
            if d > ALCANCE - 0.5 or not scan.angle_min + 0.1 < ang < scan.angle_max - 0.1:
                return False
            i = int(round((ang - scan.angle_min) / scan.angle_increment))
            vizinhos = alcances[max(0, i - 2):i + 3]
            vizinhos = np.where(np.isfinite(vizinhos), vizinhos, scan.range_max)
            return bool(vizinhos.min() > d + 0.3)

        t = quando.nanoseconds * 1e-9
        self.rastreador.atualizar(t, agrupar(pontos), visivel_livre)
        self._avisar_moveis()
        # Faixas: os pontos do lidar de cada obstáculo móvel VISTO nesta leitura (não
        # a previsão), com uma margem. Um disco em volta do centro da face vista
        # alargava a faixa uns 0,5 m para o lado do robô; os pontos não, e as faces
        # do carrinho cobrem a largura dela enquanto ele anda.
        for o in self.rastreador.moveis():
            if o.visto == t:
                for px, py in o.pontos:
                    x, y, _ = compor(mapa_odom, (px, py, 0.0))
                    marcar_disco(self.faixas, x, y, MARGEM_FAIXA, self.mapa.resolucao,
                                 self.mapa.origem)
                self.faixas_mudou = True
        if rclpy.ok():  # no Ctrl+C o contexto some e o publish daria erro
            self._publicar(scan.header.stamp, t, odom_base, mapa_odom)
            fixo = scan
            fixo.ranges = sem_moveis(alcances, angulos, odom_lidar, self.rastreador.moveis(), t,
                                     scan.range_max - 0.01).tolist()
            self.pub_fixo.publish(fixo)

    # Mostra no log quando um obstáculo passa a ser móvel ou some.
    def _avisar_moveis(self):
        agora = {o.ident: o for o in self.rastreador.moveis()}
        for ident in agora.keys() - self.moveis_antes:
            o = agora[ident]
            self.get_logger().info(
                f'Obstáculo móvel {ident} em ({o.x:+.2f}, {o.y:+.2f}) (odom), '
                f'{o.velocidade():.2f} m/s, raio {o.raio:.2f} m.')
        self.moveis_antes = set(agora)

    # Publica as faixas aprendidas (se mudaram) no formato do mapa de navegação.
    def _publicar_faixas(self):
        if not self.faixas_mudou:
            return
        self.faixas_mudou = False
        grade = OccupancyGrid()
        grade.header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_mapa)
        grade.info.resolution = float(self.mapa.resolucao)
        grade.info.height, grade.info.width = self.faixas.shape
        grade.info.origin.position.x = float(self.mapa.origem[0])
        grade.info.origin.position.y = float(self.mapa.origem[1])
        grade.info.origin.orientation.w = 1.0
        # OccupancyGrid começa na linha de baixo (y menor); a grade, na de cima.
        # Paredes ficam de fora: lá o custo já é máximo.
        faixa = self.faixas.astype(bool)
        borda = distance_transform_edt(~faixa) * self.mapa.resolucao <= LARGURA_BORDA
        livre = self.mapa.distancia > 0
        valores = np.full(faixa.shape, -1, dtype=np.int8)
        valores[borda & livre] = VALOR_BORDA
        valores[faixa & livre] = VALOR_FAIXA
        grade.data = np.flipud(valores).ravel().tolist()
        self.pub_faixas.publish(grade)

    # Publica a limpeza (antes) e a previsão, com o mesmo instante do scan.
    def _publicar(self, stamp, t, odom_base, mapa_odom):
        limpar = LaserScan()
        limpar.header = Header(stamp=stamp, frame_id=self.frame_base)
        n = 720
        limpar.angle_min, limpar.angle_max = -math.pi, math.pi - 2 * math.pi / n
        limpar.angle_increment = 2 * math.pi / n
        limpar.range_min, limpar.range_max = 0.0, ALCANCE_LIMPEZA + 1.0
        limpar.ranges = [ALCANCE_LIMPEZA] * n
        self.pub_limpar.publish(limpar)

        pontos = []

        # Ponto do frame odom numa faixa conhecida (célula da grade de faixas).
        def na_faixa(x, y):
            mx, my, _ = compor(mapa_odom, (x, y, 0.0))
            c = int(math.floor((mx - self.mapa.origem[0]) / self.mapa.resolucao))
            li = self.mapa.altura - 1 - int(math.floor((my - self.mapa.origem[1])
                                                       / self.mapa.resolucao))
            return (0 <= c < self.mapa.largura and 0 <= li < self.mapa.altura
                    and bool(self.faixas[li, c]))

        for x, y in self.rastreador.previsao(t, horizonte=self.horizonte, na_faixa=na_faixa):
            lx, ly = no_frame(odom_base, x, y)
            if not RAIO_LIVRE <= math.hypot(lx, ly) <= ALCANCE_PREVISAO:
                continue
            pontos.append((x, y, 0.5))
        nuvem = point_cloud2.create_cloud_xyz32(
            Header(stamp=stamp, frame_id=self.frame_odom), pontos)
        self.pub_previsao.publish(nuvem)


# Sobe o nó.
def main(args=None):
    rclpy.init(args=args)
    no = RastreadorObstaculos()
    try:
        rclpy.spin(no)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
