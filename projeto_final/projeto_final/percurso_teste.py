# Nó que dirige o robô por uma lista fixa de pontos, para testar a
# localização (issue 02) e para mapear o galpão (issue 03).
#
# Escolha: o Nav2 só chega na issue 04, então este nó é um "motorista de
# teste". Ele usa a pose VERDADEIRA do Gazebo para dirigir; assim o percurso
# sai igual em toda execução, não depende da localização que estamos testando
# e dá para comparar uma configuração com outra. Não é para usar no desafio.
# A volta padrão passa por HOME, PACK_A, PACK_B e AUDIT, longe das estantes.
# No mapeamento, os pontos vêm de config/rota_mapeamento.yaml.

import math

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .ruido import quaternion_para_rpy

# Pontos (x, y) no frame do mundo: HOME -> PACK_A -> PACK_B -> PACK_A -> AUDIT -> HOME.
VOLTA_PADRAO = [0.0, -3.0, 1.5, -7.6, 0.0, -3.0, 0.8, -0.8, 0.0, 0.0]


# Deixa um ângulo entre -pi e pi.
def normalizar(angulo):
    return math.atan2(math.sin(angulo), math.cos(angulo))


# Segue os pontos em ordem, publicando /cmd_vel a 20 Hz.
class PercursoTeste(Node):

    # Lê os pontos e os limites de velocidade e liga os tópicos.
    def __init__(self):
        super().__init__('percurso_teste')
        self.robot_name = self.declare_parameter('robot_name', 'my_robot').value
        pontos = list(self.declare_parameter('pontos', VOLTA_PADRAO).value)
        self.voltas = int(self.declare_parameter('voltas', 1).value)
        self.v_max = float(self.declare_parameter('velocidade_max', 0.4).value)
        self.w_max = float(self.declare_parameter('giro_max', 1.0).value)
        self.tolerancia = float(self.declare_parameter('tolerancia', 0.15).value)
        # Se o robô travar (bateu, ponto inalcançável), desiste do ponto depois desse tempo.
        self.tempo_max = float(self.declare_parameter('tempo_max_ponto', 90.0).value)
        self.inicio_ponto = None

        self.pontos = list(zip(pontos[0::2], pontos[1::2])) * self.voltas
        self.indice = 0
        self.real = None
        self.terminou = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self._real_cb, 10)
        self.create_timer(0.05, self._controle)
        self.get_logger().info(f'Percurso de teste com {len(self.pontos)} pontos.')

    # Guarda a pose verdadeira do robô.
    def _real_cb(self, msg):
        if self.robot_name in msg.name:
            p = msg.pose[msg.name.index(self.robot_name)]
            q = p.orientation
            self.real = (p.position.x, p.position.y, quaternion_para_rpy(q.x, q.y, q.z, q.w)[2])

    # Controle simples: gira para o ponto e anda; ao chegar, passa ao próximo.
    def _controle(self):
        if self.real is None or self.terminou:
            return
        if self.indice >= len(self.pontos):
            self.pub.publish(Twist())
            self.terminou = True
            self.get_logger().info('Percurso concluído.')
            return
        x, y, yaw = self.real
        alvo_x, alvo_y = self.pontos[self.indice]
        distancia = math.hypot(alvo_x - x, alvo_y - y)
        # Marca quando começou a ir para este ponto (tempo de simulação).
        agora = self.get_clock().now().nanoseconds * 1e-9
        if self.inicio_ponto is None:
            self.inicio_ponto = agora
        # Chegou, ou passou de tempo_max_ponto: registra e vai ao próximo ponto.
        if distancia < self.tolerancia or agora - self.inicio_ponto > self.tempo_max:
            situacao = 'ok' if distancia < self.tolerancia else 'NÃO alcançado (tempo esgotado)'
            self.get_logger().info(
                f'Ponto {self.indice + 1}/{len(self.pontos)} '
                f'({alvo_x:+.2f}, {alvo_y:+.2f}) {situacao}.')
            self.indice += 1
            self.inicio_ponto = None
            return
        erro_angulo = normalizar(math.atan2(alvo_y - y, alvo_x - x) - yaw)
        cmd = Twist()
        cmd.angular.z = max(-self.w_max, min(self.w_max, 2.0 * erro_angulo))
        # Só anda para frente quando está quase de frente para o ponto.
        if abs(erro_angulo) < 0.3:
            cmd.linear.x = min(self.v_max, 0.8 * distancia)
        self.pub.publish(cmd)


# Sobe o nó e roda até terminar a volta (ou Ctrl+C); no fim, para o robô.
def main(args=None):
    rclpy.init(args=args)
    no = PercursoTeste()
    try:
        while rclpy.ok() and not no.terminou:
            rclpy.spin_once(no, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            no.pub.publish(Twist())
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
