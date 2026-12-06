# Nó que mede a folga entre o robô e os obstáculos móveis (issue 05).
#
# Escolhas:
# - Usa a pose verdadeira (/gazebo/model_states) do robô e dos três obstáculos
#   do professor, SÓ para avaliar, como o erro_pose. O robô desvia só com o lidar.
# - A forma de cada obstáculo vem do dynamic_obstacles.json do professor; a do
#   robô é o contorno real (colisao.py), não o footprint do Nav2, que tem folga.
# - Um contato começa quando a folga fica abaixo de "limiar_contato" e termina
#   quando passa de limiar + 0,02 m (para um contato não virar vários).
# - Cada contato diz quem foi ao encontro de quem: "robô avançou" se o robô
#   andava na direção do obstáculo a mais de 0,05 m/s; senão "obstáculo veio".
#   Os obstáculos são teletransportados pelo professor e não param para o robô,
#   então um robô parado no caminho deles também é atingido.
#
# Uso (arena com perfil:=arena_obstaculos.yaml aberta; Ctrl+C mostra o resumo):
#   ros2 run projeto_final medir_colisoes --ros-args -p use_sim_time:=true

import json
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ModelStates
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .colisao import contorno_robo, distancia_robo_obstaculo
from .ruido import quaternion_para_rpy

# Folga abaixo da qual o robô "passou perto" (entra no resumo).
PERTO = 0.15


# Nome curto de um obstáculo do professor: challenge04_dynamic_cart_1 -> cart_1.
def nome_curto(nome):
    return nome.replace('challenge04_dynamic_', '')


# Nó que mede a folga entre o robô e cada obstáculo móvel (só para avaliar).
class MedirColisoes(Node):

    # Lê os obstáculos do JSON do professor e assina o /gazebo/model_states.
    def __init__(self):
        super().__init__('medir_colisoes')
        self.robot_name = self.declare_parameter('robot_name', 'my_robot').value
        padrao = os.path.join(get_package_share_directory('warehouse_task_challenge'),
                              'config', 'dynamic_obstacles.json')
        arquivo = self.declare_parameter('arquivo_obstaculos', padrao).value
        self.limiar = float(self.declare_parameter('limiar_contato', 0.01).value)
        # O Gazebo publica o model_states a cada passo; 50 Hz bastam para medir.
        self.periodo = 1.0 / float(self.declare_parameter('frequencia', 50.0).value)
        with open(arquivo, encoding='utf-8') as f:
            self.obstaculos = {o['name']: o for o in json.load(f)['entities']}

        self.ultimo = 0.0
        self.folga_min = {nome: math.inf for nome in self.obstaculos}
        self.em_contato = {nome: False for nome in self.obstaculos}
        self.perto = {nome: False for nome in self.obstaculos}
        self.contatos = []        # (t, obstáculo, x, y, velocidade do robô, quem)
        self.passagens_perto = {nome: 0 for nome in self.obstaculos}
        self.tempo_contato = {nome: 0.0 for nome in self.obstaculos}
        self.t_anterior = None
        self.create_subscription(ModelStates, '/gazebo/model_states', self._estados_cb, 10)
        self.get_logger().info(
            f'Medindo a folga entre "{self.robot_name}" e '
            f'{", ".join(nome_curto(n) for n in self.obstaculos)}.')

    # Segundos de simulação agora.
    def _agora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # A cada mensagem (limitado à frequência): mede a folga para cada obstáculo.
    def _estados_cb(self, msg):
        if time.monotonic() - self.ultimo < self.periodo or self.robot_name not in msg.name:
            return
        self.ultimo = time.monotonic()
        t = self._agora()
        dt = 0.0 if self.t_anterior is None else max(0.0, t - self.t_anterior)
        self.t_anterior = t

        i = msg.name.index(self.robot_name)
        p = msg.pose[i]
        xr, yr = p.position.x, p.position.y
        robo = contorno_robo(xr, yr, quaternion_para_rpy(
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)[2])
        vx, vy = msg.twist[i].linear.x, msg.twist[i].linear.y

        for nome, obstaculo in self.obstaculos.items():
            if nome not in msg.name:
                continue
            q = msg.pose[msg.name.index(nome)]
            xo, yo = q.position.x, q.position.y
            yaw = quaternion_para_rpy(
                q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w)[2]
            folga = distancia_robo_obstaculo(robo, obstaculo, xo, yo, yaw)
            self.folga_min[nome] = min(self.folga_min[nome], folga)
            self._passagem(nome, folga)
            self._contato(nome, folga, t, dt, (xr, yr), (vx, vy), (xo, yo))

    # Conta as vezes que o robô passou a menos de PERTO do obstáculo.
    def _passagem(self, nome, folga):
        if not self.perto[nome] and folga < PERTO:
            self.perto[nome] = True
            self.passagens_perto[nome] += 1
        elif self.perto[nome] and folga > PERTO + 0.05:
            self.perto[nome] = False

    # Registra o começo e a duração de cada contato.
    def _contato(self, nome, folga, t, dt, robo_xy, robo_v, obst_xy):
        if self.em_contato[nome]:
            self.tempo_contato[nome] += dt
            if folga > self.limiar + 0.02:
                self.em_contato[nome] = False
            return
        if folga >= self.limiar:
            return
        self.em_contato[nome] = True
        # Componente da velocidade do robô na direção do obstáculo.
        dx, dy = obst_xy[0] - robo_xy[0], obst_xy[1] - robo_xy[1]
        distancia = math.hypot(dx, dy) or 1.0
        indo = (robo_v[0] * dx + robo_v[1] * dy) / distancia
        quem = 'robô avançou' if indo > 0.05 else 'obstáculo veio'
        velocidade = math.hypot(*robo_v)
        self.contatos.append((t, nome, robo_xy[0], robo_xy[1], velocidade, quem))
        self.get_logger().warn(
            f'CONTATO com {nome_curto(nome)} em ({robo_xy[0]:+.2f}, {robo_xy[1]:+.2f}), '
            f'robô a {velocidade:.2f} m/s ({quem}).')

    # Resumo final: folga mínima, passagens perto e contatos de cada obstáculo.
    def resumo(self):
        print('\nFolga entre o robô e os obstáculos móveis (m):')
        print(f'{"obstáculo":<10}{"folga mín.":>11}{"perto":>7}{"contatos":>10}{"tempo":>8}')
        for nome in self.obstaculos:
            folga = self.folga_min[nome]
            texto = f'{folga:.2f}' if folga < math.inf else '-'
            n = sum(1 for c in self.contatos if c[1] == nome)
            print(f'{nome_curto(nome):<10}{texto:>11}{self.passagens_perto[nome]:>7}'
                  f'{n:>10}{self.tempo_contato[nome]:>7.1f}s')
        print(f'{len(self.contatos)} contato(s); "perto" = passagens a menos de {PERTO} m.')
        for t, nome, x, y, v, quem in self.contatos:
            print(f'  t={t:.1f} s  {nome_curto(nome)} em ({x:+.2f}, {y:+.2f}), '
                  f'robô a {v:.2f} m/s, {quem}')


# Sobe o nó e, ao parar com Ctrl+C, imprime o resumo.
def main(args=None):
    rclpy.init(args=args)
    no = MedirColisoes()
    try:
        rclpy.spin(no)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # No Ctrl+C o contexto às vezes é desligado no meio do spin e o rclpy dá
        # erro (RCLError) em vez de KeyboardInterrupt; aí só segue para o resumo.
        if rclpy.ok():
            raise
    finally:
        no.resumo()
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
