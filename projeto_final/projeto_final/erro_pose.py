# Nó que mede o erro da localização comparando com a pose verdadeira do Gazebo.
#
# Escolha: a pose verdadeira (/gazebo/model_states) é usada SÓ para avaliar,
# nunca para o robô se localizar. Comparamos três estimativas, para mostrar o
# ganho de cada etapa:
#   - rodas:      /odom do diff_drive_controller (só encoder)
#   - ekf_local:  /odometry/filtered (rodas + IMU), frame odom
#   - ekf_global: TF map -> chassis (rodas + IMU + GPS)
# As duas primeiras começam em (0, 0) no frame odom, que nasce onde o robô
# nasceu; para comparar com o mundo, somamos a pose de nascimento (padrão HOME).
# Também serve para conferir a chegada às estações (tolerância do desafio = 0,65 m).

import csv
import math
import os

from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .ruido import quaternion_para_rpy

FONTES = ('rodas', 'ekf_local', 'ekf_global')


# Devolve o yaw (rad) de um quaternion do ROS.
def yaw_de(q):
    return quaternion_para_rpy(q.x, q.y, q.z, q.w)[2]


# Leva uma pose (x, y, yaw) do frame odom para o mundo, usando a pose inicial.
def compor(inicio, x, y, yaw):
    x0, y0, yaw0 = inicio
    c, s = math.cos(yaw0), math.sin(yaw0)
    return x0 + c * x - s * y, y0 + s * x + c * y, yaw0 + yaw


# Nó que compara as três estimativas com a pose verdadeira e guarda o erro.
class ErroPose(Node):

    # Lê os parâmetros, liga os tópicos, a TF e o relógio do relatório.
    def __init__(self):
        super().__init__('erro_pose')
        self.robot_name = self.declare_parameter('robot_name', 'my_robot').value
        self.frame_mapa = self.declare_parameter('frame_mapa', 'map').value
        self.frame_base = self.declare_parameter('frame_base', 'chassis').value
        periodo = float(self.declare_parameter('periodo_relatorio', 2.0).value)
        arquivo = self.declare_parameter('arquivo_csv', '').value
        # Onde o robô nasceu (mesmos x, y, yaw do robo.launch.py; HOME = 0, 0, 0).
        self.inicio = (self.declare_parameter('inicio_x', 0.0).value,
                       self.declare_parameter('inicio_y', 0.0).value,
                       self.declare_parameter('inicio_yaw', 0.0).value)

        self.real = None          # pose verdadeira atual (x, y, yaw)
        self.estimativas = {}     # última pose de cada fonte, já no mundo
        self.erros = {f: [] for f in FONTES}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(ModelStates, '/gazebo/model_states', self._real_cb, 10)
        self.create_subscription(Odometry, '/odom', self._rodas_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._local_cb, 10)
        self.create_timer(periodo, self._relatorio)

        self.csv = None
        if arquivo:
            # Cria a pasta do CSV se ela ainda não existir (ex.: resultados/erro.csv).
            pasta = os.path.dirname(arquivo)
            if pasta:
                os.makedirs(pasta, exist_ok=True)
            self.csv_arquivo = open(arquivo, 'w', newline='', encoding='utf-8')
            self.csv = csv.writer(self.csv_arquivo)
            self.csv.writerow(['t', 'x_real', 'y_real'] + [f'erro_{f}' for f in FONTES])
        self.get_logger().info(f'Medindo o erro de localização do modelo "{self.robot_name}".')

    # Guarda a pose verdadeira do robô.
    def _real_cb(self, msg):
        if self.robot_name not in msg.name:
            return
        p = msg.pose[msg.name.index(self.robot_name)]
        self.real = (p.position.x, p.position.y, yaw_de(p.orientation))

    # Odometria só das rodas, levada para o mundo.
    def _rodas_cb(self, msg):
        self._guardar_odom('rodas', msg)

    # Saída do EKF local (rodas + IMU), levada para o mundo.
    def _local_cb(self, msg):
        self._guardar_odom('ekf_local', msg)

    # Converte uma Odometry do frame odom para o mundo e guarda.
    def _guardar_odom(self, fonte, msg):
        p = msg.pose.pose
        self.estimativas[fonte] = compor(
            self.inicio, p.position.x, p.position.y, yaw_de(p.orientation))

    # Lê a TF map -> chassis, que é a resposta final da localização.
    def _ler_ekf_global(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame_mapa, self.frame_base, Time())
        except TransformException:
            return
        tr = t.transform.translation
        self.estimativas['ekf_global'] = (tr.x, tr.y, yaw_de(t.transform.rotation))

    # A cada período: calcula o erro de cada fonte, mostra na tela e grava no CSV.
    def _relatorio(self):
        if self.real is None:
            self.get_logger().warn('Ainda sem /gazebo/model_states do robô.')
            return
        self._ler_ekf_global()
        xr, yr, _ = self.real
        linha = []
        partes = []
        for fonte in FONTES:
            if fonte not in self.estimativas:
                linha.append('')
                partes.append(f'{fonte}=  --  ')
                continue
            xe, ye, _ = self.estimativas[fonte]
            erro = math.hypot(xe - xr, ye - yr)
            self.erros[fonte].append(erro)
            linha.append(f'{erro:.3f}')
            partes.append(f'{fonte}={erro:.2f} m')
        self.get_logger().info(f'real=({xr:+.2f}, {yr:+.2f}) | erro: ' + '  '.join(partes))
        if self.csv:
            t = self.get_clock().now().nanoseconds * 1e-9
            self.csv.writerow([f'{t:.2f}', f'{xr:.3f}', f'{yr:.3f}'] + linha)
            self.csv_arquivo.flush()

    # Resumo final: erro médio, máximo e o último de cada fonte.
    def resumo(self):
        print('\nResumo do erro de posição (m):')
        print(f'{"fonte":<12}{"médio":>8}{"máximo":>9}{"final":>8}')
        for fonte in FONTES:
            e = self.erros[fonte]
            if e:
                print(f'{fonte:<12}{sum(e) / len(e):>8.3f}{max(e):>9.3f}{e[-1]:>8.3f}')
            else:
                print(f'{fonte:<12}{"sem dados":>25}')


# Sobe o nó e, ao parar com Ctrl+C, imprime o resumo.
def main(args=None):
    rclpy.init(args=args)
    no = ErroPose()
    try:
        rclpy.spin(no)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        no.resumo()
        if no.csv:
            no.csv_arquivo.close()
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
