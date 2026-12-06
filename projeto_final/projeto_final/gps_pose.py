# Nó que transforma o GPS em uma posição (x, y) no frame map para o EKF global.
#
# Escolha: em vez do navsat_transform do robot_localization, usamos a conversão
# que a equipe já fez na 05_01, com a origem FIXA em latitude 0, longitude 0.
# É exatamente o (0, 0) do mundo do Gazebo (o galpão não tem
# <spherical_coordinates>), então o map nasce alinhado com o world e com as
# coordenadas das estações. O nó também desconta a distância entre a antena e o
# centro do robô, senão o EKF acharia que o robô está 12 cm atrás.

import math

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

from .geodesia import ConversorGps
from .ruido import quaternion_para_rpy

# Variância enorme para os campos que o GPS não mede (z, roll, pitch, yaw).
NAO_MEDIDO = 1e6


# Nó que converte o GPS (lat, lon, alt) em pose no frame map (/gps/pose).
class GpsPose(Node):

    # Lê os parâmetros, monta o conversor com a origem fixa e liga os tópicos.
    def __init__(self):
        super().__init__('gps_pose')
        entrada = self.declare_parameter('topico_entrada', '/gps/fix').value
        saida = self.declare_parameter('topico_saida', '/gps/pose').value
        self.frame_id = self.declare_parameter('frame_id', 'map').value
        origem = (
            self.declare_parameter('origem_lat', 0.0).value,
            self.declare_parameter('origem_lon', 0.0).value,
            self.declare_parameter('origem_alt', 0.0).value,
        )
        # Giro entre (leste, norte) e (x, y) do mundo; ver o README sobre o Gazebo.
        self.rotacao = math.radians(self.declare_parameter('rotacao_enu_deg', 0.0).value)
        # Posição da antena no chassis (x para frente, y para a esquerda), em metros.
        self.antena = (self.declare_parameter('antena_x', -0.12).value,
                       self.declare_parameter('antena_y', 0.0).value)
        # Desvio usado só se o GPS não mandar a covariância na mensagem.
        self.desvio_padrao = float(self.declare_parameter('desvio_horizontal', 0.1).value)

        self.conversor = ConversorGps(*origem)
        self.yaw = None
        self.pub = self.create_publisher(PoseWithCovarianceStamped, saida, 10)
        self.create_subscription(NavSatFix, entrada, self._fix_callback, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self._imu_callback, qos_profile_sensor_data)
        self.get_logger().info(
            f'{entrada} -> {saida} (frame {self.frame_id}, origem lat/lon/alt = {origem})')

    # Guarda o yaw mais recente da IMU, usado para descontar a posição da antena.
    def _imu_callback(self, msg):
        q = msg.orientation
        self.yaw = quaternion_para_rpy(q.x, q.y, q.z, q.w)[2]

    # Converte (lat, lon) em (x, y) do mundo, desconta a antena e publica com covariância.
    def _fix_callback(self, msg):
        if msg.status.status == NavSatStatus.STATUS_NO_FIX or self.yaw is None:
            return
        leste, norte, _ = self.conversor.para_enu(msg.latitude, msg.longitude, msg.altitude)
        c, s = math.cos(self.rotacao), math.sin(self.rotacao)
        x_antena = c * leste - s * norte
        y_antena = s * leste + c * norte

        # Centro do robô = antena menos a posição dela girada pelo yaw.
        ax, ay = self.antena
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        x = x_antena - (cy * ax - sy * ay)
        y = y_antena - (sy * ax + cy * ay)

        if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            var_x, var_y = msg.position_covariance[0], msg.position_covariance[4]
        else:
            var_x = var_y = self.desvio_padrao ** 2
        # Piso de 1 cm: sem ruído a covariância seria zero e o EKF confiaria cegamente.
        var_x, var_y = max(var_x, 1e-4), max(var_y, 1e-4)

        pose = PoseWithCovarianceStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.frame_id
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        pose.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0], cov[7] = var_x, var_y
        cov[14] = cov[21] = cov[28] = cov[35] = NAO_MEDIDO
        pose.pose.covariance = cov
        self.pub.publish(pose)


# Sobe o nó e fica rodando até o Ctrl+C.
def main(args=None):
    rclpy.init(args=args)
    no = GpsPose()
    try:
        rclpy.spin(no)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
