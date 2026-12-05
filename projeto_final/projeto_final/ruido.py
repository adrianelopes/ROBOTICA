# Ruído na orientação da IMU (trazido da prática 05_01).
#
# Escolha: o Gazebo só põe ruído na velocidade angular e na aceleração da IMU;
# a orientação sai perfeita. Para o EKF não receber um yaw "mágico", somamos
# aqui um ruído gaussiano em roll, pitch e yaw.

import math
import random


# Converte um quaternion (x, y, z, w) em ângulos (roll, pitch, yaw) em radianos.
def quaternion_para_rpy(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    seno_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(seno_pitch)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


# Faz o caminho contrário: ângulos (roll, pitch, yaw) viram quaternion (x, y, z, w).
def rpy_para_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


# Soma um ruído gaussiano (desvios em rad) a cada ângulo do quaternion.
def perturbar_quaternion(quaternion, desvios, rng=random):
    roll, pitch, yaw = quaternion_para_rpy(*quaternion)
    return rpy_para_quaternion(roll + rng.gauss(0.0, desvios[0]),
                               pitch + rng.gauss(0.0, desvios[1]),
                               yaw + rng.gauss(0.0, desvios[2]))
