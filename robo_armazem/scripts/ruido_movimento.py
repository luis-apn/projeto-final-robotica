#!/usr/bin/env python3
"""Ruído no movimento do my_robot (projeto final, Frente 1).

O robô das práticas só tinha ruído nos sensores. Este nó acrescenta incerteza
no movimento, em dois pontos:

1. Atuação: /cmd_vel → /cmd_vel_ruidoso
   O diff_drive_controller escuta /cmd_vel_ruidoso (remap no URDF), então o
   robô nunca executa exatamente o comando do Nav2 ou do teleop:
       v' = v·(1 + ε_v)              ε_v ~ N(0, std_v_rel)
       w' = w·(1 + ε_w) + ε_b        ε_w ~ N(0, std_w_rel), ε_b ~ N(0, std_w_abs)
   Comando zero passa zero: robô parado continua parado.

2. Odometria: /odom → /odom_ruidosa
   Erro nas velocidades medidas pelos encoders, com erro de escala e viés no
   giro (erros sistemáticos fazem a odometria derivar de verdade):
       vx' = escala_v·vx + N(0, std_vx_rel·|vx| + std_vx_abs)
       wz' = wz + vies_wz + N(0, std_wz_rel·|wz| + std_wz_abs)
   (os termos *_abs e o viés só valem com o robô em movimento)
   A pose de /odom_ruidosa é integrada a partir dessas velocidades (dead
   reckoning), então o erro acumula como num robô real e dá para ver a deriva
   no PlotJuggler contra o /ground_truth. O EKF usa só as velocidades.

Com habilitar=false o nó só repassa as mensagens. Ele precisa estar sempre
rodando, porque o diff_drive_controller só escuta /cmd_vel_ruidoso.
"""
import math
import random

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

# Abaixo disso a velocidade conta como zero (robô parado)
LIMIAR_PARADO = 1e-3


def yaw_do_quaternio(q):
    """Ângulo em torno de z de um quatérnio (x, y, z, w)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normaliza_angulo(a):
    """Leva o ângulo para o intervalo (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


class RuidoMovimento(Node):

    def __init__(self):
        super().__init__('ruido_movimento')

        self.habilitar = self.declare_parameter('habilitar', True).value
        semente = self.declare_parameter('semente', -1).value
        # Atuação
        self.std_v_rel = self.declare_parameter('std_v_rel', 0.05).value
        self.std_w_rel = self.declare_parameter('std_w_rel', 0.05).value
        self.std_w_abs = self.declare_parameter('std_w_abs', 0.02).value
        # Odometria
        self.std_vx_rel = self.declare_parameter('std_vx_rel', 0.05).value
        self.std_vx_abs = self.declare_parameter('std_vx_abs', 0.005).value
        self.std_wz_rel = self.declare_parameter('std_wz_rel', 0.05).value
        self.std_wz_abs = self.declare_parameter('std_wz_abs', 0.01).value
        self.escala_v = self.declare_parameter('escala_v', 1.0).value
        self.vies_wz = self.declare_parameter('vies_wz', 0.0).value

        self.rng = random.Random(None if semente < 0 else semente)

        # Pose integrada com as velocidades ruidosas (dead reckoning)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.ultimo_t = None

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_ruidoso', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom_ruidosa', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        if self.habilitar:
            self.get_logger().info(
                'Ruído no movimento LIGADO: atuação (v %.0f%%, w %.0f%% + %.3f rad/s), '
                'odometria (vx %.0f%% + %.3f m/s, wz %.0f%% + %.3f rad/s, '
                'escala %.3f, viés %.4f rad/s)' % (
                    100 * self.std_v_rel, 100 * self.std_w_rel, self.std_w_abs,
                    100 * self.std_vx_rel, self.std_vx_abs,
                    100 * self.std_wz_rel, self.std_wz_abs,
                    self.escala_v, self.vies_wz))
        else:
            self.get_logger().info('Ruído no movimento DESLIGADO: só repassando as mensagens')

    # ------------------------------------------------------------------
    # 1. Atuação
    # ------------------------------------------------------------------
    def cmd_callback(self, msg):
        saida = Twist()
        saida.linear.x = msg.linear.x
        saida.angular.z = msg.angular.z

        movendo = abs(msg.linear.x) > LIMIAR_PARADO or abs(msg.angular.z) > LIMIAR_PARADO
        if self.habilitar and movendo:
            saida.linear.x = msg.linear.x * (1.0 + self.rng.gauss(0.0, self.std_v_rel))
            saida.angular.z = (msg.angular.z * (1.0 + self.rng.gauss(0.0, self.std_w_rel))
                               + self.rng.gauss(0.0, self.std_w_abs))

        self.pub_cmd.publish(saida)

    # ------------------------------------------------------------------
    # 2. Odometria
    # ------------------------------------------------------------------
    def odom_callback(self, msg):
        if not self.habilitar:
            self.pub_odom.publish(msg)
            return

        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.ultimo_t is None or t < self.ultimo_t:
            # Primeira mensagem (ou o tempo voltou, ex.: reset da simulação):
            # recomeça a integração na pose da odometria original.
            p = msg.pose.pose
            self.x, self.y = p.position.x, p.position.y
            self.yaw = yaw_do_quaternio(p.orientation)
            self.ultimo_t = t

        vx = msg.twist.twist.linear.x
        wz = msg.twist.twist.angular.z
        movendo = abs(vx) > LIMIAR_PARADO or abs(wz) > LIMIAR_PARADO

        sigma_vx = self.std_vx_rel * abs(vx) + (self.std_vx_abs if movendo else 0.0)
        sigma_wz = self.std_wz_rel * abs(wz) + (self.std_wz_abs if movendo else 0.0)
        vx_r = self.escala_v * vx + self.rng.gauss(0.0, sigma_vx)
        wz_r = wz + (self.vies_wz if movendo else 0.0) + self.rng.gauss(0.0, sigma_wz)

        # Integra a pose com as velocidades ruidosas (ponto médio no rumo)
        dt = t - self.ultimo_t
        self.ultimo_t = t
        if 0.0 < dt < 1.0:
            yaw_medio = self.yaw + 0.5 * wz_r * dt
            self.x += vx_r * math.cos(yaw_medio) * dt
            self.y += vx_r * math.sin(yaw_medio) * dt
            self.yaw = normaliza_angulo(self.yaw + wz_r * dt)

        saida = Odometry()
        saida.header = msg.header
        saida.child_frame_id = msg.child_frame_id
        saida.pose.pose.position.x = self.x
        saida.pose.pose.position.y = self.y
        saida.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        saida.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        saida.pose.covariance = msg.pose.covariance
        saida.twist.twist.linear.x = vx_r
        saida.twist.twist.angular.z = wz_r

        # Covariância da velocidade coerente com o ruído injetado: o EKF pesa
        # a odometria de acordo com ela. Matriz 6x6 em linha:
        # índice 0 = vx, 7 = vy, 14 = vz, 21/28/35 = vroll/vpitch/vyaw.
        cov = [0.0] * 36
        cov[0] = sigma_vx ** 2 + 1e-4
        cov[7] = 1e-4          # vy ≈ 0 (restrição não holonômica)
        cov[14] = 1e-6
        cov[21] = 1e-6
        cov[28] = 1e-6
        cov[35] = sigma_wz ** 2 + 1e-4
        saida.twist.covariance = cov

        self.pub_odom.publish(saida)


def main():
    rclpy.init()
    node = RuidoMovimento()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
