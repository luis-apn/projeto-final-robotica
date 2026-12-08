#!/usr/bin/env python3
"""Erro da localização em relação à pose real (projeto final, Frente 1).

Compara a pose estimada, dada pela TF frame_global → base_link (por padrão
map → base_link, que é a saída do AMCL + EKF), com a pose real do Gazebo em
/ground_truth (plugin p3d do URDF, frame world). O mapa foi feito com o robô
saindo de HOME com yaw 0, então map e world coincidem e a comparação é direta.

Publica, para o PlotJuggler:
  /erro_localizacao/posicao    std_msgs/Float64      erro de posição (m)
  /erro_localizacao/rumo       std_msgs/Float64      erro de rumo (graus)
  /pose2d_real                 geometry_msgs/Pose2D  pose do Gazebo
  /pose2d_estimada             geometry_msgs/Pose2D  pose estimada
E imprime no terminal o erro atual, médio, RMS e máximo a cada periodo_log
segundos, e um resumo final ao fechar (Ctrl+C).

Com frame_global:=odom mede a deriva da odometria (EKF), sem a correção do
AMCL:
  ros2 run robo_armazem erro_localizacao.py --ros-args -p frame_global:=odom

O /ground_truth é usado só aqui, para avaliar. Nunca no controle nem na
navegação.
"""
import math

import rclpy
from geometry_msgs.msg import Pose2D
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_do_quaternio(q):
    """Ângulo em torno de z de um quatérnio (x, y, z, w)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class ErroLocalizacao(Node):

    def __init__(self):
        super().__init__('erro_localizacao')
        self.frame_global = self.declare_parameter('frame_global', 'map').value
        self.frame_robo = self.declare_parameter('frame_robo', 'base_link').value
        topico_real = self.declare_parameter('topico_real', '/ground_truth').value
        taxa = self.declare_parameter('taxa', 10.0).value
        periodo_log = self.declare_parameter('periodo_log', 5.0).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.real = None        # (x, y, yaw) mais recente do Gazebo
        self.n = 0
        self.soma = 0.0
        self.soma_quad = 0.0
        self.maximo = 0.0
        self.soma_rumo = 0.0
        self.maximo_rumo = 0.0
        self.ultimo = (0.0, 0.0)

        self.pub_pos = self.create_publisher(Float64, '/erro_localizacao/posicao', 10)
        self.pub_rumo = self.create_publisher(Float64, '/erro_localizacao/rumo', 10)
        self.pub_real = self.create_publisher(Pose2D, '/pose2d_real', 10)
        self.pub_est = self.create_publisher(Pose2D, '/pose2d_estimada', 10)
        self.create_subscription(Odometry, topico_real, self.real_callback, 10)

        self.create_timer(1.0 / taxa, self.medir)
        self.create_timer(periodo_log, self.imprimir)
        self.get_logger().info(
            'Comparando TF %s → %s com %s' % (self.frame_global, self.frame_robo, topico_real))

    def real_callback(self, msg):
        p = msg.pose.pose
        self.real = (p.position.x, p.position.y, yaw_do_quaternio(p.orientation))

    def medir(self):
        if self.real is None:
            return
        try:
            # Time() = transformação mais recente disponível
            tf = self.tf_buffer.lookup_transform(self.frame_global, self.frame_robo, Time())
        except TransformException as erro:
            self.get_logger().warn('Sem TF %s → %s ainda: %s' % (
                self.frame_global, self.frame_robo, erro), throttle_duration_sec=5.0)
            return

        x_est = tf.transform.translation.x
        y_est = tf.transform.translation.y
        yaw_est = yaw_do_quaternio(tf.transform.rotation)
        x_real, y_real, yaw_real = self.real

        erro_pos = math.hypot(x_est - x_real, y_est - y_real)
        erro_rumo = abs(math.degrees(math.atan2(math.sin(yaw_est - yaw_real),
                                                math.cos(yaw_est - yaw_real))))

        self.n += 1
        self.soma += erro_pos
        self.soma_quad += erro_pos ** 2
        self.maximo = max(self.maximo, erro_pos)
        self.soma_rumo += erro_rumo
        self.maximo_rumo = max(self.maximo_rumo, erro_rumo)
        self.ultimo = (erro_pos, erro_rumo)

        self.pub_pos.publish(Float64(data=erro_pos))
        self.pub_rumo.publish(Float64(data=erro_rumo))
        self.pub_real.publish(Pose2D(x=x_real, y=y_real, theta=yaw_real))
        self.pub_est.publish(Pose2D(x=x_est, y=y_est, theta=yaw_est))

    def resumo(self):
        if self.n == 0:
            return 'nenhuma amostra ainda (falta /ground_truth ou TF)'
        return ('posição: atual %.3f m | média %.3f m | RMS %.3f m | máx %.3f m  ||  '
                'rumo: atual %.1f° | médio %.1f° | máx %.1f°  (%d amostras)' % (
                    self.ultimo[0], self.soma / self.n, math.sqrt(self.soma_quad / self.n),
                    self.maximo, self.ultimo[1], self.soma_rumo / self.n,
                    self.maximo_rumo, self.n))

    def imprimir(self):
        self.get_logger().info(self.resumo())


def main():
    rclpy.init()
    node = ErroLocalizacao()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    # Resumo final no terminal (usar no README e na apresentação)
    print('[erro_localizacao] Resumo final (%s → %s): %s' % (
        node.frame_global, node.frame_robo, node.resumo()))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
