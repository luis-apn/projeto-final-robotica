#!/usr/bin/env python3
"""Dublê do Nav2: só para desenvolver a Frente 3 sem a navegação pronta.

Oferece a mesma ação que o Nav2 (/navigate_to_pose, nav2_msgs/NavigateToPose).
Em vez de planejar e dirigir o robô, ele:
  1. lê a pose atual do robô em /gazebo/model_states;
  2. espera distância / velocidade (simula o tempo de viagem), aceitando cancelamento;
  3. teleporta o robô para o objetivo com /gazebo/set_entity_state;
  4. retorna sucesso.

Como o robô é movido de verdade no Gazebo, o avaliador gera ARRIVED normalmente.
NUNCA usar na rodada oficial: o teleporte atravessa prateleiras e obstáculos.
"""
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import SetEntityState
from nav2_msgs.action import NavigateToPose


class NavStub(Node):

    def __init__(self):
        super().__init__('nav_stub')
        self.declare_parameter('robot_name', 'my_robot')
        self.declare_parameter('velocidade', 0.4)  # m/s simulados
        self.robot_name = self.get_parameter('robot_name').value
        self.velocidade = float(self.get_parameter('velocidade').value)

        grupo = ReentrantCallbackGroup()
        self.pose = None  # (x, y) do robô no Gazebo
        self.lock = threading.Lock()
        self.goal_ativo = None  # só um objetivo por vez, como o Nav2

        self.create_subscription(ModelStates, '/gazebo/model_states', self.model_states_cb, 10,
                                 callback_group=grupo)
        self.set_state = self.create_client(SetEntityState, '/gazebo/set_entity_state',
                                            callback_group=grupo)
        self.servidor = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', self.executar,
            goal_callback=self.aceitar_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=grupo)
        self.get_logger().warn('nav_stub ativo: o robô será TELEPORTADO (só desenvolvimento).')

    def model_states_cb(self, msg):
        if self.robot_name in msg.name:
            p = msg.pose[msg.name.index(self.robot_name)].position
            self.pose = (p.x, p.y)

    def aceitar_goal(self, _goal):
        # Um objetivo novo substitui o anterior (mesmo comportamento do Nav2).
        with self.lock:
            if self.goal_ativo is not None and self.goal_ativo.is_active:
                self.goal_ativo.abort()
        return GoalResponse.ACCEPT

    def executar(self, goal_handle):
        with self.lock:
            self.goal_ativo = goal_handle
        alvo = goal_handle.request.pose.pose
        resultado = NavigateToPose.Result()

        if self.pose is None:
            self.get_logger().error('Pose do robô %r desconhecida em /gazebo/model_states.' % self.robot_name)
            goal_handle.abort()
            return resultado

        distancia = math.hypot(alvo.position.x - self.pose[0], alvo.position.y - self.pose[1])
        duracao = distancia / max(self.velocidade, 1e-3)
        self.get_logger().info('Indo para (%.2f, %.2f): %.2f m, %.1f s.' %
                               (alvo.position.x, alvo.position.y, distancia, duracao))

        # Espera o "tempo de viagem", publicando feedback e conferindo cancelamento.
        inicio = time.monotonic()
        feedback = NavigateToPose.Feedback()
        while time.monotonic() - inicio < duracao:
            if not goal_handle.is_active:  # substituído por outro objetivo
                return resultado
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Objetivo cancelado.')
                return resultado
            feedback.distance_remaining = float(distancia * (1.0 - (time.monotonic() - inicio) / duracao))
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)

        # Teleporta o robô para o objetivo.
        pedido = SetEntityState.Request()
        pedido.state = EntityState()
        pedido.state.name = self.robot_name
        pedido.state.reference_frame = 'world'
        pedido.state.pose.position.x = alvo.position.x
        pedido.state.pose.position.y = alvo.position.y
        pedido.state.pose.position.z = 0.02
        pedido.state.pose.orientation = alvo.orientation
        if not self.set_state.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/gazebo/set_entity_state indisponível.')
            goal_handle.abort()
            return resultado
        resposta = self.set_state.call(pedido)  # chamada bloqueante: ok com executor multithread
        if not resposta.success or not goal_handle.is_active:
            if goal_handle.is_active:
                goal_handle.abort()
            return resultado
        goal_handle.succeed()
        self.get_logger().info('Chegou (teleporte).')
        return resultado


def main():
    rclpy.init()
    no = NavStub()
    executor = MultiThreadedExecutor()
    executor.add_node(no)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
