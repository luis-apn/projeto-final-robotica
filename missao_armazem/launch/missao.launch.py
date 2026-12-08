"""Sobe a árvore da missão (Frente 3).

Uso:
  ros2 launch missao_armazem missao.launch.py              # oficial: Nav2 + localização
  ros2 launch missao_armazem missao.launch.py stub:=true   # desenvolvimento: nav_stub + pose do Gazebo

Antes, o avaliador (arena.launch.py) e o robô já precisam estar rodando.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pacote = get_package_share_directory('missao_armazem')
    parametros = os.path.join(pacote, 'config', 'missao.yaml')
    stub = LaunchConfiguration('stub')
    missao = _no_missao(stub, parametros)

    return LaunchDescription([
        DeclareLaunchArgument('stub', default_value='false',
                              description='true: usa o nav_stub (teleporte) no lugar do Nav2. NUNCA na rodada oficial.'),
        DeclareLaunchArgument('velocidade_stub', default_value='0.4',
                              description='Velocidade simulada do nav_stub (m/s)'),

        Node(package='missao_armazem', executable='nav_stub.py', name='nav_stub', output='screen',
             condition=IfCondition(stub),
             parameters=[{'use_sim_time': True, 'robot_name': 'my_robot',
                          'velocidade': LaunchConfiguration('velocidade_stub')}]),

        missao,
        # Quando a prova termina e a árvore encerra, fecha o launch inteiro (nav_stub junto).
        RegisterEventHandler(OnProcessExit(target_action=missao, on_exit=[EmitEvent(event=Shutdown())])),
    ])


def _no_missao(stub, parametros):
    return Node(package='missao_armazem', executable='missao_bt', name='missao_bt', output='screen',
             emulate_tty=True,
             parameters=[parametros,
                         # Com o stub não há localização: usa a pose do Gazebo.
                         {'fonte_pose': PythonExpression(["'gazebo' if '", stub, "' == 'true' else 'tf'"])}])
