"""Mapeamento do armazém com slam_toolbox (projeto final, Frente 1).

Antes de rodar, no config/challenge.yaml do warehouse_task_challenge:
  simulation.mapping_mode: true    (sem os obstáculos móveis no mapa)
  mission.randomize: false

  Terminal 1: ros2 launch warehouse_task_challenge arena.launch.py
  Terminal 2: ros2 launch robo_armazem robo.launch.py teleop:=true
  Terminal 3: ros2 launch robo_armazem mapeamento.launch.py

O robô TEM que nascer em HOME (0, 0) com yaw 0 (o robo.launch.py garante):
assim o frame map coincide com o world do Gazebo e as coordenadas das
estações da prova valem direto no mapa.

Dirija devagar (no máximo ~0,3 m/s; tecla 'x' do teleop diminui a velocidade),
por todos os corredores, passando perto das 8 estações e fechando os loops.
Depois salve, com o slam_toolbox ainda rodando:
  ros2 run nav2_map_server map_saver_cli -f ~/Robotica/projeto-final/robo_armazem/mapas/armazem
e rode o colcon build de novo para o mapa ir para o install/.

Argumentos:
  rviz (true)  abre o RViz já configurado (mapa, scan, robô, TF)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('robo_armazem')

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'slam.yaml'), {'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'robo_armazem.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    lembrete = LogInfo(msg=(
        'Mapeando. Para salvar: ros2 run nav2_map_server map_saver_cli '
        '-f ~/Robotica/projeto-final/robo_armazem/mapas/armazem'))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Abre o RViz com a configuração do robo_armazem'),
        slam,
        rviz,
        lembrete,
    ])
