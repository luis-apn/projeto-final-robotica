"""Dublê da localização para desenvolver a navegação (projeto final, Frente 2).

Enquanto não existe o mapa oficial (robo_armazem/mapas/armazem.yaml), o
slam_toolbox (online_async) faz o papel de map_server + AMCL: publica /map e a
TF map → odom. Para o Nav2 tanto faz quem publica, então o nav2_params.yaml é o
mesmo nos dois casos. Na integração, troca-se este launch pelo
robo_armazem/localizacao.launch.py.

Reaproveita o config/slam.yaml da Frente 1 (base_frame: base_link,
scan_topic: /scan, alcance 0,12 a 10 m). O robô TEM que começar em HOME
(0, 0) com yaw 0: assim o frame map coincide com o world do Gazebo e as
coordenadas das estações valem direto.

Ordem (cada um num terminal):
  ros2 launch warehouse_task_challenge arena.launch.py
  ros2 launch robo_armazem robo.launch.py
  ros2 launch navegacao_armazem dev_slam.launch.py
  ros2 launch navegacao_armazem navegacao.launch.py
  ros2 run navegacao_armazem testa_estacoes.py

Com os obstáculos móveis andando, o slam_toolbox pode deixar rastros deles no
/map. O obstacle_layer dos costmaps apaga o que o laser vê livre, mas o mapa
do SLAM é só para desenvolvimento: o oficial é gerado com mapping_mode: true.

Argumentos:
  rviz (true)  abre o RViz da navegação (mapa, costmaps, caminho, scan)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('navegacao_armazem')
    robo_armazem = get_package_share_directory('robo_armazem')

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[os.path.join(robo_armazem, 'config', 'slam.yaml'),
                    {'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'navegacao.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Abre o RViz da navegação'),
        slam,
        rviz,
    ])
