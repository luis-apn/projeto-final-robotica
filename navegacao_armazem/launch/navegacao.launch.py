"""Navegação autônoma do my_robot com Nav2 (projeto final, Frente 2).

Sobe SÓ a navegação: controller_server (MPPI), planner_server (NavFn),
smoother_server, behavior_server (spin, backup, wait...), bt_navigator,
waypoint_follower, velocity_smoother e o lifecycle_manager_navigation, com os
parâmetros de config/nav2_params.yaml (navigation_launch.py do nav2_bringup).
Sobe também o previsao_obstaculos.py, que prevê pelo LiDAR o caminho dos
obstáculos móveis e publica essa previsão como custo gradual para os dois
costmaps: /obstaculos_moveis/custo (previsao_layer do local) e /mapa_navegacao
(o /map com a previsão somada, lido pela static_layer do global).

NÃO sobe AMCL nem map_server. A TF map → odom e o /map vêm de outro launch:
  - integração / prova: robo_armazem/localizacao.launch.py (map_server + AMCL)
  - desenvolvimento:    navegacao_armazem/dev_slam.launch.py (slam_toolbox)

O robo_armazem/sistema.launch.py inclui este arquivo SEM argumentos, então os
valores padrão abaixo são os da prova.

Ordem de uso no desenvolvimento (cada um num terminal):
  ros2 launch warehouse_task_challenge arena.launch.py
  ros2 launch robo_armazem robo.launch.py
  ros2 launch navegacao_armazem dev_slam.launch.py
  ros2 launch navegacao_armazem navegacao.launch.py
  ros2 run navegacao_armazem testa_estacoes.py

O objetivo chega pela ação /navigate_to_pose (nav2_msgs/action/NavigateToPose),
no frame map. No RViz, use o botão "Nav2 Goal".

Argumentos:
  use_sim_time (true)   relógio do Gazebo (/clock)
  autostart    (true)   ativa os nós do Nav2 sozinho (lifecycle)
  params_file  (config/nav2_params.yaml deste pacote)
  previsao     (true)   sobe o previsao_obstaculos.py. Com false, a previsao_layer
                        do local é desligada, o global lê o /map direto e o
                        Nav2 só vê onde os obstáculos estão
  rviz         (false)  abre o RViz com mapa, costmaps, caminho e scan
  log_level    (info)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg = get_package_share_directory('navegacao_armazem')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    previsao_ligada = LaunchConfiguration('previsao')

    # Sem o nó de previsão, os costmaps não podem depender dele: a camada do
    # local (StaticLayer sem grade) nunca ficaria pronta e o global ficaria sem
    # mapa. Então desliga a previsao_layer e o global volta a ler o /map.
    parametros = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={
            'local_costmap.local_costmap.ros__parameters.previsao_layer.enabled':
                previsao_ligada,
            'global_costmap.global_costmap.ros__parameters.static_layer.map_topic':
                PythonExpression(["'/mapa_navegacao' if '", previsao_ligada,
                                  "'.lower() == 'true' else '/map'"]),
        },
        convert_types=True)

    navegacao = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': LaunchConfiguration('autostart'),
            'params_file': parametros,
            'log_level': LaunchConfiguration('log_level'),
            'use_composition': 'False',
            'use_respawn': 'False',
        }.items(),
    )

    previsao = Node(
        package='navegacao_armazem',
        executable='previsao_obstaculos.py',
        name='previsao_obstaculos',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(previsao_ligada),
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'navegacao.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Usa o relógio do Gazebo (/clock)'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Ativa os nós do Nav2 automaticamente'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml'),
                              description='YAML com os parâmetros do Nav2'),
        DeclareLaunchArgument('previsao', default_value='true',
                              description='Sobe a previsão dos obstáculos móveis pelo LiDAR'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Abre o RViz com mapa, costmaps, caminho e scan'),
        DeclareLaunchArgument('log_level', default_value='info',
                              description='Nível de log dos nós do Nav2'),
        navegacao,
        previsao,
        rviz,
    ])
