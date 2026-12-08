"""Localização do my_robot no mapa do armazém: map_server + AMCL (Frente 1).

Usa o localization_launch.py do nav2_bringup (map_server + amcl + lifecycle
manager) com os parâmetros de config/amcl.yaml. Publica /map e a TF
map → odom. Rode depois do robo.launch.py:

  Terminal 1: ros2 launch warehouse_task_challenge arena.launch.py
  Terminal 2: ros2 launch robo_armazem robo.launch.py
  Terminal 3: ros2 launch robo_armazem localizacao.launch.py

A pose inicial do AMCL é HOME (0, 0, yaw 0), a mesma do spawn. Se o robô for
movido antes, corrija no RViz com "2D Pose Estimate".

Argumentos:
  mapa  (mapas/armazem.yaml instalado)  caminho do YAML do mapa
  rviz  (false)                         abre o RViz (mapa, scan, partículas)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def como_bool(texto):
    return str(texto).strip().lower() in ('1', 'true', 'yes', 'on', 'sim')


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('robo_armazem')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    mapa = LaunchConfiguration('mapa').perform(context).strip()
    if not mapa:
        mapa = os.path.join(pkg, 'mapas', 'armazem.yaml')
    mapa = os.path.abspath(os.path.expanduser(mapa))
    if not os.path.isfile(mapa):
        raise RuntimeError(
            'Mapa não encontrado: %s\n'
            'Gere o mapa com o mapeamento.launch.py, salve com o map_saver_cli em '
            'robo_armazem/mapas/armazem e rode o colcon build de novo '
            '(ou passe mapa:=<caminho/armazem.yaml>).' % mapa)

    acoes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'localization_launch.py')),
            launch_arguments={
                'map': mapa,
                'params_file': os.path.join(pkg, 'config', 'amcl.yaml'),
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_composition': 'False',
            }.items(),
        ),
    ]

    if como_bool(LaunchConfiguration('rviz').perform(context)):
        acoes.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg, 'rviz', 'robo_armazem.rviz')],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ))

    return acoes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mapa', default_value='',
                              description='YAML do mapa (vazio = mapas/armazem.yaml do pacote)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Abre o RViz com mapa, scan e partículas do AMCL'),
        OpaqueFunction(function=launch_setup),
    ])
