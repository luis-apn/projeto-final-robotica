"""Coloca o my_robot dentro do armazém da prova (projeto final, Frente 1).

O mundo (Gazebo + armazém AWS + avaliador) é aberto ANTES pelo pacote do
professor; este launch NÃO abre o Gazebo:
  Terminal 1: ros2 launch warehouse_task_challenge arena.launch.py
  Terminal 2: ros2 launch robo_armazem robo.launch.py

Sobe:
  robot_state_publisher → spawn_entity (my_robot em HOME: 0, 0, yaw 0)
  → joint_state_broadcaster → diff_drive_controller
  + ruido_movimento   (/cmd_vel → /cmd_vel_ruidoso, /odom → /odom_ruidosa)
  + EKF               (robot_localization: /odometry/filtered e TF odom → base_link)
  + teleop opcional   (xterm)

NÃO publica map → odom (na prática 05 havia uma TF estática): quem publica é
o AMCL (localizacao.launch.py) ou o slam_toolbox (mapeamento.launch.py).

Argumentos:
  noise_scale     (1.0)   multiplica o desvio padrão de TODOS os ruídos dos sensores
  ruido_movimento (true)  liga o ruído de atuação e de odometria (false = só repassa)
  usar_ekf        (true)  true: EKF publica odom → base_link
                          false: o diff_drive publica (mínimo viável, sem EKF)
  teleop          (false) abre o teleop_twist_keyboard num xterm

Exemplo:
  ros2 launch robo_armazem robo.launch.py noise_scale:=3.0 teleop:=true
"""
import os
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Desvio padrão BASE de cada ruído dos sensores (noise_scale = 1), herdado das
# práticas 04/05. Unidades:
#   GYRO: rad/s | ACCEL: m/s² | GPS: m | CAMERA: intensidade (0..1) | LIDAR: m
NOISE_STD = {
    'GYRO_STD': 0.005,
    'GYRO_BIAS_STD': 0.0002,
    'ACCEL_STD': 0.02,
    'ACCEL_BIAS_STD': 0.001,
    'GPS_H_STD': 0.05,
    'GPS_V_STD': 0.10,
    'CAMERA_STD': 0.007,
    'LIDAR_STD': 0.01,
}

# Pose de spawn = HOME da prova. Não mudar: o mapa (map = world) e a pose
# inicial do AMCL (config/amcl.yaml) dependem disso. z = 0.1 deixa o robô
# cair alguns centímetros até o piso em vez de nascer dentro dele.
# z = 0,02: o base_link fica no chão. Com 0,1 o robô caía, girava ~5° e a odometria
# marcava ~7° (o mapa do SLAM saía torto em relação ao mundo).
SPAWN = {'x': '0.0', 'y': '0.0', 'z': '0.02', 'Y': '0.0'}


def como_bool(texto):
    return str(texto).strip().lower() in ('1', 'true', 'yes', 'on', 'sim')


def diff_drive_params(pkg_share, odom_tf):
    """Copia o YAML do diff_drive_controller ajustando enable_odom_tf.

    Só pode haver um publicador de odom → base_link: com o EKF ligado, o
    diff_drive para de publicar essa TF.
    """
    origem = os.path.join(pkg_share, 'config', 'diff_drive_controller.yaml')
    with open(origem, 'r') as f:
        cfg = yaml.safe_load(f)
    cfg['diff_drive_controller']['ros__parameters']['enable_odom_tf'] = odom_tf
    destino = os.path.join(tempfile.gettempdir(), 'robo_armazem_diff_drive_controller.yaml')
    with open(destino, 'w') as f:
        yaml.safe_dump(cfg, f, default_flow_style=False)
    return destino


def robot_description(pkg_share, noise_scale, diff_drive_yaml):
    """Lê o URDF, tira os comentários e substitui os placeholders."""
    with open(os.path.join(pkg_share, 'urdf', 'my_robot.urdf'), 'r') as f:
        urdf = f.read()

    urdf = re.sub(r'<!--.*?-->', '', urdf, flags=re.DOTALL)
    urdf = urdf.replace('$(find robo_armazem)/config/diff_drive_controller.yaml',
                        diff_drive_yaml)
    for chave, std in NOISE_STD.items():
        urdf = urdf.replace(f'@{chave}@', f'{std * noise_scale:.6g}')

    faltando = re.findall(r'@[A-Z_]+@', urdf)
    if faltando:
        raise RuntimeError(f'Placeholders sem valor no URDF: {set(faltando)}')
    return urdf


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('robo_armazem')

    noise_scale = float(LaunchConfiguration('noise_scale').perform(context))
    ruido = como_bool(LaunchConfiguration('ruido_movimento').perform(context))
    usar_ekf = como_bool(LaunchConfiguration('usar_ekf').perform(context))
    teleop = como_bool(LaunchConfiguration('teleop').perform(context))

    dd_yaml = diff_drive_params(pkg_share, odom_tf=not usar_ekf)
    description = robot_description(pkg_share, noise_scale, dd_yaml)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': description, 'use_sim_time': True}],
    )

    # Nome do modelo = challenge.robot_name do challenge.yaml (o avaliador
    # procura exatamente este nome em /gazebo/model_states).
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'my_robot', '-topic', 'robot_description',
                   '-x', SPAWN['x'], '-y', SPAWN['y'], '-z', SPAWN['z'], '-Y', SPAWN['Y']],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller'],
        output='screen',
    )

    # Controladores só depois que o robô existe no Gazebo
    load_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )
    load_diff_drive_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_spawner],
        )
    )

    # Sempre rodando: o diff_drive só escuta /cmd_vel_ruidoso (ver URDF)
    ruido_movimento = Node(
        package='robo_armazem',
        executable='ruido_movimento.py',
        name='ruido_movimento',
        output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'ruido.yaml'),
                    {'habilitar': ruido, 'use_sim_time': True}],
    )

    acoes = [
        robot_state_publisher,
        spawn_robot,
        load_joint_state_broadcaster,
        load_diff_drive_controller,
        ruido_movimento,
    ]

    if usar_ekf:
        acoes.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(pkg_share, 'config', 'ekf.yaml'),
                        {'use_sim_time': True}],
        ))

    if teleop:
        acoes.append(ExecuteProcess(
            cmd=['xterm', '-e', 'ros2 run teleop_twist_keyboard teleop_twist_keyboard'],
            output='screen',
        ))

    return acoes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('noise_scale', default_value='1.0',
                              description='Multiplica o desvio padrão de todos os ruídos dos sensores'),
        DeclareLaunchArgument('ruido_movimento', default_value='true',
                              description='Liga o ruído de atuação e de odometria (config/ruido.yaml)'),
        DeclareLaunchArgument('usar_ekf', default_value='true',
                              description='true: EKF publica odom→base_link; false: diff_drive publica'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='Abre o teleop_twist_keyboard num xterm'),
        OpaqueFunction(function=launch_setup),
    ])
