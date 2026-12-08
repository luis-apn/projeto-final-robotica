"""Sistema completo do projeto final (integração das três frentes).

Rode depois do mundo da prova:
  Terminal 1: ros2 launch warehouse_task_challenge arena.launch.py
  Terminal 2: ros2 launch robo_armazem sistema.launch.py
  Terminal 3: ros2 topic echo /challenge04/score

Ordem (com atrasos para cada parte encontrar a anterior pronta):
   0 s  robo.launch.py         (Frente 1: robô, ruído, EKF)
   5 s  localizacao.launch.py  (Frente 1: map_server + AMCL)
  10 s  navegacao.launch.py    (Frente 2: pacote navegacao_armazem)
  20 s  missao.launch.py       (Frente 3: pacote missao_armazem; a árvore
                                chama o /challenge04/start sozinha)

Se navegacao_armazem ou missao_armazem ainda não existirem no workspace, essa
parte é pulada com um aviso. Assim dá para testar as frentes aos poucos.

Argumentos:
  noise_scale, ruido_movimento, usar_ekf  repassados ao robo.launch.py
  mapa                                    repassado ao localizacao.launch.py
  navegacao (true), missao (true)         liga/desliga cada parte
  rviz (true)                             abre o RViz do robo_armazem
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# Contrato (docs/planejamento.md, seção 5): nome dos launches de cada frente
LAUNCH_NAVEGACAO = ('navegacao_armazem', 'navegacao.launch.py')
LAUNCH_MISSAO = ('missao_armazem', 'missao.launch.py')


def como_bool(texto):
    return str(texto).strip().lower() in ('1', 'true', 'yes', 'on', 'sim')


def incluir(pacote, arquivo, argumentos=None):
    """IncludeLaunchDescription de <pacote>/launch/<arquivo>, ou None se o pacote não existe.

    Cada inclusão fica num GroupAction isolado: sem isso os argumentos de um launch
    vazavam para o seguinte (o params_file=amcl.yaml da localização chegava ao Nav2,
    que subia sem os parâmetros do nav2_params.yaml e falhava no configure).
    """
    try:
        share = get_package_share_directory(pacote)
    except PackageNotFoundError:
        return None
    argumentos = argumentos or {}
    return GroupAction(
        [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', arquivo)),
            launch_arguments=argumentos.items(),
        )],
        scoped=True, forwarding=False, launch_configurations=argumentos,
    )


def launch_setup(context, *args, **kwargs):
    acoes = [
        incluir('robo_armazem', 'robo.launch.py', {
            'noise_scale': LaunchConfiguration('noise_scale'),
            'ruido_movimento': LaunchConfiguration('ruido_movimento'),
            'usar_ekf': LaunchConfiguration('usar_ekf'),
        }),
        TimerAction(period=5.0, actions=[
            incluir('robo_armazem', 'localizacao.launch.py', {
                'mapa': LaunchConfiguration('mapa'),
                'rviz': LaunchConfiguration('rviz'),
            }),
        ]),
    ]

    partes = [
        ('navegacao', 10.0, LAUNCH_NAVEGACAO, 'Frente 2 (Nav2)'),
        ('missao', 20.0, LAUNCH_MISSAO, 'Frente 3 (árvore da missão)'),
    ]
    for argumento, atraso, (pacote, arquivo), nome in partes:
        if not como_bool(LaunchConfiguration(argumento).perform(context)):
            acoes.append(LogInfo(msg='%s desligada (%s:=false).' % (nome, argumento)))
            continue
        inclusao = incluir(pacote, arquivo)
        if inclusao is None:
            acoes.append(LogInfo(msg='AVISO: pacote %s não encontrado; %s não foi iniciada.'
                                 % (pacote, nome)))
            continue
        acoes.append(TimerAction(period=atraso, actions=[inclusao]))

    return acoes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('noise_scale', default_value='1.0'),
        DeclareLaunchArgument('ruido_movimento', default_value='true'),
        DeclareLaunchArgument('usar_ekf', default_value='true'),
        DeclareLaunchArgument('mapa', default_value=''),
        DeclareLaunchArgument('navegacao', default_value='true'),
        DeclareLaunchArgument('missao', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
