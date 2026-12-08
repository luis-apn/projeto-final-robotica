cmake_minimum_required(VERSION 3.8)
project(navegacao_armazem)

find_package(ament_cmake REQUIRED)

# Launches, parâmetros do Nav2 e configuração do RViz.
# Com colcon build --symlink-install, editar YAML ou launch não exige recompilar.
install(
  DIRECTORY
    launch
    config
    rviz
  DESTINATION share/${PROJECT_NAME}
)

# Nós Python: previsão dos obstáculos móveis (sobe com o navegacao.launch.py)
# e teste automático das estações (ros2 run navegacao_armazem testa_estacoes.py)
install(
  PROGRAMS
    scripts/testa_estacoes.py
    scripts/previsao_obstaculos.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
