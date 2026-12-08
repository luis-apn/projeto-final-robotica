cmake_minimum_required(VERSION 3.8)
project(robo_armazem)

find_package(ament_cmake REQUIRED)

# URDF, launches, parâmetros, mapa salvo e configuração do RViz.
# Depois de salvar um mapa novo em mapas/, rode o colcon build de novo para
# ele aparecer em install/ (ou passe mapa:=<caminho> no localizacao.launch.py).
install(
  DIRECTORY
    launch
    urdf
    config
    mapas
    rviz
  DESTINATION share/${PROJECT_NAME}
)

# Nós Python: ros2 run robo_armazem ruido_movimento.py
install(
  PROGRAMS
    scripts/ruido_movimento.py
    scripts/erro_localizacao.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
