cmake_minimum_required(VERSION 3.8)
project(missao_armazem)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

# Planejador: C++ puro, sem ROS, testável sozinho.
add_library(planejador src/planejador.cpp)
target_include_directories(planejador PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Nó da árvore de comportamentos.
add_executable(missao_bt src/missao_bt.cpp src/contexto.cpp src/nos.cpp)
target_link_libraries(missao_bt planejador)
ament_target_dependencies(missao_bt
  ament_index_cpp behaviortree_cpp gazebo_msgs nav2_msgs rclcpp rclcpp_action
  std_msgs std_srvs tf2_ros)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS planejador ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS missao_bt DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY behavior_trees launch config DESTINATION share/${PROJECT_NAME})

# Dublê do Nav2 (desenvolvimento): ros2 launch missao_armazem missao.launch.py stub:=true
install(PROGRAMS scripts/nav_stub.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(teste_planejador test/teste_planejador.cpp)
  target_link_libraries(teste_planejador planejador)
endif()

ament_package()
