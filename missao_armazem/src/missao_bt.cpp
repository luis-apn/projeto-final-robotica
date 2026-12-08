// Nó principal da Frente 3: monta a árvore de comportamentos, liga o Groot2 e
// executa o laço de tick até a prova terminar.
//
//   ros2 launch missao_armazem missao.launch.py
//   Groot2: Monitor -> conectar em localhost:1667 para ver a árvore ao vivo.
#include <chrono>
#include <memory>
#include <thread>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "rclcpp/rclcpp.hpp"

#include "missao_armazem/contexto.hpp"
#include "missao_armazem/nos.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto no = std::make_shared<rclcpp::Node>("missao_bt");

  const std::string arvore_padrao =
    ament_index_cpp::get_package_share_directory("missao_armazem") + "/behavior_trees/missao.xml";
  const std::string arquivo = no->declare_parameter<std::string>("arvore", arvore_padrao);
  const int porta_groot = no->declare_parameter<int>("porta_groot", 1667);
  const int periodo_ms = no->declare_parameter<int>("periodo_tick_ms", 100);

  auto ctx = std::make_shared<missao_armazem::Contexto>(no);

  BT::BehaviorTreeFactory fabrica;
  missao_armazem::registrar_nos(fabrica, ctx);
  auto arvore = fabrica.createTreeFromFile(arquivo);
  BT::Groot2Publisher groot(arvore, porta_groot);
  RCLCPP_INFO(no->get_logger(), "Arvore %s carregada; Groot2 em localhost:%d.",
    arquivo.c_str(), porta_groot);

  // Laço principal: processa as mensagens ROS e dá um tick na árvore.
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    rclcpp::spin_some(no);
    status = arvore.tickOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(periodo_ms));
  }

  if (status == BT::NodeStatus::SUCCESS) {
    RCLCPP_INFO(no->get_logger(), "Missao encerrada. Placar final: %s",
      ctx->placar_final.dump(2).c_str());
  } else if (status == BT::NodeStatus::FAILURE) {
    RCLCPP_ERROR(no->get_logger(), "A arvore terminou com FAILURE (ver logs acima).");
  }
  if (rclcpp::ok()) {
    arvore.haltTree();  // cancela uma navegação que ainda esteja ativa
    rclcpp::spin_some(no);
    rclcpp::shutdown();
  }
  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
