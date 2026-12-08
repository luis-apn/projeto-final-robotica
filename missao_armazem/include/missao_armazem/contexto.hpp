// Estado compartilhado entre os nós da árvore de comportamentos (Frente 3).
//
// O Contexto é o único lugar que conversa com o ROS: assina a missão e os
// eventos do avaliador, publica comandos, guarda os clientes do Nav2 e do
// serviço /challenge04/start e sabe a pose atual do robô. Os nós da árvore
// recebem um ponteiro para ele no construtor e só leem/escrevem aqui.
//
// Interfaces do avaliador (warehouse_task_challenge/evaluator.py):
//   /challenge04/mission   std_msgs/String (JSON, QoS transient-local)
//   /challenge04/events    std_msgs/String (JSON)
//   /challenge04/commands  std_msgs/String (JSON) <- nós publicamos aqui
//   /challenge04/start     std_srvs/Trigger
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

// Mesma cópia do nlohmann/json que o BehaviorTree.CPP usa (evita duas versões
// diferentes da biblioteca no mesmo programa).
#include "behaviortree_cpp/contrib/json.hpp"

#include "gazebo_msgs/msg/model_states.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "missao_armazem/planejador.hpp"

namespace missao_armazem
{

using json = nlohmann::json;
using NavigateToPose = nav2_msgs::action::NavigateToPose;

class Contexto
{
public:
  explicit Contexto(rclcpp::Node::SharedPtr no);

  rclcpp::Node::SharedPtr no;

  // ---------------- Missão (última recebida em /challenge04/mission) -------
  json missao;
  bool tem_missao{false};
  int versao{0};  // 1 = inicial, 2 = depois do evento dinâmico

  // false = modo automático do avaliador (require_plan_submission: false):
  // o avaliador escolhe a ordem e nós só seguimos automatic_reference_order.
  bool modo_manual() const;
  std::vector<Tarefa> tarefas() const;
  std::map<std::string, Estacao> estacoes() const;
  std::optional<Tarefa> tarefa(const std::string & id) const;

  // ---------------- Estado da prova, montado a partir dos eventos ----------
  std::set<std::string> concluidas;     // tarefas que o avaliador validou
  std::set<std::string> bloqueadas;     // estações interditadas
  std::vector<std::string> plano_ativo; // ordem aceita pelo avaliador
  std::string estacao_chegada;          // estação com ARRIVED válido ("" = nenhuma)
  bool evento_dinamico_pendente{false}; // DYNAMIC_CHANGE ainda não tratado
  bool finalizada{false};               // recebeu FINISHED
  json placar_final;

  bool prova_iniciada() const {return inicio_prova_.has_value();}
  double tempo_de_prova() const;        // s de relógio de parede desde STARTED
  // true perto do instante do evento dinâmico: evita mandar navigate para uma
  // estação que pode ser bloqueada enquanto a mensagem ainda está a caminho.
  bool perto_do_evento_dinamico() const;

  // ---------------- Eventos ------------------------------------------------
  // Histórico de todos os eventos recebidos. Um nó guarda total_eventos() ao
  // começar e procura respostas só a partir dali.
  std::size_t total_eventos() const {return eventos_.size();}
  std::optional<json> procurar_evento(
    std::size_t desde, const std::function<bool(const json &)> & filtro) const;

  // ---------------- Ações --------------------------------------------------
  void enviar_comando(const json & comando);
  bool pose_atual(double & x, double & y) const;  // false se ainda não conhecida

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cliente_start;

  // Parâmetros
  std::string frame_mapa;
  double timeout_resposta{5.0};    // s esperando resposta do avaliador
  double timeout_navegacao{180.0}; // s para chegar numa estação
  bool usar_nav2{true};            // false: só manda navigate (útil para teste manual)
  // true: cancela o Nav2 no ARRIVED (ganha alguns segundos). false: deixa o Nav2
  // terminar a aproximação; o próximo objetivo substitui o atual. Ver
  // navegacao_armazem/NOTAS.md: parar a 0,65 m da PACK_A pode deixar o robô
  // dentro da faixa do carrinho 1.
  bool cancelar_nav2_na_chegada{false};

private:
  void missao_cb(const std_msgs::msg::String & msg);
  void evento_cb(const std_msgs::msg::String & msg);
  void atualizar_chegada_apos_conclusao(const std::string & tarefa_concluida);

  std::vector<json> eventos_;
  std::optional<std::chrono::steady_clock::time_point> inicio_prova_;
  double atraso_evento_{-1.0};

  std::string fonte_pose_;  // "tf" (oficial) ou "gazebo" (só desenvolvimento)
  std::string frame_base_;
  std::string nome_robo_;
  std::optional<std::pair<double, double>> pose_gazebo_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_missao_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_eventos_;
  rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr sub_gazebo_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_comandos_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace missao_armazem
