// Implementação do Contexto. Ver contexto.hpp.
#include "missao_armazem/contexto.hpp"

#include <algorithm>

namespace missao_armazem
{

Contexto::Contexto(rclcpp::Node::SharedPtr no_)
: no(std::move(no_))
{
  fonte_pose_ = no->declare_parameter<std::string>("fonte_pose", "tf");
  frame_base_ = no->declare_parameter<std::string>("frame_base", "base_link");
  frame_mapa = no->declare_parameter<std::string>("frame_mapa", "map");
  nome_robo_ = no->declare_parameter<std::string>("robot_name", "my_robot");
  timeout_resposta = no->declare_parameter<double>("timeout_resposta", 5.0);
  timeout_navegacao = no->declare_parameter<double>("timeout_navegacao", 180.0);
  usar_nav2 = no->declare_parameter<bool>("usar_nav2", true);
  cancelar_nav2_na_chegada = no->declare_parameter<bool>("cancelar_nav2_na_chegada", false);

  // A missão é publicada com QoS transient-local: assinando igual, recebemos a
  // última versão mesmo se o avaliador publicou antes de nós existirmos.
  auto qos_missao = rclcpp::QoS(1).reliable().transient_local();
  sub_missao_ = no->create_subscription<std_msgs::msg::String>(
    "/challenge04/mission", qos_missao,
    [this](const std_msgs::msg::String & m) {missao_cb(m);});
  sub_eventos_ = no->create_subscription<std_msgs::msg::String>(
    "/challenge04/events", rclcpp::QoS(50).reliable(),
    [this](const std_msgs::msg::String & m) {evento_cb(m);});
  pub_comandos_ = no->create_publisher<std_msgs::msg::String>(
    "/challenge04/commands", rclcpp::QoS(50).reliable());

  nav = rclcpp_action::create_client<NavigateToPose>(no, "navigate_to_pose");
  cliente_start = no->create_client<std_srvs::srv::Trigger>("/challenge04/start");

  if (fonte_pose_ == "gazebo") {
    // Pose verdadeira do simulador: só para desenvolver com o nav_stub.
    RCLCPP_WARN(no->get_logger(), "fonte_pose=gazebo: usando pose verdadeira (so desenvolvimento).");
    sub_gazebo_ = no->create_subscription<gazebo_msgs::msg::ModelStates>(
      "/gazebo/model_states", 10,
      [this](const gazebo_msgs::msg::ModelStates & m) {
        auto it = std::find(m.name.begin(), m.name.end(), nome_robo_);
        if (it != m.name.end()) {
          const auto & p = m.pose[it - m.name.begin()].position;
          pose_gazebo_ = std::make_pair(p.x, p.y);
        }
      });
  } else {
    // Pose estimada pela localização (AMCL + EKF da Frente 1): TF map -> base_link.
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(no->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }
}

// ---------------------------------------------------------------- missão ---

bool Contexto::modo_manual() const
{
  return missao.value("require_plan_submission", true);
}

std::vector<Tarefa> Contexto::tarefas() const
{
  std::vector<Tarefa> lista;
  for (const auto & t : missao.value("tasks", json::array())) {
    lista.push_back({t.at("id"), t.at("type"), t.at("station"),
        t.value("depends_on", std::vector<std::string>{})});
  }
  return lista;
}

std::map<std::string, Estacao> Contexto::estacoes() const
{
  std::map<std::string, Estacao> mapa;
  // Cópia local: items() de um temporário apontaria para memória já liberada.
  const json lista = missao.value("stations", json::object());
  for (const auto & [nome, e] : lista.items()) {
    mapa[nome] = {e.at("x").get<double>(), e.at("y").get<double>()};
  }
  return mapa;
}

std::optional<Tarefa> Contexto::tarefa(const std::string & id) const
{
  for (const auto & t : tarefas()) {
    if (t.id == id) {
      return t;
    }
  }
  return std::nullopt;
}

void Contexto::missao_cb(const std_msgs::msg::String & msg)
{
  json nova;
  try {
    nova = json::parse(msg.data);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(no->get_logger(), "Missao com JSON invalido: %s", e.what());
    return;
  }
  const int versao_nova = nova.value("version", 1);
  if (!tem_missao || versao_nova != versao) {
    RCLCPP_INFO(no->get_logger(), "[MISSAO] versao %d recebida (%s), %zu tarefas.",
      versao_nova, nova.value("phase", "?").c_str(), nova.value("tasks", json::array()).size());
  }
  missao = nova;
  versao = versao_nova;
  tem_missao = true;
  for (const auto & id : missao.value("completed_tasks", std::vector<std::string>{})) {
    concluidas.insert(id);
  }
  for (const auto & e : missao.value("blocked_stations", std::vector<std::string>{})) {
    bloqueadas.insert(e);
  }
  // No modo automático, a ordem é a do avaliador.
  if (!modo_manual() && missao.contains("automatic_reference_order") &&
    missao["automatic_reference_order"].is_array())
  {
    plano_ativo = missao["automatic_reference_order"].get<std::vector<std::string>>();
  }
}

// --------------------------------------------------------------- eventos ---

void Contexto::evento_cb(const std_msgs::msg::String & msg)
{
  json ev;
  try {
    ev = json::parse(msg.data);
  } catch (const std::exception &) {
    return;
  }
  eventos_.push_back(ev);
  const std::string tipo = ev.value("event", "");
  auto log = no->get_logger();

  if (tipo == "STARTED") {
    inicio_prova_ = std::chrono::steady_clock::now();
    if (ev.value("dynamic_event_enabled", false) && ev["dynamic_event_delay_sec"].is_number()) {
      atraso_evento_ = ev["dynamic_event_delay_sec"].get<double>();
    }
    RCLCPP_INFO(log, "[EVENTO] Prova iniciada.");
  } else if (tipo == "NAVIGATION_REQUESTED") {
    estacao_chegada.clear();  // novo destino: a chegada anterior não vale mais
  } else if (tipo == "ARRIVED") {
    estacao_chegada = ev.value("station", "");
    RCLCPP_INFO(log, "[EVENTO] Chegou em %s (%.2f m da estacao).",
      estacao_chegada.c_str(), ev.value("distance_m", 0.0));
  } else if (tipo == "TASK_COMPLETED") {
    const std::string id = ev.value("task_id", "");
    concluidas.insert(id);
    atualizar_chegada_apos_conclusao(id);
    RCLCPP_INFO(log, "[EVENTO] Tarefa %s concluida (%s em %s).", id.c_str(),
      ev.value("type", "").c_str(), ev.value("station", "").c_str());
  } else if (tipo == "PLAN_ACCEPTED" || tipo == "PLAN_AUTO_ACCEPTED") {
    plano_ativo = ev.value("task_order", std::vector<std::string>{});
    RCLCPP_INFO(log, "[EVENTO] Plano %s aceito, eficiencia da rota = %.3f.",
      ev.value("phase", "").c_str(), ev.value("route_efficiency_ratio", 0.0));
  } else if (tipo == "DYNAMIC_CHANGE") {
    const std::string bloq = ev.value("blocked_station", "");
    bloqueadas.insert(bloq);
    evento_dinamico_pendente = true;
    if (modo_manual()) {
      plano_ativo.clear();  // o avaliador apaga o plano ativo no evento
    }
    if (estacao_chegada == bloq) {
      estacao_chegada.clear();
    }
    RCLCPP_WARN(log, "[EVENTO] DINAMICO: %s bloqueada. %s", bloq.c_str(),
      ev.value("message", "").c_str());
  } else if (tipo == "FINISHED") {
    finalizada = true;
    placar_final = ev.value("score", json::object());
    RCLCPP_INFO(log, "[EVENTO] Prova finalizada: %s, %.2f/%.0f pontos.",
      ev.value("reason", "").c_str(), placar_final.value("total", 0.0),
      placar_final.value("maximum", 30.0));
  } else if (tipo == "TASK_REJECTED" || tipo == "NAVIGATION_REJECTED" ||
    tipo == "PLAN_INVALID" || tipo == "PLAN_REJECTED" || tipo == "REPLAN_ACK_REJECTED" ||
    tipo == "COMMAND_REJECTED")
  {
    RCLCPP_WARN(log, "[EVENTO] %s", msg.data.c_str());
  }
}

// Repete a regra do avaliador: depois de um complete, a chegada só continua
// valendo se a próxima tarefa do plano ativo é na mesma estação.
void Contexto::atualizar_chegada_apos_conclusao(const std::string & tarefa_concluida)
{
  const auto feita = tarefa(tarefa_concluida);
  const std::string estacao_feita = feita ? feita->estacao : "";
  for (const auto & id : plano_ativo) {
    const auto t = tarefa(id);
    if (!t || concluidas.count(id)) {
      continue;
    }
    bool deps_ok = std::all_of(t->depende_de.begin(), t->depende_de.end(),
        [this](const std::string & d) {return concluidas.count(d) > 0;});
    if (deps_ok) {
      if (t->estacao != estacao_feita) {
        estacao_chegada.clear();
      }
      return;
    }
  }
  estacao_chegada.clear();
}

std::optional<json> Contexto::procurar_evento(
  std::size_t desde, const std::function<bool(const json &)> & filtro) const
{
  for (std::size_t i = desde; i < eventos_.size(); ++i) {
    if (filtro(eventos_[i])) {
      return std::optional<json>(std::in_place, eventos_[i]);
    }
  }
  return std::nullopt;
}

double Contexto::tempo_de_prova() const
{
  if (!inicio_prova_) {
    return 0.0;
  }
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - *inicio_prova_).count();
}

bool Contexto::perto_do_evento_dinamico() const
{
  if (atraso_evento_ < 0.0 || evento_dinamico_pendente || versao >= 2 || !prova_iniciada()) {
    return false;
  }
  const double t = tempo_de_prova();
  return t > atraso_evento_ - 1.0 && t < atraso_evento_ + 3.0;
}

// ----------------------------------------------------------------- ações ---

void Contexto::enviar_comando(const json & comando)
{
  std_msgs::msg::String msg;
  msg.data = comando.dump();
  pub_comandos_->publish(msg);
  RCLCPP_INFO(no->get_logger(), "[COMANDO] %s", msg.data.c_str());
}

bool Contexto::pose_atual(double & x, double & y) const
{
  if (fonte_pose_ == "gazebo") {
    if (!pose_gazebo_) {
      return false;
    }
    x = pose_gazebo_->first;
    y = pose_gazebo_->second;
    return true;
  }
  try {
    auto tf = tf_buffer_->lookupTransform(frame_mapa, frame_base_, tf2::TimePointZero);
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

}  // namespace missao_armazem
