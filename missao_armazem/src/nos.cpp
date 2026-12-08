// Implementação dos nós da árvore. Ver nos.hpp.
#include "missao_armazem/nos.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace missao_armazem
{

namespace
{

using Relogio = std::chrono::steady_clock;

double segundos_desde(Relogio::time_point t)
{
  return std::chrono::duration<double>(Relogio::now() - t).count();
}

std::string juntar(const std::vector<std::string> & ids)
{
  std::ostringstream s;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    s << (i ? " -> " : "") << ids[i];
  }
  return s.str();
}

// Filtro de eventos por tipo ("event") e, opcionalmente, por outro campo.
std::function<bool(const json &)> evento_tipo(
  std::vector<std::string> tipos, std::string campo = "", std::string valor = "")
{
  return [tipos, campo, valor](const json & ev) {
           const std::string tipo = ev.value("event", "");
           if (std::find(tipos.begin(), tipos.end(), tipo) == tipos.end()) {
             return false;
           }
           return campo.empty() || (ev.contains(campo) && ev[campo] == valor);
         };
}

}  // namespace

// ============================================================ AguardarMissao

BT::NodeStatus AguardarMissao::onRunning()
{
  double x, y;
  if (ctx_->tem_missao && ctx_->pose_atual(x, y)) {
    RCLCPP_INFO(ctx_->no->get_logger(), "[MISSAO] Missao e pose prontas: robo em (%.2f, %.2f), modo %s.",
      x, y, ctx_->modo_manual() ? "MANUAL (plano da equipe)" : "AUTOMATICO (plano do avaliador)");
    return BT::NodeStatus::SUCCESS;
  }
  RCLCPP_INFO_THROTTLE(ctx_->no->get_logger(), *ctx_->no->get_clock(), 5000,
    "Aguardando %s...", ctx_->tem_missao ? "pose do robo" : "missao em /challenge04/mission");
  return BT::NodeStatus::RUNNING;
}

// ============================================================== IniciarProva

BT::NodeStatus IniciarProva::onStart()
{
  pedido_.reset();
  proxima_tentativa_ = Relogio::now();
  return onRunning();
}

BT::NodeStatus IniciarProva::onRunning()
{
  if (ctx_->prova_iniciada()) {
    return BT::NodeStatus::SUCCESS;
  }
  auto log = ctx_->no->get_logger();
  if (pedido_) {
    if (pedido_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return BT::NodeStatus::RUNNING;
    }
    auto resposta = pedido_->get();
    pedido_.reset();
    if (resposta->success) {
      RCLCPP_INFO(log, "[START] %s", resposta->message.c_str());
      return BT::NodeStatus::SUCCESS;
    }
    // Ex.: robô ainda não apareceu no Gazebo. Tenta de novo em 2 s.
    RCLCPP_WARN(log, "[START] Recusado: %s", resposta->message.c_str());
    proxima_tentativa_ = Relogio::now() + std::chrono::seconds(2);
    return BT::NodeStatus::RUNNING;
  }
  if (Relogio::now() >= proxima_tentativa_) {
    if (ctx_->cliente_start->service_is_ready()) {
      auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
      pedido_ = ctx_->cliente_start->async_send_request(req).future.share();
    } else {
      RCLCPP_INFO(log, "Aguardando servico /challenge04/start...");
      proxima_tentativa_ = Relogio::now() + std::chrono::seconds(2);
    }
  }
  return BT::NodeStatus::RUNNING;
}

// =========================================================== PlanejarTarefas

BT::NodeStatus PlanejarTarefas::tick()
{
  auto log = ctx_->no->get_logger();
  double x = 0.0, y = 0.0;
  if (!ctx_->pose_atual(x, y)) {
    RCLCPP_WARN(log, "[PLANO] Pose desconhecida; planejando a partir de (0, 0).");
  }
  const Plano plano = planejar(
    ctx_->tarefas(), ctx_->estacoes(), ctx_->concluidas, ctx_->bloqueadas, x, y);
  if (!plano.valido) {
    RCLCPP_ERROR(log, "[PLANO] Falhou: %s", plano.erro.c_str());
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(log, "[PLANO] Missao v%d, saindo de (%.2f, %.2f): %s  (%.2f m)%s",
    ctx_->versao, x, y, juntar(plano.ordem).c_str(), plano.custo,
    ctx_->modo_manual() ? "" : "  [modo automatico: o avaliador define a ordem]");
  setOutput("plano", plano.ordem);
  return BT::NodeStatus::SUCCESS;
}

// ============================================================= SubmeterPlano

BT::NodeStatus SubmeterPlano::onStart()
{
  if (!ctx_->modo_manual()) {
    return BT::NodeStatus::SUCCESS;  // no modo automático o avaliador ignora planos
  }
  auto entrada = getInput<std::vector<std::string>>("plano");
  if (!entrada) {
    RCLCPP_ERROR(ctx_->no->get_logger(), "[PLANO] Porta 'plano' vazia.");
    return BT::NodeStatus::FAILURE;
  }
  plano_ = entrada.value();
  tentativas_ = 0;
  enviar();
  return BT::NodeStatus::RUNNING;
}

void SubmeterPlano::enviar()
{
  desde_ = ctx_->total_eventos();
  ctx_->enviar_comando({{"action", "submit_plan"}, {"task_order", plano_}});
  enviado_em_ = Relogio::now();
  ++tentativas_;
}

BT::NodeStatus SubmeterPlano::onRunning()
{
  auto ev = ctx_->procurar_evento(desde_, evento_tipo(
        {"PLAN_ACCEPTED", "PLAN_INVALID", "PLAN_REJECTED", "PLAN_SUBMISSION_IGNORED"}));
  if (ev) {
    const std::string tipo = (*ev)["event"];
    if (tipo == "PLAN_ACCEPTED" || tipo == "PLAN_SUBMISSION_IGNORED") {
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_ERROR(ctx_->no->get_logger(), "[PLANO] Avaliador recusou o plano: %s", ev->dump().c_str());
    return BT::NodeStatus::FAILURE;
  }
  if (segundos_desde(enviado_em_) > ctx_->timeout_resposta) {
    if (tentativas_ >= 3) {
      RCLCPP_ERROR(ctx_->no->get_logger(), "[PLANO] Sem resposta do avaliador.");
      return BT::NodeStatus::FAILURE;
    }
    enviar();
  }
  return BT::NodeStatus::RUNNING;
}

// ==================================================== EventoDinamicoPendente

BT::NodeStatus EventoDinamicoPendente::tick()
{
  // O evento chega por dois tópicos (DYNAMIC_CHANGE em events e a missão v2):
  // só replaneja quando os dois chegaram, para usar as tarefas novas.
  return (ctx_->evento_dinamico_pendente && ctx_->versao >= 2) ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// =================================================== ConfirmarReplanejamento

BT::NodeStatus ConfirmarReplanejamento::onStart()
{
  if (!ctx_->modo_manual()) {
    ctx_->evento_dinamico_pendente = false;  // modo automático: não há ack
    return BT::NodeStatus::SUCCESS;
  }
  enviar();
  return BT::NodeStatus::RUNNING;
}

void ConfirmarReplanejamento::enviar()
{
  desde_ = ctx_->total_eventos();
  ctx_->enviar_comando({{"action", "replan_ack"},
      {"reason", "plano refeito apos bloqueio de estacao"}});
  enviado_em_ = Relogio::now();
}

BT::NodeStatus ConfirmarReplanejamento::onRunning()
{
  auto ev = ctx_->procurar_evento(desde_, evento_tipo(
        {"REPLAN_ACKNOWLEDGED", "REPLAN_ACK_REJECTED", "REPLAN_ACK_NOT_REQUIRED"}));
  if (ev) {
    if ((*ev)["event"] == "REPLAN_ACKNOWLEDGED") {
      RCLCPP_INFO(ctx_->no->get_logger(), "[REPLANEJAMENTO] Confirmado pelo avaliador.");
    } else {
      // Repetir não adianta (ex.: já houve navigate para estação bloqueada).
      RCLCPP_ERROR(ctx_->no->get_logger(), "[REPLANEJAMENTO] Ack recusado: %s", ev->dump().c_str());
    }
    ctx_->evento_dinamico_pendente = false;
    return BT::NodeStatus::SUCCESS;
  }
  if (segundos_desde(enviado_em_) > ctx_->timeout_resposta) {
    enviar();
  }
  return BT::NodeStatus::RUNNING;
}

// =========================================================== MissaoConcluida

BT::NodeStatus MissaoConcluida::tick()
{
  return ctx_->finalizada ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ============================================================= ProximaTarefa

BT::NodeStatus ProximaTarefa::onRunning()
{
  // Modo manual: nosso plano. Modo automático: a ordem publicada pelo avaliador.
  std::vector<std::string> lista = ctx_->plano_ativo;
  if (ctx_->modo_manual()) {
    lista = getInput<std::vector<std::string>>("plano").value_or(std::vector<std::string>{});
  }
  for (const auto & id : lista) {
    if (ctx_->concluidas.count(id)) {
      continue;
    }
    auto t = ctx_->tarefa(id);
    if (!t) {
      continue;
    }
    setOutput("tarefa", t->id);
    setOutput("estacao", t->estacao);
    RCLCPP_INFO(ctx_->no->get_logger(), "[PROXIMA] %s (%s) em %s  [t=%.1f s]",
      t->id.c_str(), t->tipo.c_str(), t->estacao.c_str(), ctx_->tempo_de_prova());
    return BT::NodeStatus::SUCCESS;
  }
  // Nada a fazer agora: esperando o evento dinâmico ou o FINISHED.
  if (!avisou_) {
    RCLCPP_INFO(ctx_->no->get_logger(), "[PROXIMA] Plano concluido; aguardando avaliador.");
    avisou_ = true;
  }
  if (ctx_->finalizada) {
    return BT::NodeStatus::FAILURE;  // o laço volta e MissaoConcluida encerra a árvore
  }
  return BT::NodeStatus::RUNNING;
}

// ============================================================= IrParaEstacao

BT::NodeStatus IrParaEstacao::onStart()
{
  estacao_ = getInput<std::string>("estacao").value_or("");
  avisou_ = false;
  nav_.reset();
  nav2_terminou_em_.reset();
  inicio_ = Relogio::now();
  // Tarefa anterior foi na mesma estação e a chegada continua valendo.
  if (ctx_->estacao_chegada == estacao_) {
    RCLCPP_INFO(ctx_->no->get_logger(), "[IR] Ja esta em %s.", estacao_.c_str());
    return BT::NodeStatus::SUCCESS;
  }
  fase_ = Fase::AguardandoLiberacao;
  return onRunning();
}

void IrParaEstacao::enviar()
{
  desde_ = ctx_->total_eventos();
  // 1. Avisa o avaliador do destino (ele só mede a chegada, não move o robô).
  ctx_->enviar_comando({{"action", "navigate"}, {"station", estacao_}});
  inicio_ = Relogio::now();
  if (!ctx_->usar_nav2) {
    fase_ = Fase::Navegando;
    return;
  }
  if (!ctx_->nav->action_server_is_ready()) {
    fase_ = Fase::AguardandoNav2;
    return;
  }

  // 2. Manda o objetivo ao Nav2. A orientação não conta para o avaliador:
  //    apontamos na direção da viagem para o robô não girar no fim.
  const auto estacoes = ctx_->estacoes();
  const Estacao destino = estacoes.at(estacao_);
  double x, y, yaw = 0.0;
  if (ctx_->pose_atual(x, y)) {
    yaw = std::atan2(destino.y - y, destino.x - x);
  }
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = ctx_->frame_mapa;
  goal.pose.header.stamp = ctx_->no->now();
  goal.pose.pose.position.x = destino.x;
  goal.pose.pose.position.y = destino.y;
  goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

  auto estado = std::make_shared<EstadoNav>();
  nav_ = estado;
  auto cliente = ctx_->nav;
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions opcoes;
  opcoes.goal_response_callback =
    [estado](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr h) {
      estado->handle = h;
      estado->aceito = static_cast<bool>(h);
      estado->rejeitado = !h;
    };
  opcoes.result_callback =
    [estado](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & r) {
      estado->terminou = true;
      estado->resultado = r.code;
    };
  cliente->async_send_goal(goal, opcoes);
  fase_ = Fase::Navegando;
  RCLCPP_INFO(ctx_->no->get_logger(), "[IR] Nav2 -> %s (%.2f, %.2f)",
    estacao_.c_str(), destino.x, destino.y);
}

BT::NodeStatus IrParaEstacao::onRunning()
{
  auto log = ctx_->no->get_logger();

  if (fase_ == Fase::AguardandoLiberacao) {
    // Nunca pedir uma estação bloqueada: zera os 6 pontos de replanejamento.
    if (ctx_->bloqueadas.count(estacao_)) {
      if (!avisou_) {
        RCLCPP_WARN(log, "[IR] %s bloqueada: aguardando replanejamento.", estacao_.c_str());
        avisou_ = true;
      }
      return BT::NodeStatus::RUNNING;
    }
    // Perto dos 45 s, espera o evento chegar antes de pedir um destino novo.
    if (ctx_->perto_do_evento_dinamico()) {
      if (!avisou_) {
        RCLCPP_INFO(log, "[IR] Evento dinamico iminente: segurando o navigate.");
        avisou_ = true;
      }
      return BT::NodeStatus::RUNNING;
    }
    enviar();
    return BT::NodeStatus::RUNNING;
  }

  // Chegada confirmada pelo avaliador (até 0,65 m da estação). Por padrão o
  // Nav2 continua a aproximação enquanto a árvore já manda o complete: parar
  // ali pode deixar o robô na faixa de um carrinho (PACK_A). O próximo
  // objetivo enviado ao Nav2 substitui este. Com cancelar_nav2_na_chegada,
  // para na hora para ganhar alguns segundos.
  if (ctx_->estacao_chegada == estacao_) {
    RCLCPP_INFO(log, "[IR] Chegada em %s confirmada (%.1f s).", estacao_.c_str(),
      segundos_desde(inicio_));
    if (ctx_->cancelar_nav2_na_chegada) {
      cancelar_nav2();
    }
    return BT::NodeStatus::SUCCESS;
  }
  if (ctx_->procurar_evento(desde_, evento_tipo({"NAVIGATION_REJECTED"}, "station", estacao_))) {
    cancelar_nav2();
    return BT::NodeStatus::FAILURE;
  }
  if (segundos_desde(inicio_) > ctx_->timeout_navegacao) {
    RCLCPP_WARN(log, "[IR] Tempo esgotado indo para %s.", estacao_.c_str());
    cancelar_nav2();
    return BT::NodeStatus::FAILURE;
  }

  if (fase_ == Fase::AguardandoNav2) {
    if (ctx_->nav->action_server_is_ready()) {
      enviar();
    } else {
      RCLCPP_WARN_THROTTLE(log, *ctx_->no->get_clock(), 5000,
        "[IR] Servidor navigate_to_pose (Nav2) indisponivel.");
    }
    return BT::NodeStatus::RUNNING;
  }

  if (nav_) {
    if (nav_->rejeitado) {
      RCLCPP_WARN(log, "[IR] Nav2 recusou o objetivo %s.", estacao_.c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (nav_->terminou) {
      if (nav_->resultado != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_WARN(log, "[IR] Nav2 nao chegou em %s (codigo %d).", estacao_.c_str(),
          static_cast<int>(nav_->resultado));
        return BT::NodeStatus::FAILURE;
      }
      // Nav2 diz que chegou, mas o avaliador ainda não confirmou: dá 3 s.
      if (!nav2_terminou_em_) {
        nav2_terminou_em_ = Relogio::now();
      } else if (segundos_desde(*nav2_terminou_em_) > 3.0) {
        RCLCPP_WARN(log, "[IR] Nav2 terminou, mas o avaliador nao confirmou chegada em %s.",
          estacao_.c_str());
        return BT::NodeStatus::FAILURE;
      }
    }
  }
  return BT::NodeStatus::RUNNING;
}

void IrParaEstacao::cancelar_nav2()
{
  if (nav_ && nav_->handle && !nav_->terminou) {
    try {
      ctx_->nav->async_cancel_goal(nav_->handle);
    } catch (const std::exception &) {
      // o objetivo já tinha terminado
    }
  }
}

void IrParaEstacao::onHalted()
{
  RCLCPP_WARN(ctx_->no->get_logger(), "[IR] Interrompido indo para %s: cancelando Nav2.",
    estacao_.c_str());
  cancelar_nav2();
}

// ============================================================ ConcluirTarefa

BT::NodeStatus ConcluirTarefa::onStart()
{
  tarefa_ = getInput<std::string>("tarefa").value_or("");
  if (ctx_->concluidas.count(tarefa_)) {
    return BT::NodeStatus::SUCCESS;
  }
  desde_ = ctx_->total_eventos();
  ctx_->enviar_comando({{"action", "complete"}, {"task_id", tarefa_}});
  enviado_em_ = Relogio::now();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ConcluirTarefa::onRunning()
{
  if (ctx_->concluidas.count(tarefa_)) {
    return BT::NodeStatus::SUCCESS;  // TASK_COMPLETED já processado pelo Contexto
  }
  auto ev = ctx_->procurar_evento(desde_, evento_tipo({"TASK_REJECTED"}, "task_id", tarefa_));
  if (ev) {
    const std::string motivo = ev->value("reason", "");
    if (motivo == "already_completed") {
      ctx_->concluidas.insert(tarefa_);
      return BT::NodeStatus::SUCCESS;
    }
    if (motivo == "robot_not_arrived" || motivo == "wrong_task_for_current_station") {
      ctx_->estacao_chegada.clear();  // força navegar de novo
    }
    return BT::NodeStatus::FAILURE;
  }
  if (segundos_desde(enviado_em_) > ctx_->timeout_resposta) {
    RCLCPP_WARN(ctx_->no->get_logger(), "[CONCLUIR] Sem resposta para %s.", tarefa_.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

// ================================================================ registro

void registrar_nos(BT::BehaviorTreeFactory & fabrica, const CtxPtr & ctx)
{
  fabrica.registerNodeType<AguardarMissao>("AguardarMissao", ctx);
  fabrica.registerNodeType<IniciarProva>("IniciarProva", ctx);
  fabrica.registerNodeType<PlanejarTarefas>("PlanejarTarefas", ctx);
  fabrica.registerNodeType<SubmeterPlano>("SubmeterPlano", ctx);
  fabrica.registerNodeType<EventoDinamicoPendente>("EventoDinamicoPendente", ctx);
  fabrica.registerNodeType<ConfirmarReplanejamento>("ConfirmarReplanejamento", ctx);
  fabrica.registerNodeType<MissaoConcluida>("MissaoConcluida", ctx);
  fabrica.registerNodeType<ProximaTarefa>("ProximaTarefa", ctx);
  fabrica.registerNodeType<IrParaEstacao>("IrParaEstacao", ctx);
  fabrica.registerNodeType<ConcluirTarefa>("ConcluirTarefa", ctx);
}

}  // namespace missao_armazem
