// Nós da árvore de comportamentos da missão (BehaviorTree.CPP v4).
//
// Cada classe é um bloco que aparece no XML (behavior_trees/missao.xml) e no
// Groot2. Todas recebem o Contexto compartilhado no construtor.
//
// Regra importante: dentro do laço principal (RetryUntilSuccessful infinito),
// nenhum nó pode falhar imediatamente de forma repetida, porque o Retry do
// BT.CPP repete o filho no mesmo tick e o programa travaria. Por isso, quando
// não há nada a fazer, os nós ficam em RUNNING (esperando) em vez de falhar.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "missao_armazem/contexto.hpp"

namespace missao_armazem
{

using CtxPtr = std::shared_ptr<Contexto>;

// Espera a missão em /challenge04/mission e a pose do robô.
class AguardarMissao : public BT::StatefulActionNode
{
public:
  AguardarMissao(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {return onRunning();}
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  CtxPtr ctx_;
};

// Chama /challenge04/start (inicia o cronômetro do avaliador).
class IniciarProva : public BT::StatefulActionNode
{
public:
  IniciarProva(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {pedido_.reset();}

private:
  CtxPtr ctx_;
  std::optional<rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture> pedido_;
  std::chrono::steady_clock::time_point proxima_tentativa_;
};

// Calcula a melhor ordem das tarefas pendentes, a partir da pose atual.
class PlanejarTarefas : public BT::SyncActionNode
{
public:
  PlanejarTarefas(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<std::vector<std::string>>("plano", "ordem das tarefas")};
  }
  BT::NodeStatus tick() override;

private:
  CtxPtr ctx_;
};

// Envia submit_plan e espera PLAN_ACCEPTED.
class SubmeterPlano : public BT::StatefulActionNode
{
public:
  SubmeterPlano(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::vector<std::string>>("plano")};
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  void enviar();
  CtxPtr ctx_;
  std::vector<std::string> plano_;
  std::size_t desde_{0};
  int tentativas_{0};
  std::chrono::steady_clock::time_point enviado_em_;
};

// Condição: o evento dinâmico chegou (DYNAMIC_CHANGE + missão versão 2) e
// ainda não foi tratado.
class EventoDinamicoPendente : public BT::ConditionNode
{
public:
  EventoDinamicoPendente(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override;

private:
  CtxPtr ctx_;
};

// Envia replan_ack (depois do plano novo aceito) e marca o evento como tratado.
class ConfirmarReplanejamento : public BT::StatefulActionNode
{
public:
  ConfirmarReplanejamento(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  void enviar();
  CtxPtr ctx_;
  std::size_t desde_{0};
  std::chrono::steady_clock::time_point enviado_em_;
};

// Condição: o avaliador publicou FINISHED.
class MissaoConcluida : public BT::ConditionNode
{
public:
  MissaoConcluida(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override;

private:
  CtxPtr ctx_;
};

// Escolhe a primeira tarefa do plano ainda não concluída. Se não há nenhuma
// (esperando o evento dinâmico ou o FINISHED), fica em RUNNING.
class ProximaTarefa : public BT::StatefulActionNode
{
public:
  ProximaTarefa(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::vector<std::string>>("plano"),
      BT::OutputPort<std::string>("tarefa"),
      BT::OutputPort<std::string>("estacao")};
  }
  BT::NodeStatus onStart() override {avisou_ = false; return onRunning();}
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  CtxPtr ctx_;
  bool avisou_{false};
};

// Leva o robô até a estação: manda navigate ao avaliador e o objetivo ao Nav2.
// SUCCESS quando o avaliador confirma ARRIVED. Ao ser interrompido (evento
// dinâmico), cancela o objetivo do Nav2.
class IrParaEstacao : public BT::StatefulActionNode
{
public:
  IrParaEstacao(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("estacao")};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  // Situação do objetivo enviado ao Nav2 (compartilhada com os callbacks da ação).
  struct EstadoNav
  {
    bool aceito{false};
    bool rejeitado{false};
    bool terminou{false};
    rclcpp_action::ResultCode resultado{rclcpp_action::ResultCode::UNKNOWN};
    rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr handle;
  };

  enum class Fase {AguardandoLiberacao, AguardandoNav2, Navegando};

  void enviar();
  void cancelar_nav2();

  CtxPtr ctx_;
  std::string estacao_;
  Fase fase_{Fase::AguardandoLiberacao};
  std::size_t desde_{0};
  std::shared_ptr<EstadoNav> nav_;
  std::chrono::steady_clock::time_point inicio_;
  std::optional<std::chrono::steady_clock::time_point> nav2_terminou_em_;
  bool avisou_{false};
};

// Envia complete e espera TASK_COMPLETED.
class ConcluirTarefa : public BT::StatefulActionNode
{
public:
  ConcluirTarefa(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("tarefa")};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  CtxPtr ctx_;
  std::string tarefa_;
  std::size_t desde_{0};
  std::chrono::steady_clock::time_point enviado_em_;
};

// Registra todos os nós acima na fábrica.
void registrar_nos(BT::BehaviorTreeFactory & fabrica, const CtxPtr & ctx);

}  // namespace missao_armazem
