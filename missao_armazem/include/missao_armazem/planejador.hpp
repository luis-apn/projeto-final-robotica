// Planejador de tarefas da missão do armazém (Frente 3).
//
// Código C++ puro, sem ROS: recebe a lista de tarefas e as coordenadas das
// estações e devolve a ordem de execução de menor distância que respeita as
// dependências (depends_on). Assim ele pode ser testado sozinho, sem Gazebo.
//
// O custo de uma ordem é calculado do mesmo jeito que o avaliador do professor
// (evaluator.py, função route_ratio): soma das distâncias em linha reta, saindo
// da pose atual do robô e passando pela estação de cada tarefa, na ordem.
#pragma once

#include <map>
#include <set>
#include <string>
#include <vector>

namespace missao_armazem
{

// Ponto de uma estação no frame map/world.
struct Estacao
{
  double x{0.0};
  double y{0.0};
};

// Uma tarefa da missão, como vem em /challenge04/mission.
struct Tarefa
{
  std::string id;                      // "T1", "T2", ...
  std::string tipo;                    // PICK, DELIVER ou INSPECT
  std::string estacao;                 // "RACK_A", "PACK_B", ...
  std::vector<std::string> depende_de; // ids que precisam ser concluídos antes
};

// Resultado do planejamento.
struct Plano
{
  bool valido{false};              // existe ordem que respeita as dependências?
  std::vector<std::string> ordem;  // ids das tarefas pendentes, na ordem de execução
  double custo{0.0};               // distância total (m) da rota
  std::string erro;                // motivo, quando valido == false
};

// Calcula a melhor ordem para as tarefas ainda não concluídas.
//
// - tarefas: todas as tarefas da missão atual (concluídas ou não).
// - estacoes: coordenadas de cada estação, lidas da missão (nunca fixas no código).
// - concluidas: ids já concluídos; uma dependência concluída conta como cumprida.
// - bloqueadas: estações interditadas. Uma tarefa pendente numa estação bloqueada
//   torna o plano inválido, porque o robô nunca pode ir até lá.
// - x0, y0: pose atual do robô, ponto de partida da rota.
//
// Até max_tarefas_forca_bruta tarefas pendentes, testa todas as permutações
// (7 tarefas = 5040 ordens, instantâneo) e garante a rota ótima.
Plano planejar(
  const std::vector<Tarefa> & tarefas,
  const std::map<std::string, Estacao> & estacoes,
  const std::set<std::string> & concluidas,
  const std::set<std::string> & bloqueadas,
  double x0, double y0);

// Distância total de uma ordem já definida (mesma conta do avaliador).
double custo_da_ordem(
  const std::vector<std::string> & ordem,
  const std::vector<Tarefa> & tarefas,
  const std::map<std::string, Estacao> & estacoes,
  double x0, double y0);

constexpr std::size_t max_tarefas_forca_bruta = 10;

}  // namespace missao_armazem
