// Testes do planejador com a missão estática do professor (config/mission.json
// e config/stations.json). Rodar com: colcon test --packages-select missao_armazem
#include <gtest/gtest.h>

#include "missao_armazem/planejador.hpp"

using missao_armazem::Estacao;
using missao_armazem::Tarefa;
using missao_armazem::planejar;

namespace
{

std::map<std::string, Estacao> estacoes_estaticas()
{
  return {
    {"HOME", {0.0, 0.0}}, {"RACK_A", {-3.9, -0.96}}, {"RACK_B", {3.25, -1.24}},
    {"RACK_C", {3.25, -6.75}}, {"RACK_D", {3.25, -8.665}}, {"PACK_A", {0.0, -3.0}},
    {"PACK_B", {1.5, -7.6}}, {"AUDIT", {0.8, -0.8}}};
}

std::vector<Tarefa> missao_inicial()
{
  return {
    {"T1", "PICK", "RACK_A", {}}, {"T2", "DELIVER", "PACK_A", {"T1"}},
    {"T3", "PICK", "RACK_B", {}}, {"T4", "DELIVER", "PACK_A", {"T3"}},
    {"T5", "INSPECT", "AUDIT", {}}};
}

// Posição de cada id dentro da ordem.
std::size_t pos(const std::vector<std::string> & ordem, const std::string & id)
{
  return std::find(ordem.begin(), ordem.end(), id) - ordem.begin();
}

}  // namespace

TEST(Planejador, MissaoInicialRespeitaDependencias)
{
  auto plano = planejar(missao_inicial(), estacoes_estaticas(), {}, {}, 0.0, 0.0);
  ASSERT_TRUE(plano.valido) << plano.erro;
  ASSERT_EQ(plano.ordem.size(), 5u);
  EXPECT_LT(pos(plano.ordem, "T1"), pos(plano.ordem, "T2"));
  EXPECT_LT(pos(plano.ordem, "T3"), pos(plano.ordem, "T4"));
}

TEST(Planejador, IgnoraTarefasConcluidas)
{
  auto plano = planejar(missao_inicial(), estacoes_estaticas(), {"T1", "T5"}, {}, -3.9, -0.96);
  ASSERT_TRUE(plano.valido) << plano.erro;
  EXPECT_EQ(plano.ordem.size(), 3u);
  EXPECT_EQ(pos(plano.ordem, "T1"), plano.ordem.size());  // T1 não aparece
}

TEST(Planejador, ReplanejamentoAposEvento)
{
  // Evento: PACK_A bloqueada, T2/T4 vão para PACK_B, entram T6 e T7.
  auto tarefas = missao_inicial();
  tarefas[1].estacao = "PACK_B";
  tarefas[3].estacao = "PACK_B";
  tarefas.push_back({"T6", "PICK", "RACK_D", {}});
  tarefas.push_back({"T7", "DELIVER", "PACK_B", {"T6"}});

  auto plano = planejar(tarefas, estacoes_estaticas(), {"T5", "T1"}, {"PACK_A"}, -3.9, -0.96);
  ASSERT_TRUE(plano.valido) << plano.erro;
  EXPECT_EQ(plano.ordem.size(), 5u);
  EXPECT_LT(pos(plano.ordem, "T6"), pos(plano.ordem, "T7"));
}

TEST(Planejador, RecusaTarefaEmEstacaoBloqueada)
{
  auto plano = planejar(missao_inicial(), estacoes_estaticas(), {}, {"PACK_A"}, 0.0, 0.0);
  EXPECT_FALSE(plano.valido);
}

TEST(Planejador, RecusaDependenciaCircular)
{
  std::vector<Tarefa> tarefas = {{"A", "PICK", "RACK_A", {"B"}}, {"B", "PICK", "RACK_B", {"A"}}};
  auto plano = planejar(tarefas, estacoes_estaticas(), {}, {}, 0.0, 0.0);
  EXPECT_FALSE(plano.valido);
}
